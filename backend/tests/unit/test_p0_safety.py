"""P0 安全、硬件底线与强同步回归单元测试。"""
from __future__ import annotations

import fcntl
import os
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from so101 import config, kinematics
from so101.hardware.camera_hub import _StreamWorker
from so101.hardware.runtime import evaluate_bus_health
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.motion.calibrated_pick import execute_descend_and_pick
from so101.motion.gripper import execute_gripper
from so101.motion.presets import PRE_PARK_JOINT_DEG, _needs_pre_park, build_pre_park_ticks, safe_move_to_preset


def test_by_id_regex_supports_stable_usb_paths():
    assert config.SERIAL_PORT_RE.fullmatch("/dev/ttyACM0")
    assert config.SERIAL_PORT_RE.fullmatch("/dev/ttyUSB1")
    assert config.SERIAL_PORT_RE.fullmatch("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE6086137-if00")
    assert not config.SERIAL_PORT_RE.fullmatch("/dev/serial/by-id/../ttyACM0")
    assert config.CAMERA_DEVICE_RE.fullmatch("/dev/video4")
    assert config.CAMERA_DEVICE_RE.fullmatch("/dev/v4l/by-id/usb-Intel_R__RealSense_TM__405-video-index0")
    assert not config.CAMERA_DEVICE_RE.fullmatch("/dev/v4l/by-id/../../etc/passwd")


def test_bus_health_voltage_and_temperature_thresholds():
    ok = evaluate_bus_health(
        {"1": {"voltage": 11.8, "temperature": 38}, "2": {"voltage": 11.6, "temperature": 42}},
        nominal_12v=True,
    )
    assert ok["ok"] is True and ok["level"] == "ok" and ok["alerts"] == []

    warn = evaluate_bus_health(
        {"1": {"voltage": 10.2, "temperature": 56}},
        nominal_12v=True,
    )
    assert warn["ok"] is False and warn["level"] == "warn" and len(warn["alerts"]) == 2

    crit = evaluate_bus_health(
        {"1": {"voltage": 9.5, "temperature": 61}},
        nominal_12v=True,
    )
    assert crit["ok"] is False and crit["level"] == "critical"
    assert any("欠压" in a for a in crit["alerts"])
    assert any("过温" in a for a in crit["alerts"])


def test_serial_process_flock_blocks_second_holder(monkeypatch):
    with tempfile.NamedTemporaryFile() as tmp:
        fd1 = os.open(tmp.name, os.O_RDWR)
        fd2 = os.open(tmp.name, os.O_RDWR)

        class FakeSerial:
            def __init__(self, fd: int) -> None:
                self._fd = fd
                self.is_open = True
                self.timeout = 0.05

            def fileno(self) -> int:
                return self._fd

            def reset_input_buffer(self) -> None:
                pass

            def close(self) -> None:
                if self.is_open:
                    self.is_open = False
                    os.close(self._fd)

        fds = iter([fd1, fd2])
        monkeypatch.setattr("so101.hardware.servo_bus.serial.Serial", lambda *a, **kw: FakeSerial(next(fds)))
        bus1 = ServoBus(tmp.name, exclusive=True)
        try:
            with pytest.raises(ServoError, match="独占占用"):
                ServoBus(tmp.name, exclusive=True)
        finally:
            bus1.close()
        # 释放后可重新获取
        fd3 = os.open(tmp.name, os.O_RDWR)
        try:
            fcntl.flock(fd3, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(fd3, fcntl.LOCK_UN)
        finally:
            os.close(fd3)


def test_pre_park_inserted_before_folding_home(monkeypatch):
    # 当前高腕俯仰（85°）折叠回 home（J2=-65°, J4=40°）时必须触发 pre-park
    curr = {
        1: kinematics.joint_deg_to_tick(1, 0.0),
        2: kinematics.joint_deg_to_tick(2, 10.0),
        3: kinematics.joint_deg_to_tick(3, -15.0),
        4: kinematics.joint_deg_to_tick(4, 85.0),
        5: kinematics.joint_deg_to_tick(5, -90.0),
        6: 3000,
    }
    home = {
        1: kinematics.joint_deg_to_tick(1, 0.0),
        2: kinematics.joint_deg_to_tick(2, -65.0),
        3: kinematics.joint_deg_to_tick(3, 75.0),
        4: kinematics.joint_deg_to_tick(4, 40.0),
        5: kinematics.joint_deg_to_tick(5, 0.0),
        6: 1600,
    }
    assert _needs_pre_park(curr, home) is True
    pre = build_pre_park_ticks(curr)
    assert abs(kinematics.joint_tick_to_deg(4, pre[4]) - PRE_PARK_JOINT_DEG[4]) < 0.5
    assert pre[6] == curr[6]

    waypoints: list[dict[int, int]] = []

    def fake_exec(bus, start, target, **kw):
        waypoints.append(dict(target))
        return SimpleNamespace(
            achieved_ticks=dict(target),
            achieved_pose=kinematics.fk_ticks(target),
            elapsed_s=0.1,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.presets.execute_safe_trajectory", fake_exec)
    bus = MagicMock()
    already, _ = safe_move_to_preset(bus, curr, home)
    assert already is False
    assert len(waypoints) >= 2
    assert waypoints[-2][4] == pre[4]
    assert waypoints[-1] == home


def test_gripper_timeout_triggers_relief_and_warning():
    goals: list[int] = []

    class StuckBus:
        def set_torque(self, *a, **kw):
            pass

        def set_goal(self, sid, pos, **kw):
            goals.append(pos)

        def read_status(self, sid):
            # 持续轻微抖动导致无法收敛，且高负载 700
            return SimpleNamespace(position=2200 + (len(goals) % 2) * 20, load=700)

    # 动态抖动模拟未收敛超时
    tick_seq = iter([2200, 2230, 2200, 2230, 2200, 2230, 2200, 2230, 2200])

    class OscillatingBus(StuckBus):
        def read_status(self, sid):
            return SimpleNamespace(position=next(tick_seq, 2210), load=700)

    res = execute_gripper(OscillatingBus(), open_gripper=True, timeout_s=0.15)
    assert res["timed_out"] is True
    assert "超时" in res["warning"]
    assert len(goals) >= 2  # 初次目标 + 超时泄压回退


def test_calibration_stroke_health_70_to_130_pct():
    ok = kinematics.check_gripper_stroke_health(3065, 1590)
    assert ok["ok"] is True and ok["level"] == "ok" and ok["ratio_pct"] == 100.0

    low_warn = kinematics.check_gripper_stroke_health(2400, 1590)
    assert low_warn["ok"] is False and low_warn["level"] == "warn"

    high_warn = kinematics.check_gripper_stroke_health(3650, 1590)
    assert high_warn["ok"] is False and high_warn["level"] == "warn"

    severe = kinematics.check_gripper_stroke_health(1900, 1590)
    assert severe["ok"] is False and severe["level"] == "error"


def test_post_lift_secondary_grasp_verification_detects_slip(monkeypatch):
    # 模拟闭爪时夹住 (holding=True, tick=2080)，但抬升后复读 6 号舵机已合拢到空闭 (tick=1605)
    hover_ticks = {
        1: kinematics.joint_deg_to_tick(1, -10.0),
        2: kinematics.joint_deg_to_tick(2, 0.0),
        3: kinematics.joint_deg_to_tick(3, 10.0),
        4: kinematics.joint_deg_to_tick(4, 80.0),
        5: kinematics.joint_deg_to_tick(5, -90.0),
        6: kinematics.gripper_open_tick(),
    }
    monkeypatch.setattr(
        "so101.motion.calibrated_pick._move_cartesian_linear",
        lambda bus, ticks, **kw: (dict(ticks), 0.1, False, False, 0.1),
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: (
            {"open": True, "elapsed_s": 0.05, "aborted": False, "holding": False, "gripper_tick": kinematics.gripper_open_tick()}
            if open_gripper
            else {"open": False, "elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 2080, "gripper_pct": 33.2}
        ),
    )
    read_calls = {"n": 0}

    def fake_read(bus, fallback):
        read_calls["n"] += 1
        out = dict(fallback)
        # 第 2 次读取是抬升后二次复核（第 1 次为闭爪后），模拟物体滑落后爪子闭合到 close_tick
        out[6] = kinematics.gripper_close_tick() + 5 if read_calls["n"] >= 2 else 2080
        return out

    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", fake_read)
    monkeypatch.setattr("so101.motion.calibrated_pick.time.sleep", lambda _s: None)

    res = execute_descend_and_pick(MagicMock(), hover_ticks, surface_z_mm=-5.0, object_height_mm=63.0)
    assert res["holding_pre_lift"] is True
    assert res["slipped_after_lift"] is True
    assert res["holding"] is False
    assert res["ok"] is False
    assert "滑落" in res["reason"]


def test_camera_hub_rejects_stale_frame():
    w = _StreamWorker("/dev/video99", 640, 480, 30, 0)
    w.ensure_started = lambda *a, **kw: None  # type: ignore[method-assign]
    w._latest_jpeg = b"\xff\xd8old\xff\xd9"
    w._frame_seq = 5
    w._last_frame_ts = time.monotonic() - 3.0  # 3 秒前的过期旧图
    with pytest.raises(RuntimeError, match="已过期"):
        w.capture_fresh(min_seq=5, timeout_s=0.1, max_age_s=1.0)


def test_camera_hub_deduplicates_by_id_and_video_node():
    from so101.hardware.camera_hub import CameraHub

    with tempfile.TemporaryDirectory() as td:
        real_dev = os.path.join(td, "video4")
        open(real_dev, "wb").close()
        sym_dev = os.path.join(td, "by-id-realsense-index4")
        os.symlink(real_dev, sym_dev)

        hub = CameraHub()
        w1 = hub.get_worker(sym_dev, 640, 480, 30, 180)
        w2 = hub.get_worker(real_dev, 640, 480, 30, 180)
        assert w1 is w2
        assert hub.get_active_worker(sym_dev) is w1
        assert hub.get_active_worker(real_dev) is w1

