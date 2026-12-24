"""P0 安全、硬件底线与强同步回归单元测试。"""
from __future__ import annotations

import fcntl
import os
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from so101 import kinematics
from so101.core import config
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

    # 严重欠压仍判 critical（机械臂可能卸力砸桌，必须锁停）
    crit = evaluate_bus_health(
        {"1": {"voltage": 9.5, "temperature": 61}},
        nominal_12v=True,
    )
    assert crit["ok"] is False and crit["level"] == "critical"
    assert any("欠压" in a for a in crit["alerts"])

    # 过温只告警不升级 critical：温度数值不得让整条运行链路被系统级锁停
    hot = evaluate_bus_health(
        {"1": {"voltage": 11.8, "temperature": 61}},
        nominal_12v=True,
    )
    assert hot["level"] == "warn"
    assert any("过温" in a or "高温" in a or "温度偏高" in a for a in hot["alerts"])

    # 极高温同样只告警，不进入 critical
    very_hot = evaluate_bus_health(
        {"1": {"voltage": 11.8, "temperature": 85}},
        nominal_12v=True,
    )
    assert very_hot["level"] == "warn"

    # 总线干扰产生的失真温度尖刺（>110°C，如 150°C）自动过滤，不触发假高温告警
    spike = evaluate_bus_health(
        {"2": {"voltage": 11.8, "temperature": 150}},
        nominal_12v=True,
    )
    assert spike["level"] == "ok" and spike["max_temperature"] is None


def test_poll_servo_transient_comm_debounce_and_immediate_hw_fault():
    """轮询遇到瞬时无响应先重试 1 次并经连续 3 帧防抖确认；真实硬件状态故障立即透传。"""
    from so101.hardware.runtime import ArmRuntime
    from so101.hardware.servo_bus import ServoReading

    rt = ArmRuntime.__new__(ArmRuntime)
    rt._comm_err_streak = {}

    class FakeBus:
        def __init__(self, seq):
            self.seq = list(seq)

        def read_status(self, sid):
            return self.seq.pop(0)

    good = ServoReading(id=5, position=2048, voltage=11.8, temperature=42)
    no_resp = ServoReading(id=5, error="servo 5: no response")
    hw_err = ServoReading(id=5, error="servo 5: status error 0x20 (过载)")
    prev_good = {
        "position": 2048, "goal": 2048, "temperature": 42, "voltage": 11.8,
        "speed": 0, "torque": 1, "moving": 0, "error": None,
    }

    # 1. 单帧抖动通过立即重试 1 次直接恢复，零误报
    r1 = rt._poll_servo_with_debounce(FakeBus([no_resp, good]), 5, prev_good)
    assert r1["error"] is None and r1["position"] == 2048 and rt._comm_err_streak[5] == 0

    # 2. 持续失联前 2 轮沿用上一帧健康数据防闪烁，第 3 轮确认上报故障
    bus_dead = FakeBus([no_resp] * 6)
    f1 = rt._poll_servo_with_debounce(bus_dead, 5, prev_good)
    assert f1["error"] is None and f1["position"] == 2048
    f2 = rt._poll_servo_with_debounce(bus_dead, 5, f1)
    assert f2["error"] is None and f2["position"] == 2048
    f3 = rt._poll_servo_with_debounce(bus_dead, 5, f2)
    assert f3["error"] == "servo 5: no response"

    # 3. 通信恢复后连续错误计数清零
    f4 = rt._poll_servo_with_debounce(FakeBus([good]), 5, f3)
    assert f4["error"] is None and rt._comm_err_streak[5] == 0

    # 4. 非通信类真实硬件故障（如过载状态位）首帧立即上报，不做防抖掩盖
    f5 = rt._poll_servo_with_debounce(FakeBus([hw_err]), 5, prev_good)
    assert f5["error"] == hw_err.error

    # 5. 温度滑动中值 + EMA + 迟滞滤波：吸收瞬时尖刺（94/150°C）与 ±1°C 边界抖动，同时真实升温可正常跟踪
    rt_t = ArmRuntime.__new__(ArmRuntime)
    rt_t._comm_err_streak = {}
    noisy_seq = [60, 61, 60, 94, 60, 150, 61, 60, 61, 60]
    outs = [rt_t._smooth_temperature(5, t) for t in noisy_seq]
    assert all(59 <= v <= 62 for v in outs), f"unexpected flicker: {outs}"
    # 持续升温至 72°C 后应平稳跟随上升至 >=70°C
    for _ in range(15):
        last_t = rt_t._smooth_temperature(5, 72)
    assert last_t >= 70


def test_act_policy_holding_guard_and_scan_j5_alignment():
    """ACT 闭环持物判定不得在张爪 65~70% 悬空时误报已夹持；旧标定 J5 分布模型启动时自动对齐扫描位 J5。"""
    from so101.policy.runner import _align_scan_target_for_policy, _is_policy_holding

    # 1. 复现 tennis_pick_act 截图误判：未执行闭爪、开度 69%（<= hold_max）绝不能判持物
    t_69 = kinematics.gripper_pct_to_tick(69.0)
    assert not _is_policy_holding(t_69, g_cmd_pct=68.4, g_load=None, close_commanded=False)
    # 即使曾经闭爪，若目标开度正在张开（释放阶段）也不算持物
    t_50 = kinematics.gripper_pct_to_tick(50.0)
    assert not _is_policy_holding(t_50, g_cmd_pct=58.0, g_load=120, close_commanded=True)
    # 真正闭爪夹住物体（压紧过冲或收窄至 <=55%）正确判持物
    assert _is_policy_holding(t_50, g_cmd_pct=36.0, g_load=None, close_commanded=True)
    t_64 = kinematics.gripper_pct_to_tick(64.0)
    assert _is_policy_holding(t_64, g_cmd_pct=58.0, g_load=None, close_commanded=True)
    # 空闭（低于 hold_min 且无负载）不判持物
    t_empty = kinematics.gripper_close_tick() + 5
    assert not _is_policy_holding(t_empty, g_cmd_pct=0.0, g_load=40, close_commanded=True)

    # 2. 训练期 J5 高度集中在 -91.5°±2.1° 而当前扫描位在 0.5° 时，自动对齐启动位 J5
    scan_ticks = {1: 2090, 2: 1373, 3: 2342, 4: 3051, 5: 2054, 6: 2973}
    tennis_stats = ([-11.3, -5.1, 7.9, 83.5, -91.46, 67.5], [22.6, 16.8, 16.3, 12.3, 2.08, 31.2])
    aligned, note = _align_scan_target_for_policy(scan_ticks, tennis_stats)
    assert note is not None and "J5" in note
    assert abs(kinematics.joint_tick_to_deg(5, aligned[5]) - (-91.46)) < 1.5
    # 其余 1~4/6 轴保持扫描位原刻度不变
    for sid in (1, 2, 3, 4, 6):
        assert aligned[sid] == scan_ticks[sid]

    # 3. 与当前标定一致的新模型（J5 均值 +3.2°±18.2°）保持原扫描位不改动
    cube_stats = ([-8.7, -30.3, 31.1, 65.2, 3.24, 15.1], [15.3, 60.3, 54.6, 14.8, 18.24, 14.4])
    same, note2 = _align_scan_target_for_policy(scan_ticks, cube_stats)
    assert note2 is None and same == scan_ticks


def test_cross_arm_eeprom_auto_adapt_and_j6_sync():
    """换任意陌生机械臂时：越界物理位置自动扩宽旧 EEPROM 限位、夹爪标定自动同步 J6 EEPROM 限位，防止上力矩弹开或堵转。"""
    from unittest.mock import patch
    from so101.api.routers.end_effector_calibration import _sync_j6_eeprom_limits_if_needed
    from so101.hardware.runtime import ensure_servo_eeprom_covers_position
    from so101.hardware.servo_bus import REG_LOCK, REG_MIN_ANGLE_LIMIT, REG_TORQUE_ENABLE
    from so101.motion.trajectory import (
        clamp_joint_tick_to_limits,
        clear_hardware_joint_limits,
        get_hardware_joint_limits,
        set_hardware_joint_limits,
    )

    # 1. 验证 ServoBus.write_angle_limits 严格按 断力矩 -> 解锁EEPROM -> 写0x09..0x0C -> 重新加锁 时序执行
    ops: list[tuple] = []
    fake_self = SimpleNamespace()
    fake_self.write_u8 = lambda sid, reg, val, ignore_status=False: ops.append(("u8", sid, reg, val))
    fake_self.write = lambda sid, reg, data, ignore_status=False: ops.append(("w", sid, reg, bytes(data)))
    fake_self.read_raw = lambda sid, reg, n: (0, bytes([1131 & 0xFF, 1131 >> 8, 2638 & 0xFF, 2638 >> 8]))
    res_w = ServoBus.write_angle_limits(fake_self, 6, 1131, 2638)
    assert res_w == (1131, 2638)
    assert ops[0] == ("u8", 6, REG_TORQUE_ENABLE, 0)
    assert ops[1] == ("u8", 6, REG_LOCK, 0)
    assert ops[2][0] == "w" and ops[2][2] == REG_MIN_ANGLE_LIMIT and len(ops[2][3]) == 4
    assert ops[3] == ("u8", 6, REG_LOCK, 1)

    # 2. 复现陌生机械臂 J6 物理闭爪 1151 < 旧 EEPROM 限位 1414：自动扩宽并刷新运行期缓存
    writes: list[tuple[int, int, int]] = []
    class MockBus:
        def write_angle_limits(self, sid, lo, hi):
            writes.append((sid, lo, hi))
            return (lo, hi)
        def lock_in_place(self, sid, **kw):
            return {"raw": 1151}

    set_hardware_joint_limits({3: (980, 3189), 6: (1414, 2915)})
    try:
        bus = MockBus()
        # 正常范围内不写 EEPROM
        assert ensure_servo_eeprom_covers_position(bus, 6, 1800) is None
        assert writes == []
        # 物理闭爪 1151 < 1414 -> 自动扩宽下限至 1131
        expanded = ensure_servo_eeprom_covers_position(bus, 6, 1151)
        assert expanded == (1131, 2915)
        assert get_hardware_joint_limits()[6] == (1131, 2915)
        assert clamp_joint_tick_to_limits(6, 1151) == 1151
        # J5 连续腕轴永不改写 EEPROM
        assert ensure_servo_eeprom_covers_position(bus, 5, 50) is None

        # 3. 夹爪标定记录 (close=1151, open=2618) 后自动同步 J6 完整双端 EEPROM 限位 (1131, 2638)
        with (
            patch("so101.api.routers.end_effector_calibration.runtime.bus", return_value=bus),
            patch("so101.api.routers.end_effector_calibration.runtime.teach_mode", return_value=False),
        ):
            synced = _sync_j6_eeprom_limits_if_needed(2618, 1151)
        assert synced == (1131, 2638)
        assert get_hardware_joint_limits()[6] == (1131, 2638)
    finally:
        clear_hardware_joint_limits()


def test_servo_thermal_status_bit_never_blocks_motion():
    """固件过热位 0x04 必须只告警不阻断：温度再高也不能让示教/上力矩/数据采集整链停摆。"""
    from so101.hardware.servo_bus import (
        THERMAL_STATUS_BIT,
        describe_status_bits,
        is_thermal_only_status,
    )

    # 过热位本身、过热+过载组合位都视为可继续运行
    assert is_thermal_only_status(THERMAL_STATUS_BIT)
    assert is_thermal_only_status(THERMAL_STATUS_BIT | 0x20)
    # 不含过热位的真实故障仍然拦截
    assert not is_thermal_only_status(0x20)
    assert not is_thermal_only_status(0x08)
    assert not is_thermal_only_status(0x00)
    # 中文描述保持可读，便于日志定位
    assert "过热保护" in describe_status_bits(THERMAL_STATUS_BIT | 0x20)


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

    captured_calls: list[tuple[list[dict[int, int]], dict]] = []

    def fake_path(bus, start, wps, **kw):
        captured_calls.append(([dict(w) for w in wps], dict(kw)))
        last = dict(wps[-1])
        return SimpleNamespace(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.1,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.presets.execute_cartesian_path", fake_path)
    bus = MagicMock()
    already, _ = safe_move_to_preset(bus, curr, home)
    assert already is False
    # 抬升 + pre-park + 最终归位合并为单次连续融合轨迹，不中途刹停、不触发重力补偿抽动
    assert len(captured_calls) == 1
    waypoints, kw = captured_calls[0]
    assert kw.get("enable_gravity_trim") is False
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


def test_gripper_close_timeout_does_not_rebound_open(monkeypatch):
    """闭爪即使超时也不得向张开方向反向回退（避免空爪被弹进持物区间或松脱小物体）。"""
    monkeypatch.setattr("so101.motion.gripper.gripper_open_tick", lambda: 3054)
    monkeypatch.setattr("so101.motion.gripper.gripper_close_tick", lambda: 1589)
    monkeypatch.setattr("so101.motion.gripper.gripper_relief_ticks", lambda: 40)
    monkeypatch.setattr("so101.motion.gripper.is_gripper_holding", lambda tick, load=None: tick >= 1625)

    goals: list[int] = []
    # 模拟低速下尚未到 1589 就触发短超时（持续缓慢下降到 1607）
    pos_seq = iter([1700, 1680, 1660, 1640, 1620, 1607])

    class SlowCloseBus:
        def set_torque(self, *a, **kw):
            pass

        def set_goal(self, sid, pos, **kw):
            goals.append(pos)

        def read_status(self, sid):
            return SimpleNamespace(position=next(pos_seq, 1607), load=89)

    res = execute_gripper(SlowCloseBus(), open_gripper=False, timeout_s=0.15)
    assert res["timed_out"] is True
    assert res["holding"] is False
    # 最终下发的目标绝不能大于最后实测位置（严禁反向张开 +40 弹到 1647）
    assert goals[-1] <= 1607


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


def test_thin_pen_dual_factor_holding_and_tight_close_tol(monkeypatch):
    # 模拟用户库里仍保留旧阈值 hold_min_tick=1649（open=3065, close=1590）的场景
    monkeypatch.setattr("so101.kinematics.gripper.gripper_open_tick", lambda: 3065)
    monkeypatch.setattr("so101.kinematics.gripper.gripper_close_tick", lambda: 1590)
    monkeypatch.setattr("so101.kinematics.gripper.gripper_hold_range", lambda: (1649, 2652))
    monkeypatch.setattr("so101.motion.gripper.gripper_open_tick", lambda: 3065)
    monkeypatch.setattr("so101.motion.gripper.gripper_close_tick", lambda: 1590)
    monkeypatch.setattr("so101.motion.gripper.gripper_relief_ticks", lambda: 40)

    # 1. 位置+负载双因子判定边界校验
    assert kinematics.is_gripper_holding(1644) is False  # 仅位置未到旧下限 1649
    assert kinematics.is_gripper_holding(1644, load=260) is True  # 细笔灰区 + 有效堵转负载
    assert kinematics.is_gripper_holding(1609, load=240) is True  # 笔尖位置 (+19 ticks) + 有效负载
    assert kinematics.is_gripper_holding(1614, load=60) is False  # 低负载不误判
    assert kinematics.is_gripper_holding(1598, load=450) is False  # 空闭硬顶 (+8 ticks < 16) 绝不误判
    assert kinematics.is_gripper_holding(2900, load=600) is False  # 接近全开不误判

    # 2. execute_gripper 闭爪夹细笔（即使高负载 >=550 也不得反向张爪泄压）
    pen_goals: list[int] = []
    pen_seq = iter([2400, 1900, 1650, 1644, 1644, 1644, 1644, 1644, 1644])

    class ThinPenBus:
        def set_torque(self, *a, **kw):
            pass

        def set_goal(self, sid, pos, **kw):
            pen_goals.append(pos)

        def read_status(self, sid):
            return SimpleNamespace(position=next(pen_seq, 1644), load=580)

    monkeypatch.setattr("so101.motion.gripper.time.sleep", lambda _s: None)
    pen_res = execute_gripper(ThinPenBus(), open_gripper=False, timeout_s=1.0)
    assert pen_res["holding"] is True
    assert pen_res["gripper_tick"] == 1644
    assert pen_res["load"] == 580
    # 初次目标 1590，高负载 580 时仅由稳力闭环做有界微退泄压（每次 +4 tick，上限 +16 tick），绝不大张丢物
    assert pen_goals[0] == 1590
    assert len(pen_goals) >= 2
    assert all(1590 <= g <= 1644 + 16 for g in pen_goals)

    # 3. 空爪闭合：tol=8 不会在 1614 提前退出，会继续走到 1595 收敛并判 holding=False
    empty_seq = iter([2500, 1900, 1614, 1605, 1595])

    class EmptyCloseBus(ThinPenBus):
        def read_status(self, sid):
            return SimpleNamespace(position=next(empty_seq, 1595), load=40)

    empty_res = execute_gripper(EmptyCloseBus(), open_gripper=False, timeout_s=1.0)
    assert empty_res["holding"] is False
    assert empty_res["gripper_tick"] == 1595


def test_descend_and_pick_thin_pen_post_lift_and_empty_pct(monkeypatch):
    monkeypatch.setattr("so101.kinematics.gripper.gripper_open_tick", lambda: 3065)
    monkeypatch.setattr("so101.kinematics.gripper.gripper_close_tick", lambda: 1590)
    monkeypatch.setattr("so101.kinematics.gripper.gripper_hold_range", lambda: (1649, 2652))

    hover_ticks = {
        1: kinematics.joint_deg_to_tick(1, -10.0),
        2: kinematics.joint_deg_to_tick(2, 0.0),
        3: kinematics.joint_deg_to_tick(3, 10.0),
        4: kinematics.joint_deg_to_tick(4, 80.0),
        5: kinematics.joint_deg_to_tick(5, -90.0),
        6: 3065,
    }
    monkeypatch.setattr(
        "so101.motion.calibrated_pick._move_cartesian_linear",
        lambda bus, ticks, **kw: (
            {**ticks, 6: ticks.get(6, 3065) if kw.get("keep_grip") else 3051},
            0.1,
            False,
            False,
            0.1,
        ),
    )
    monkeypatch.setattr("so101.motion.calibrated_pick.time.sleep", lambda _s: None)

    # 场景 A：细笔在 1644 tick + 负载 260 下，抬起后二次复核仍保持夹持
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {
            "open": False,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": True,
            "gripper_tick": 1644,
            "gripper_pct": 3.7,
            "load": 260,
        },
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.read_arm_ticks",
        lambda bus, fallback: {**fallback, 6: 1644},
    )
    pen_bus = MagicMock()
    pen_bus.read_status.return_value = SimpleNamespace(position=1644, load=260)
    res_pen = execute_descend_and_pick(pen_bus, hover_ticks, surface_z_mm=-5.0, object_height_mm=12.0)
    assert res_pen["holding"] is True
    assert res_pen["slipped_after_lift"] is False
    assert res_pen["gripper_tick"] == 1644
    assert res_pen["gripper_load"] == 260

    # 场景 B：空抓失败时，gripper_pct 应对应闭爪刻度（1602 → ~0.8%），而非抬升张开后的 3051（~99%）
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {
            "open": False,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": False,
            "gripper_tick": 1602,
            "gripper_pct": 0.8,
            "load": 35,
        },
    )
    res_empty = execute_descend_and_pick(MagicMock(), hover_ticks, surface_z_mm=-5.0, object_height_mm=12.0)
    assert res_empty["holding"] is False
    assert res_empty["gripper_tick"] == 1602
    assert res_empty["gripper_pct"] < 5.0
    assert res_empty["gripper_load"] == 35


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


def test_camera_hub_rebinds_after_usb_reenumeration():
    """USB 重枚举导致 /dev/videoN 漂移后，凭 by-id 身份重新绑定同一 worker，不得钉死旧节点永久断联。"""
    from so101.hardware.camera_hub import CameraHub

    with tempfile.TemporaryDirectory() as td:
        old_dev = os.path.join(td, "video4")
        open(old_dev, "wb").close()
        sym_dev = os.path.join(td, "by-id-realsense-index4")
        os.symlink(old_dev, sym_dev)

        hub = CameraHub()
        w1 = hub.get_worker(sym_dev, 640, 480, 30, 0)
        assert w1.device == old_dev

        # 模拟掉线重枚举：旧节点消失，by-id 指向新节点
        os.remove(old_dev)
        new_dev = os.path.join(td, "video6")
        open(new_dev, "wb").close()
        os.remove(sym_dev)
        os.symlink(new_dev, sym_dev)

        with w1._lock:
            assert w1._refresh_device_node_locked() is True
        assert w1.device == new_dev
        # hub 侧按新节点 / by-id 均应找回同一 worker（键迁移）
        assert hub.get_worker(sym_dev, 640, 480, 30, 0) is w1
        assert hub.get_active_worker(new_dev) is w1


def test_gripper_empty_close_locks_goal_in_place_to_prevent_idle_overheat(monkeypatch):
    """空爪闭到底(如 1597 vs close_tick=1589 差 8 ticks)后应原地锁目标，既不反向张开也避免顶死限位发烫。"""
    monkeypatch.setattr("so101.motion.gripper.gripper_open_tick", lambda: 3054)
    monkeypatch.setattr("so101.motion.gripper.gripper_close_tick", lambda: 1589)
    monkeypatch.setattr("so101.motion.gripper.is_gripper_holding", lambda tick, load=None: tick >= 1615)

    goals: list[int] = []

    class EmptyStopBus:
        def set_torque(self, *a, **kw):
            pass

        def set_goal(self, sid, pos, **kw):
            goals.append(pos)

        def read_status(self, sid):
            return SimpleNamespace(position=1597, load=45)

    res = execute_gripper(EmptyStopBus(), open_gripper=False, timeout_s=0.5)
    assert res["holding"] is False
    assert res["timed_out"] is False
    # 初次下发 1589，空闭收敛在 1597 后应锁至 1597 原地卸力
    assert goals == [1589, 1597]


def test_trajectory_open_stop_in_place_lock_prevents_idle_gripper_heat(monkeypatch):
    """轨迹结束时若夹爪张开自然停在 open_tick 前 16 ticks（如 3038 vs 3054），应原地锁目标防 6 号舵机空闲发烫。"""
    from so101.motion.trajectory import execute_safe_trajectory

    monkeypatch.setattr("so101.motion.trajectory.gripper_open_tick", lambda: 3054)
    pos = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2200}
    target = {**pos, 6: 3054}
    j6_locked: list[int] = []

    class OpenStopBus:
        def __init__(self):
            self.goal = dict(pos)

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            self.goal.update(goals)

        def set_goal(self, sid, val, **kw):
            if sid == 6:
                j6_locked.append(int(val))

        def read_status(self, sid):
            if sid == 6:
                pos[6] = min(3038, self.goal[6])
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=35)

    mr = execute_safe_trajectory(
        OpenStopBus(),
        dict(pos),
        target,
        timeout_s=2.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert not mr.aborted and not mr.blocked
    assert j6_locked == [3038]





def test_fast_release_uses_full_speed_with_safe_accel():
    """智能体放物松爪(fast_release=True)应以全速(GOAL_SPEED_MAX)及最大非零加速度(254)松爪；普通张爪与闭爪保持原速度。"""
    from so101.domain.servo import GOAL_SPEED_MAX
    from so101.motion.gripper import (
        GRIPPER_CLOSE_SPEED,
        GRIPPER_OPEN_SPEED,
        GRIPPER_RELEASE_ACCEL,
        GRIPPER_SAFE_ACCEL,
    )

    seen_speeds: list[int] = []
    seen_accels: list[int] = []

    class FastReleaseBus:
        def sync_set_acceleration(self, ids, accel):
            seen_accels.append(int(accel))

        def set_goal_with_speed(self, sid, pos, speed, ignore_status=False):
            seen_speeds.append(int(speed))

        def read_status(self, sid):
            return SimpleNamespace(position=2850, load=20, error=None)

    res_rel = execute_gripper(FastReleaseBus(), open_gripper=True, timeout_s=0.5, fast_release=True)
    assert res_rel["open"] is True
    assert GRIPPER_RELEASE_ACCEL == 254
    assert seen_speeds and seen_speeds[0] == GOAL_SPEED_MAX
    assert seen_accels and seen_accels[0] == GRIPPER_RELEASE_ACCEL and seen_accels[0] > 0

    seen_speeds.clear()
    seen_accels.clear()

    res_open = execute_gripper(FastReleaseBus(), open_gripper=True, timeout_s=0.5, fast_release=False)
    assert res_open["open"] is True
    assert GRIPPER_OPEN_SPEED == 900
    assert seen_speeds and seen_speeds[0] == GRIPPER_OPEN_SPEED
    assert seen_accels and seen_accels[0] == GRIPPER_SAFE_ACCEL

    seen_speeds.clear()
    seen_accels.clear()

    class CloseBus(FastReleaseBus):
        def read_status(self, sid):
            return SimpleNamespace(position=1450, load=20, error=None)

    execute_gripper(CloseBus(), open_gripper=False, timeout_s=0.5, fast_release=True)
    assert seen_speeds and seen_speeds[0] == GRIPPER_CLOSE_SPEED
    assert seen_accels and seen_accels[0] == GRIPPER_SAFE_ACCEL
