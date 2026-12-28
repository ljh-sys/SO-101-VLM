"""机械臂提速与物理安全护栏回归单元测试。"""
from __future__ import annotations

from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock, patch

from so101 import kinematics
from so101.domain.pose import MotionResult
from so101.motion import calibrated_pick as cp
from so101.motion.presets import safe_move_to_preset
from so101.motion.trajectory import (
    DEFAULT_MAX_JOINT_SPEED_RAD_S,
    DEFAULT_SERVO_ACCEL,
    TICKS_PER_RAD,
    _compute_proportional_speeds,
)


def test_trajectory_defaults_and_proportional_speed_bounds() -> None:
    # 默认速度与平滑加速度提升在安全可控区间内
    assert DEFAULT_MAX_JOINT_SPEED_RAD_S >= 2.4
    assert DEFAULT_SERVO_ACCEL == 36

    start = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2600}
    # 1. 上限保护：即使请求极高速度，也不得突破 3.4 rad/s 与 2650 ticks/s 安全硬件天花板
    wp_big = {1: 2648, 2: 2068, 3: 2068, 4: 2068, 5: 2068, 6: 2600}
    sp_cap = _compute_proportional_speeds(start, [wp_big], max_speed_rad_s=8.0)
    assert sp_cap[1] == min(2650, int(round(3.4 * TICKS_PER_RAD)))
    assert all(spd <= 2650 for spd in sp_cap.values())
    # 单段路径小行程辅轴保底速度提升至 300 ticks/s
    assert sp_cap[2] == 300 and sp_cap[5] == 300

    # 2. 多段路径下承重俯仰轴 J2/J3/J4 保底速度提升至 520 ticks/s，J1/J5 保底 300 ticks/s
    wp_mid = {1: 2348, 2: 2058, 3: 2058, 4: 2058, 5: 2058, 6: 2600}
    sp_multi = _compute_proportional_speeds(start, [wp_mid, wp_big], max_speed_rad_s=2.85)
    assert sp_multi[1] == int(round(2.85 * TICKS_PER_RAD))
    assert sp_multi[2] == 520 and sp_multi[3] == 520 and sp_multi[4] == 520
    assert sp_multi[5] == 300

    # 3. 轻柔低速（如贴桌 0.55 rad/s）时保底速度绝不反超请求上限 peak_ticks_s
    sp_gentle = _compute_proportional_speeds(start, [wp_mid, wp_big], max_speed_rad_s=0.55)
    expected_gentle_peak = max(320, int(round(0.55 * TICKS_PER_RAD)))
    assert sp_gentle[1] == expected_gentle_peak
    assert all(spd <= expected_gentle_peak for spd in sp_gentle.values())


def test_hover_xy_uses_brisk_speed_with_sharp_capture_settle() -> None:
    captured_kw: dict[str, Any] = {}

    def _fake_path(bus, ticks, wps, **kw):
        captured_kw.update(kw)
        last = dict(wps[-1])
        return MotionResult(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.3,
            blocked=False,
            aborted=False,
        )

    with patch.object(cp.motion, "execute_cartesian_path", side_effect=_fake_path):
        res = cp.execute_hover_xy(
            MagicMock(),
            dict(kinematics.SAFE_HOME_TICKS),
            target_x_mm=210.0,
            target_y_mm=30.0,
            surface_z_mm=-85.0,
            hover_clearance_mm=75.0,
            object_width_mm=28.0,
        )

    assert res["ok"] is True
    assert float(captured_kw["max_speed_rad_s"]) >= 2.8
    assert captured_kw["settle_after_s"] == 0.02
    assert captured_kw["enable_gravity_trim"] is False


def test_descend_and_pick_brisk_approach_but_gentle_table_touch_and_smooth_lift() -> None:
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 20.0, 10.0, preferred_pitch_deg=90.0, roll_deg=0.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    pose_h = kinematics.fk_ticks(hover_ticks)

    linear_calls: list[dict[str, Any]] = []

    def _fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append(
            {
                "tz": round(float(tz), 1),
                "max_speed_rad_s": kw.get("max_speed_rad_s"),
                "contact_stop_on_load": bool(kw.get("contact_stop_on_load", False)),
                "keep_grip": bool(kw.get("keep_grip", False)),
            }
        )
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
        )
        nxt = dict(ticks)
        if sol:
            nxt.update(sol)
        return nxt, 0.2, False, False, 0.0

    bus = MagicMock()
    bus.read_status.return_value = SimpleNamespace(position=1850, load=180, error=None)

    # 1. fast_approach=True：高空逼近与末段触桌融合为单次多速轨迹（高空 >= 2.5 rad/s，末段 <= 1.15 rad/s 且末段启用 contact_stop_on_load），持物抬升平滑温和
    path_calls: list[dict[str, Any]] = []

    def _fake_path(bus_arg, ticks_arg, wps_arg, **kw):
        path_calls.append(dict(kw, n_wps=len(wps_arg)))
        last = dict(wps_arg[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.35, blocked=False, aborted=False)

    with (
        patch.object(cp.motion, "execute_cartesian_path", side_effect=_fake_path),
        patch.object(cp, "_move_cartesian_linear", side_effect=_fake_linear),
        patch.object(cp.motion, "read_arm_ticks", side_effect=lambda b, fb: {**fb, 6: 1850}),
        patch.object(
            cp.motion,
            "execute_gripper",
            return_value={"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1850, "load": 180},
        ),
        patch.object(cp.time, "sleep", return_value=None),
    ):
        res_fast = cp.execute_descend_and_pick(
            bus,
            hover_ticks,
            surface_z_mm=-85.0,
            object_height_mm=25.0,
            object_width_mm=28.0,
            target_xy_mm=(pose_h["x_mm"] + 6.0, pose_h["y_mm"]),
            fast_approach=True,
        )

    assert res_fast["ok"] is True
    assert len(path_calls) == 1
    fused_desc = path_calls[0]
    assert fused_desc["n_wps"] == 2
    assert fused_desc["contact_stop_on_load"] is True
    assert fused_desc["contact_stop_from_wp_idx"] == 1
    assert float(fused_desc["waypoint_speeds"][0]) >= 2.5
    assert 0.8 <= float(fused_desc["waypoint_speeds"][1]) <= 1.15
    assert len(linear_calls) == 1
    post_lift = linear_calls[0]
    assert post_lift["keep_grip"] is True
    assert 2.1 <= float(post_lift["max_speed_rad_s"]) <= 2.45

    # 2. 空抓回扫描位使用 brisk 速度 >= 2.8 rad/s，且普通非 fast_approach 末段下探 <= 1.15 rad/s
    linear_calls.clear()
    preset_calls: list[dict[str, Any]] = []

    def _fake_preset(bus_arg, ticks_arg, tgt_arg, **kw):
        preset_calls.append(dict(kw))
        return False, MotionResult(
            achieved_ticks=dict(tgt_arg),
            achieved_pose=kinematics.fk_ticks(tgt_arg),
            elapsed_s=0.3,
            blocked=False,
            aborted=False,
        )

    with (
        patch.object(cp, "_move_cartesian_linear", side_effect=_fake_linear),
        patch.object(cp.motion, "read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
        patch.object(
            cp.motion,
            "execute_gripper",
            return_value={
                "elapsed_s": 0.1,
                "aborted": False,
                "holding": False,
                "gripper_tick": kinematics.gripper_close_tick() + 4,
                "load": 30,
            },
        ),
        patch.object(cp.motion, "safe_move_to_preset", side_effect=_fake_preset),
        patch.object(cp.time, "sleep", return_value=None),
    ):
        res_empty = cp.execute_descend_and_pick(
            bus,
            hover_ticks,
            surface_z_mm=-85.0,
            object_height_mm=25.0,
            object_width_mm=28.0,
            fast_approach=False,
            empty_return_scan_ticks=dict(kinematics.SAFE_HOME_TICKS),
        )

    assert res_empty["holding"] is False
    assert res_empty.get("returned_to_scan") is True
    touch_calls = [c for c in linear_calls if c["contact_stop_on_load"]]
    assert touch_calls and all(float(c["max_speed_rad_s"]) <= 1.15 for c in touch_calls)
    assert preset_calls and float(preset_calls[0]["max_speed_rad_s"]) >= 2.8

    # 3. 扁矮贴桌物（<=18mm）末段触桌保持更轻柔 <= 0.90 rad/s 防砸桌
    linear_calls.clear()
    path_calls.clear()
    with (
        patch.object(cp.motion, "execute_cartesian_path", side_effect=_fake_path),
        patch.object(cp, "_move_cartesian_linear", side_effect=_fake_linear),
        patch.object(cp.motion, "read_arm_ticks", side_effect=lambda b, fb: {**fb, 6: 1850}),
        patch.object(
            cp.motion,
            "execute_gripper",
            return_value={"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1850, "load": 180},
        ),
        patch.object(cp.time, "sleep", return_value=None),
    ):
        res_flush = cp.execute_descend_and_pick(
            bus,
            hover_ticks,
            surface_z_mm=-85.0,
            object_height_mm=10.0,
            object_width_mm=12.0,
            fast_approach=True,
        )
    assert res_flush["ok"] is True
    assert len(path_calls) == 1
    assert path_calls[0]["contact_stop_on_load"] is True
    assert float(path_calls[0]["waypoint_speeds"][-1]) <= 0.90


def test_safe_move_to_preset_defaults_brisk_and_honors_override(monkeypatch) -> None:
    captured_speeds: list[float | None] = []

    def _fake_path(bus, start, wps, **kw):
        captured_speeds.append(kw.get("max_speed_rad_s"))
        last = dict(wps[-1])
        return MotionResult(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.2,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.presets.execute_cartesian_path", _fake_path)
    start = dict(kinematics.SAFE_HOME_TICKS)
    target = {**start, 1: start[1] + 220}

    already1, _ = safe_move_to_preset(MagicMock(), start, target)
    already2, _ = safe_move_to_preset(MagicMock(), start, target, max_speed_rad_s=1.25)

    assert already1 is False and already2 is False
    assert len(captured_speeds) == 2
    assert captured_speeds[0] is not None and float(captured_speeds[0]) >= 2.5
    assert captured_speeds[1] == 1.25
