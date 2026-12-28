"""放置松爪后口沿安全垂直撤离与桌面感知 move_relative 净空单元测试。"""
from __future__ import annotations

import math
from typing import Any
from unittest.mock import MagicMock

import pytest

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.handlers.cartesian import handle_move_relative, handle_move_to
from so101.domain.agent import AgentRunSpec
from so101.domain.pose import MotionResult
from so101.motion import calibrated_pick as cp


def _make_start_ticks(x: float, y: float, z: float, *, pitch: float = 82.0, roll: float = 0.0, grip: int = 1750) -> dict[int, int]:
    sol, _, msg = kinematics.solve_ik_flexible_pitch(x, y, z, preferred_pitch_deg=pitch, roll_deg=roll)
    assert sol is not None, f"起始位 IK 求解失败: {msg}"
    return {**sol, 6: grip}


def test_container_drop_retreat_clears_rim_without_scan_ticks(monkeypatch: pytest.MonkeyPatch) -> None:
    """容器投放（target_height_mm=88, post_release_scan_ticks=None）空爪撤离须纯垂直越过 rim_z + 40mm，不虚爬 held clear_z 且无停顿。"""
    surface_z = -104.0
    target_h = 88.0
    rim_z = surface_z + target_h  # -16.0mm
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)

    events: list[tuple[str, dict[str, Any]]] = []
    released = {"done": False}

    def fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        end_pose = kinematics.fk_ticks(last)
        # 模拟融合落位阶段轻微下垂 6mm（更贴近口沿），验证空爪撤离仍严格垂直抬高至 safe_rim_z
        if not released["done"]:
            sol_droop, _, _ = kinematics.solve_ik_flexible_pitch(
                end_pose["x_mm"],
                end_pose["y_mm"],
                end_pose["z_mm"] - 6.0,
                preferred_pitch_deg=90.0,
                roll_deg=0.0,
                seed_ticks=last,
            )
            if sol_droop is not None:
                last = {**last, **sol_droop}
                end_pose = kinematics.fk_ticks(last)
        events.append(("path", {"n_wps": len(wps), "z": round(end_pose["z_mm"], 1), **kw}))
        return MotionResult(achieved_ticks=last, achieved_pose=end_pose, elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        nxt = {**ticks, **sol}
        if not kw.get("keep_grip", True):
            nxt[6] = kinematics.gripper_open_tick()
        events.append((
            "linear",
            {
                "phase": "retreat" if released["done"] else "descend",
                "tx": round(tx, 1),
                "ty": round(ty, 1),
                "tz": round(tz, 1),
                "keep_grip": kw.get("keep_grip"),
                "trim": kw.get("enable_gravity_trim"),
                "settle": kw.get("settle_after_s"),
                "speed": kw.get("max_speed_rad_s"),
            },
        ))
        return nxt, 0.25, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
            events.append(("release", {}))
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=None,
    )

    assert res["ok"] is True and res["placed"] is True
    assert res["at_scan_pose"] is False
    retreat_calls = [info for kind, info in events if kind == "linear" and info["phase"] == "retreat"]
    assert len(retreat_calls) == 1
    ret = retreat_calls[0]
    # 必须纯垂直抬升（水平坐标与释放点一致），严格高于 rim_z + 40mm（不叠加 drop_z + 24mm，也不虚爬至持物 clear_z）
    assert abs(ret["tx"] - res["placed_xy_mm"][0]) < 0.2
    assert abs(ret["ty"] - res["placed_xy_mm"][1]) < 0.2
    assert abs(ret["tz"] - (rim_z + 40.0)) < 0.2
    assert ret["tz"] < res["clear_z_mm"] - 5.0
    assert ret["keep_grip"] is False
    assert ret["trim"] is False
    assert ret["settle"] == 0.0
    assert ret["speed"] == 2.85
    assert res["retreat_z_mm"] == ret["tz"]
    assert res["achieved"]["z_mm"] >= rim_z + 37.0


def test_container_drop_with_scan_ticks_lifts_vertically_before_horizontal_scan(monkeypatch: pytest.MonkeyPatch) -> None:
    """容器投放带 post_release_scan_ticks 时，须以紧融合（blend_ticks<=30）单段执行 [ret_wp, scan_wp]，先垂直脱离口沿再无停顿回扫描位。"""
    surface_z = -104.0
    target_h = 88.0
    rim_z = surface_z + target_h  # -16.0mm
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)
    scan_ticks = _make_start_ticks(170.0, 0.0, 120.0, pitch=55.0, roll=0.0, grip=kinematics.gripper_open_tick())

    timeline: list[tuple[str, dict[str, Any]]] = []
    released = {"done": False}

    def fake_path(bus, ticks, wps, **kw):
        start_pose = kinematics.fk_ticks(ticks)
        wp_poses = [kinematics.fk_ticks(w) for w in wps]
        last = dict(wps[-1])
        end_pose = wp_poses[-1]
        timeline.append((
            "path",
            {
                "after_release": released["done"],
                "n_wps": len(wps),
                "wp_poses": wp_poses,
                "start_z": round(start_pose["z_mm"], 1),
                "end_z": round(end_pose["z_mm"], 1),
                "blend_ticks": kw.get("blend_ticks"),
                "settle": kw.get("settle_after_s"),
                "speed": kw.get("max_speed_rad_s"),
                "trim": kw.get("enable_gravity_trim"),
            },
        ))
        return MotionResult(achieved_ticks=last, achieved_pose=end_pose, elapsed_s=0.35, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        nxt = {**ticks, **sol}
        if not kw.get("keep_grip", True):
            nxt[6] = kinematics.gripper_open_tick()
        timeline.append((
            "linear",
            {
                "after_release": released["done"],
                "tx": round(tx, 1),
                "ty": round(ty, 1),
                "tz": round(tz, 1),
                "settle": kw.get("settle_after_s"),
                "trim": kw.get("enable_gravity_trim"),
                "speed": kw.get("max_speed_rad_s"),
            },
        ))
        return nxt, 0.25, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
            timeline.append(("release", {}))
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=scan_ticks,
    )

    assert res["ok"] is True and res["placed"] is True and res["at_scan_pose"] is True
    rel_idx = next(i for i, (k, _) in enumerate(timeline) if k == "release")
    post_events = timeline[rel_idx + 1 :]
    # 松爪后无单独线性抬停，直接单次紧融合轨迹 [ret_wp, scan_wp]
    assert len(post_events) == 1
    assert post_events[0][0] == "path"
    ret_info = post_events[0][1]
    assert ret_info["n_wps"] == 2
    assert ret_info["blend_ticks"] is not None and ret_info["blend_ticks"] <= 30
    assert ret_info["speed"] == 2.90
    assert ret_info["settle"] == 0.10
    assert ret_info["trim"] is True
    # 第一路点 ret_wp 必须位于释放点正上方空爪安全高度（rim_z + 40mm，且低于持物 clear_z）
    ret_wp_pose = ret_info["wp_poses"][0]
    assert abs(ret_wp_pose["x_mm"] - res["placed_xy_mm"][0]) < 1.5
    assert abs(ret_wp_pose["y_mm"] - res["placed_xy_mm"][1]) < 1.5
    assert ret_wp_pose["z_mm"] >= rim_z + 39.0
    assert ret_wp_pose["z_mm"] < res["clear_z_mm"] - 5.0
    assert res["retreat_z_mm"] >= rim_z + 40.0 - 0.1


def test_container_retreat_falls_back_on_ik_failure_instead_of_skipping_vertical_lift(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """最高 safe_rim_z 逆解失败时，必须阶梯降级到次高口沿安全高度完成垂直脱离并融合回扫描位，绝不静默跳过垂直抬升。"""
    surface_z = -104.0
    target_h = 88.0
    rim_z = surface_z + target_h  # -16.0mm
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)
    scan_ticks = _make_start_ticks(170.0, 0.0, 120.0, pitch=55.0, roll=0.0, grip=kinematics.gripper_open_tick())

    released = {"done": False}
    retreat_attempts: list[float] = []
    post_path_calls: list[dict[str, Any]] = []
    orig_solve_ik = kinematics.solve_ik_flexible_pitch

    def fake_solve_ik(x, y, z, **kw):
        if released["done"]:
            retreat_attempts.append(round(float(z), 1))
            if len(retreat_attempts) == 1:
                return None, 99.0, "模拟最高撤离点不可达"
        return orig_solve_ik(x, y, z, **kw)

    def fake_path(bus, ticks, wps, **kw):
        if released["done"]:
            post_path_calls.append({
                "n_wps": len(wps),
                "ret_z": round(kinematics.fk_ticks(wps[0])["z_mm"], 1),
                "blend_ticks": kw.get("blend_ticks"),
            })
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = orig_solve_ik(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        nxt = {**ticks, **sol}
        return nxt, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.kinematics, "solve_ik_flexible_pitch", fake_solve_ik)
    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=scan_ticks,
    )

    assert res["ok"] is True and res["at_scan_pose"] is True
    assert len(retreat_attempts) == 2
    assert retreat_attempts[1] < retreat_attempts[0]
    assert retreat_attempts[1] >= rim_z + 22.0 - 0.1
    assert len(post_path_calls) == 1
    assert post_path_calls[0]["n_wps"] == 2
    assert post_path_calls[0]["blend_ticks"] <= 30
    assert post_path_calls[0]["ret_z"] >= rim_z + 21.0
    assert res["retreat_z_mm"] == retreat_attempts[1]


def test_flat_table_drop_retreats_safely_and_fast(monkeypatch: pytest.MonkeyPatch) -> None:
    """平桌放置（target_height_mm=0）保持两段精准轻放（开重力积分），松爪后无停顿快速垂直撤离（>= max(drop_z+24, local_z+32)）。"""
    surface_z = -104.0
    start_ticks = _make_start_ticks(200.0, 40.0, 30.0, pitch=82.0, roll=0.0)
    released = {"done": False}
    descent_calls: list[dict[str, Any]] = []
    retreat_calls: list[dict[str, Any]] = []

    def fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        rec = {
            "tz": round(tz, 1),
            "trim": kw.get("enable_gravity_trim"),
            "settle": kw.get("settle_after_s"),
            "speed": kw.get("max_speed_rad_s"),
        }
        if released["done"]:
            retreat_calls.append(rec)
        else:
            descent_calls.append(rec)
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=230.0,
        place_y_mm=-10.0,
        surface_z_mm=surface_z,
        place_height_mm=20.0,
        held_width_mm=24.0,
        held_height_mm=24.0,
        target_height_mm=0.0,
        roll_deg=0.0,
        post_release_scan_ticks=None,
    )

    assert res["ok"] is True and res["placed"] is True
    # 精准平桌下探仍保持 enable_gravity_trim=True
    assert any(c["trim"] is True and c["speed"] == 1.95 for c in descent_calls)
    assert len(retreat_calls) == 1
    expected_z = max(res["drop_z_mm"] + 24.0, surface_z + 32.0)
    assert abs(retreat_calls[0]["tz"] - expected_z) <= 0.2
    assert retreat_calls[0]["settle"] == 0.0
    assert retreat_calls[0]["speed"] == 2.85
    assert retreat_calls[0]["trim"] is False
    assert res["retreat_z_mm"] == retreat_calls[0]["tz"]
    # 平桌撤离不强行猛拉到过高的巡航高度
    assert retreat_calls[0]["tz"] <= res["drop_z_mm"] + 34.0


def test_far_container_drop_fuses_transit_and_drop_with_feedforward_no_trim(monkeypatch: pytest.MonkeyPatch) -> None:
    """远端容器投放（r > 255mm, refine_xy_callback=None）须单次融合越障+前馈下探，禁用重力积分微调消除到位后二次蹭动。"""
    surface_z = -80.0
    target_h = 50.0
    start_ticks = _make_start_ticks(200.0, 40.0, 120.0, pitch=82.0, roll=0.0)
    place_x, place_y = 260.0, -130.0  # r ≈ 290.7mm > 255mm

    released = {"done": False}
    pre_release_paths: list[dict[str, Any]] = []
    pre_release_linears: list[dict[str, Any]] = []

    def fake_path(bus, ticks, wps, **kw):
        poses = [kinematics.fk_ticks(w) for w in wps]
        if not released["done"]:
            pre_release_paths.append({
                "n_wps": len(wps),
                "poses": poses,
                "blend_ticks": kw.get("blend_ticks"),
                "speed": kw.get("max_speed_rad_s"),
                "trim": kw.get("enable_gravity_trim"),
                "settle": kw.get("settle_after_s"),
            })
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=poses[-1], elapsed_s=0.35, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        if not released["done"]:
            pre_release_linears.append({
                "tx": round(tx, 1),
                "ty": round(ty, 1),
                "tz": round(tz, 1),
                "trim": kw.get("enable_gravity_trim"),
                "speed": kw.get("max_speed_rad_s"),
            })
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=place_x,
        place_y_mm=place_y,
        surface_z_mm=surface_z,
        place_height_mm=85.0,
        held_width_mm=24.0,
        held_height_mm=24.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        refine_xy_callback=None,
        post_release_scan_ticks=None,
    )

    assert res["ok"] is True and res["placed"] is True
    # 起点已处于高空，无需额外爬升，越障+下探融合为单次 execute_cartesian_path（无独立线性下探）
    assert pre_release_linears == []
    assert len(pre_release_paths) == 1
    fused = pre_release_paths[0]
    assert fused["n_wps"] >= 2
    assert fused["blend_ticks"] == 40
    assert fused["speed"] == 2.75
    assert fused["trim"] is False
    assert fused["settle"] == 0.0

    # 校验前馈补偿：drop_wp 相对标称 (dx, dy, drop_z) 沿径向适度外延且 Z 适度上抬
    clear_pose = fused["poses"][-2]
    drop_pose = fused["poses"][-1]
    assert abs(clear_pose["z_mm"] - res["clear_z_mm"]) < 2.0
    nom_dx, nom_dy, _ = kinematics.compensate_single_jaw_xy(
        place_x,
        place_y,
        res["drop_z_mm"],
        object_width_mm=24.0,
        pitch_deg=90.0,
        roll_deg=0.0,
        seed_ticks=start_ticks,
        clearance_mm=0.0,
        grip_center_up_mm=min(18.0, 24.0 * 0.25),
    )
    r_nom = math.hypot(nom_dx, nom_dy)
    r_drop = math.hypot(drop_pose["x_mm"], drop_pose["y_mm"])
    assert r_nom > 255.0
    assert r_drop > r_nom + 2.0
    assert r_drop <= r_nom + 18.0
    assert drop_pose["z_mm"] > res["drop_z_mm"] + 1.0
    assert drop_pose["z_mm"] <= res["drop_z_mm"] + 13.0

    # 带 refine_xy_callback 时走两段式，远端容器垂降仍应用前馈偏移且禁用重力积分
    released["done"] = False
    pre_release_paths.clear()
    pre_release_linears.clear()
    res_ref = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=place_x,
        place_y_mm=place_y,
        surface_z_mm=surface_z,
        place_height_mm=85.0,
        held_width_mm=24.0,
        held_height_mm=24.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        refine_xy_callback=lambda: None,
        post_release_scan_ticks=None,
    )
    assert res_ref["ok"] is True
    assert len(pre_release_linears) == 1
    assert pre_release_linears[0]["trim"] is False
    assert pre_release_linears[0]["speed"] == 2.75
    assert math.hypot(pre_release_linears[0]["tx"], pre_release_linears[0]["ty"]) > r_nom + 2.0
    assert pre_release_linears[0]["tz"] > res_ref["drop_z_mm"] + 1.0


def _make_session_ctx(
    init_ticks: dict[int, int],
    *,
    surface_z_mm: float | None = -104.0,
    table_plane: list[float] | None = None,
    cruise_z: float = 70.0,
    grasp_z: float = -94.0,
    held_object_height_mm: float | None = None,
) -> tuple[SessionContext, list[dict[str, float]]]:
    moves: list[dict[str, float]] = []
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="抓起桌上的积木"),
        bus=MagicMock(),
        dry_arm=None,
        init_ticks=dict(init_ticks),
        handeye_calib=None,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        scan_ticks_map=None,
        cruise_z=cruise_z,
        grasp_z=grasp_z,
        held_object_height_mm=held_object_height_mm,
    )

    def fake_run_ticks(src_ticks: dict[int, int], dst_ticks: dict[int, int]) -> MotionResult:
        pose = kinematics.fk_ticks(dst_ticks)
        moves.append({
            "x_mm": round(pose["x_mm"], 1),
            "y_mm": round(pose["y_mm"], 1),
            "z_mm": round(pose["z_mm"], 1),
        })
        return MotionResult(
            achieved_ticks=dict(dst_ticks),
            achieved_pose=pose,
            elapsed_s=0.25,
            blocked=False,
            aborted=False,
        )

    ctx.run_ticks = fake_run_ticks  # type: ignore[method-assign]
    return ctx, moves


def test_move_relative_at_hover_height_does_not_yank_to_cruise_z() -> None:
    """已处于标定桌面上方 ~80mm 悬停高度（Z=-24mm, surface_z=-104mm）时，move_relative 水平微调不得硬拉至 Z=70mm。"""
    hover_ticks = _make_start_ticks(220.0, 0.0, -24.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    hover_pose = kinematics.fk_ticks(hover_ticks)
    ctx, moves = _make_session_ctx(hover_ticks, surface_z_mm=-104.0, cruise_z=70.0, grasp_z=-94.0)

    out, _, _, _, _ = handle_move_relative(
        ctx,
        {"direction": "left", "distance_mm": 25.0, "why": "左移微调对准"},
        dict(hover_ticks),
    )

    assert out["unreachable"] is False
    assert "safety_note" not in out
    # 仅执行 1 次水平平移，不先猛拉抬升到 Z=70mm
    assert len(moves) == 1
    assert abs(moves[0]["z_mm"] - hover_pose["z_mm"]) <= 3.0
    assert moves[0]["z_mm"] < 0.0  # 绝不被拉到 Z=70mm
    assert abs(moves[0]["y_mm"] - (hover_pose["y_mm"] + 25.0)) <= 3.0


def test_move_relative_when_truly_low_still_lifts_safely_before_horizontal_move() -> None:
    """处于极低空（Z=-85mm，仅高出桌面 19mm）时，move_relative 仍须先原地垂直抬升至安全桌面净空再平移。"""
    low_ticks = _make_start_ticks(220.0, 0.0, -85.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    low_pose = kinematics.fk_ticks(low_ticks)
    ctx, moves = _make_session_ctx(low_ticks, surface_z_mm=-104.0, cruise_z=70.0, grasp_z=-94.0)

    out, _, _, _, _ = handle_move_relative(
        ctx,
        {"direction": "left", "distance_mm": 25.0, "why": "低空横移测试"},
        dict(low_ticks),
    )

    assert out["unreachable"] is False
    assert "safety_note" in out
    assert "毫米" in out["safety_note"] and "mm" not in out["safety_note"]
    # 必须分两段：先在原水平位置垂直抬升至 table_safe_z (-104+65=-39mm)，再水平平移
    assert len(moves) == 2
    assert math.hypot(moves[0]["x_mm"] - low_pose["x_mm"], moves[0]["y_mm"] - low_pose["y_mm"]) <= 3.0
    assert -44.0 <= moves[0]["z_mm"] <= -34.0  # 合理抬至桌面上方 65mm，而非猛拉至 +70mm
    assert abs(moves[1]["y_mm"] - (low_pose["y_mm"] + 25.0)) <= 3.0
    assert -44.0 <= moves[1]["z_mm"] <= -34.0


def test_move_relative_respects_held_object_height_and_uncalibrated_fallback() -> None:
    """验证已知较高物高（55mm）会相应提高桌面净空阈值，且未标定时回退至 cruise_z 护栏。"""
    # 1) 标定桌面 -104mm，已知物高 55mm -> 安全净空 = -104 + (55+35) = -14mm
    #    当前在 -28mm（高于普通 65mm，但低于 90mm），应触发抬升至 ~-14mm
    mid_ticks = _make_start_ticks(220.0, 0.0, -28.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    ctx_tall, moves_tall = _make_session_ctx(
        mid_ticks, surface_z_mm=-104.0, cruise_z=70.0, grasp_z=-94.0, held_object_height_mm=55.0
    )
    out_tall, _, _, _, _ = handle_move_relative(
        ctx_tall, {"direction": "left", "distance_mm": 25.0}, dict(mid_ticks)
    )
    assert out_tall["unreachable"] is False
    assert "safety_note" in out_tall
    assert len(moves_tall) == 2
    assert -18.0 <= moves_tall[0]["z_mm"] <= -10.0

    # 2) 未标定桌面（surface_z_mm=None）时仍沿用 cruise_z=70mm 护栏
    uncal_ticks = _make_start_ticks(220.0, 0.0, 20.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    ctx_uncal, moves_uncal = _make_session_ctx(
        uncal_ticks, surface_z_mm=None, table_plane=None, cruise_z=70.0, grasp_z=10.0
    )
    out_uncal, _, _, _, _ = handle_move_relative(
        ctx_uncal, {"direction": "left", "distance_mm": 25.0}, dict(uncal_ticks)
    )
    assert out_uncal["unreachable"] is False
    assert "safety_note" in out_uncal
    assert len(moves_uncal) == 2
    assert moves_uncal[0]["z_mm"] >= 66.0


def test_container_retreat_skips_horizontal_scan_when_all_vertical_ik_candidates_fail(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """容器投放松爪后若所有垂直脱离候选高度均逆解失败，严禁直接横移回扫描位（防横向扫撞容器壁）。"""
    surface_z = -104.0
    target_h = 88.0
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)
    scan_ticks = _make_start_ticks(170.0, 0.0, 120.0, pitch=55.0, roll=0.0, grip=kinematics.gripper_open_tick())

    released = {"done": False}
    retreat_attempts: list[float] = []
    post_release_path_calls: list[int] = []
    orig_solve_ik = kinematics.solve_ik_flexible_pitch

    def fake_solve_ik(x, y, z, **kw):
        if released["done"]:
            retreat_attempts.append(round(float(z), 1))
            return None, 99.0, "模拟所有垂直撤离候选点均不可达"
        return orig_solve_ik(x, y, z, **kw)

    def fake_path(bus, ticks, wps, **kw):
        if released["done"]:
            post_release_path_calls.append(len(wps))
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = orig_solve_ik(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.kinematics, "solve_ik_flexible_pitch", fake_solve_ik)
    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=scan_ticks,
    )

    assert res["ok"] is True and res["placed"] is True
    assert len(retreat_attempts) >= 2
    assert post_release_path_calls == []
    assert res["at_scan_pose"] is False


def test_move_to_from_low_height_to_high_tz_preserves_requested_z() -> None:
    """标定桌面上从低空（Z=-85mm）调用 move_to 到高空（z_mm=60.0）时，须先脱离低空再到达 Z=60mm，不得被下压至 horiz_clear_z=-39mm。"""
    low_ticks = _make_start_ticks(220.0, 0.0, -85.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    low_pose = kinematics.fk_ticks(low_ticks)
    ctx, moves = _make_session_ctx(low_ticks, surface_z_mm=-104.0, cruise_z=70.0, grasp_z=-94.0)

    out, _, _, _, _ = handle_move_to(
        ctx,
        {"x_mm": 220.0, "y_mm": 40.0, "z_mm": 60.0, "pitch_deg": 82.0},
        dict(low_ticks),
    )

    assert out["unreachable"] is False
    assert out["target"]["z_mm"] == 60.0
    assert len(moves) == 2
    # 第一段在原水平位置垂直抬离低空至 horiz_clear_z (~-39mm)
    assert math.hypot(moves[0]["x_mm"] - low_pose["x_mm"], moves[0]["y_mm"] - low_pose["y_mm"]) <= 3.0
    assert -44.0 <= moves[0]["z_mm"] <= -34.0
    # 第二段完整到达请求的高空目标 Z=60mm（绝不下压回 -39mm）
    assert abs(moves[1]["y_mm"] - 40.0) <= 3.0
    assert abs(moves[1]["z_mm"] - 60.0) <= 3.0


def test_fused_waypoints_reset_settle_state_on_handoff(monkeypatch: pytest.MonkeyPatch) -> None:
    """多路点融合轨迹切入末段时必须重置 settled/stopped_streak/wp_elapsed，避免把首段停稳误判为末段受阻。"""
    from so101.hardware.servo_bus import ServoReading
    from so101.motion import trajectory

    start = {1: 2048, 2: 2000, 3: 2000, 4: 2600, 5: 2048, 6: 1500}
    wp0 = {1: 2048, 2: 2020, 3: 2000, 4: 2600, 5: 2048, 6: 1500}
    wp1 = {1: 2048, 2: 2220, 3: 1850, 4: 2450, 5: 2048, 6: 1500}

    clock = {"t": 0.0}

    class _FakeClock:
        @staticmethod
        def monotonic() -> float:
            return clock["t"]

        @staticmethod
        def sleep(dt: float) -> None:
            clock["t"] += float(dt)

    class _HandoffBus:
        def __init__(self) -> None:
            self.pos = dict(start)
            self.goal = dict(start)
            self.reads = 0

        def sync_set_goals(self, goals: dict[int, int]) -> None:
            self.goal.update({int(k): int(v) for k, v in goals.items()})

        def sync_set_torque(self, ids, enable: bool) -> None:
            pass

        def sync_set_acceleration(self, ids, accel: int) -> None:
            pass

        def sync_set_goal_speeds(self, speeds: dict[int, int]) -> None:
            pass

        def read_status(self, sid: int) -> ServoReading:
            if sid == 1:
                self.reads += 1
                clock["t"] += 0.04
                # 前 14 拍停留在 start（距 wp0=20 ticks <= blend_ticks=40 前先模拟稳态超过 0.5s），
                # 直到切入 wp1 后才开始以每拍 35 ticks 向 wp1 移动
                if self.goal[2] >= 2100:
                    for k in (1, 2, 3, 4, 5):
                        d = self.goal[k] - self.pos[k]
                        step = max(-35, min(35, d))
                        self.pos[k] += step
                elif self.reads >= 14:
                    self.pos[2] = wp0[2]
            return ServoReading(id=sid, position=self.pos[sid], load=80)

    monkeypatch.setattr(trajectory, "time", _FakeClock)
    monkeypatch.setattr(trajectory, "clamp_joint_tick_to_limits", lambda sid, t: int(t))
    monkeypatch.setattr(trajectory, "wrist_tick_ranges", lambda: [(0, 4095)])

    bus = _HandoffBus()
    mr = trajectory.execute_cartesian_path(
        bus,  # type: ignore[arg-type]
        start,
        [wp0, wp1],
        timeout_s=5.0,
        keep_vertical=False,
        settle_after_s=0.0,
        blend_ticks=40,
        max_speed_rad_s=2.75,
        enable_gravity_trim=False,
    )
    assert mr.blocked is False
    assert mr.aborted is False
    assert max(abs(mr.achieved_ticks[sid] - wp1[sid]) for sid in range(1, 6)) <= 10


def test_far_drop_ff_tapers_near_outer_reach_boundary() -> None:
    """远端容器前馈偏移在 r>250mm 充分补偿重力径向短少与 Z 下垂，仅在真正工作空间外沿（r>360mm）衰减。"""
    from so101.motion.place_primitives import _compute_far_drop_ff

    def _lead(r_val: float) -> tuple[float, float, bool]:
        dx = r_val * 0.8
        dy = -r_val * 0.6
        fx, fy, fz, is_far = _compute_far_drop_ff(dx, dy, -10.0, 55.0, is_container_drop=True)
        return math.hypot(fx - dx, fy - dy), fz - (-10.0), is_far

    lead_240, z_240, far_240 = _lead(240.0)
    assert far_240 is False
    assert lead_240 == pytest.approx(0.0, abs=1e-6)

    lead_285, z_285, far_285 = _lead(285.0)
    assert far_285 is True
    assert 8.5 <= lead_285 <= 11.0
    assert 5.5 <= z_285 <= 8.0

    lead_325, z_325, far_325 = _lead(325.0)
    assert far_325 is True
    assert 15.0 <= lead_325 <= 17.6
    assert 11.0 <= z_325 <= 12.6

    lead_380, z_380, far_380 = _lead(380.0)
    assert far_380 is True
    assert lead_380 < lead_325
    assert z_380 == pytest.approx(12.5, abs=1e-6)


def test_container_drop_skips_redundant_lift_when_already_safely_above_rim(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """高容器投放时 place_height_mm=160 应受 max_rim_drop_h (+18mm) 限制；若松爪后已 >= rim_z+36mm，不再额外抬升。"""
    surface_z = -104.0
    target_h = 88.0
    rim_z = surface_z + target_h  # -16.0mm
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)
    released = {"done": False}
    retreat_calls: list[dict[str, Any]] = []

    def fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        end_pose = kinematics.fk_ticks(last)
        # 模拟实际停在 rim_z + 36.5mm（满足 safe_rim_z - 4.0）
        sol_hi, _, _ = kinematics.solve_ik_flexible_pitch(
            end_pose["x_mm"],
            end_pose["y_mm"],
            rim_z + 36.5,
            preferred_pitch_deg=90.0,
            roll_deg=0.0,
            seed_ticks=last,
        )
        assert sol_hi is not None
        last = {**last, **sol_hi}
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        if released["done"]:
            retreat_calls.append({"tx": tx, "ty": ty, "tz": tz})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        nxt = {**ticks, **sol}
        return nxt, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=160.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=None,
    )

    assert res["ok"] is True and res["placed"] is True
    # held_bottom_drop = max(8.0, 22*0.45, 22*0.45) = 9.9 -> max_rim_drop_h = 88.0 + 9.9 + 18.0 = 115.9
    expected_drop_z = surface_z + target_h + 9.9 + 18.0
    assert res["drop_z_mm"] == pytest.approx(expected_drop_z, abs=0.2)
    assert retreat_calls == []


def test_hover_xy_does_not_plunge_down_when_already_above_transit_z(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """离开高容器（curr_z=+60mm）飞向较低目标（transit_z<20mm, hover_z<0mm）时，execute_hover_xy 不得先原地垂降到 transit_z。"""
    surface_z = -104.0
    start_ticks = _make_start_ticks(235.0, -15.0, 60.0, pitch=85.0, roll=0.0, grip=kinematics.gripper_open_tick())
    captured_wps: list[list[dict[str, float]]] = []

    def fake_path(bus, ticks, wps, **kw):
        captured_wps.append([kinematics.fk_ticks(w) for w in wps])
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_hover_xy(
        MagicMock(),
        start_ticks,
        target_x_mm=195.0,
        target_y_mm=30.0,
        surface_z_mm=surface_z,
        hover_clearance_mm=80.0,
        corridor_obstacle_z_mm=88.0,
        object_width_mm=24.0,
        roll_deg=0.0,
    )

    assert res["ok"] is True
    assert len(captured_wps) == 1
    wp_poses = captured_wps[0]
    # 应仅有 wp_over (tx, ty, transit_z) 与 wp_hover (tx, ty, hover_z)，无原地垂降的 wp_lift
    assert len(wp_poses) == 2
    assert math.hypot(wp_poses[0]["x_mm"] - 235.0, wp_poses[0]["y_mm"] - (-15.0)) > 25.0
    assert wp_poses[0]["z_mm"] > wp_poses[1]["z_mm"] + 10.0


def test_descend_and_pick_accepts_large_roll_chord_xy_shift_and_pairs_reject(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """悬停改角（roll=0 -> +77.1°, dist=36.1mm）须按弦长放宽接纳目标 XY；超限拒收 XY 时必须同步取消改角。"""
    surface_z = -100.8
    start_ticks = _make_start_ticks(195.7, 39.2, -14.3, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    linear_calls: list[dict[str, Any]] = []

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append({"tx": round(tx, 1), "ty": round(ty, 1), "tz": round(tz, 1), "roll": round(float(kw.get("roll_deg", 0.0)), 1)})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.0

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: {**fb, 6: 1650})
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda *a, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1650, "load": 180},
    )

    # 1. 复现 ba721faa288c #5：roll=0 -> +77.1°，新单爪偏置目标距悬停点 36.1mm，须成对接受 XY 与新腕角且无 gap_unknown
    res_ok = cp.execute_descend_and_pick(
        MagicMock(),
        start_ticks,
        surface_z_mm=surface_z,
        object_height_mm=29.7,
        object_width_mm=35.3,
        roll_deg=77.1,
        target_xy_mm=(179.1, 7.1),
        max_target_xy_shift_mm=38.0,
        object_center_xy_mm=(203.8, 1.1),
    )
    assert res_ok["ok"] is True
    assert not res_ok.get("gap_unknown")
    # 目标 (179.1, 7.1) 已被成对接受（随后定爪净隙闭环按安全余量微退 ~2.7mm 至 176.4）
    assert abs(linear_calls[0]["tx"] - 179.1) <= 4.0
    assert abs(linear_calls[0]["ty"] - 7.1) <= 2.0
    assert math.hypot(linear_calls[0]["tx"] - 195.7, linear_calls[0]["ty"] - 39.2) > 30.0
    assert abs(linear_calls[0]["roll"] - 77.1) <= 0.5

    # 2. 超出旋转弦长上限（100mm）：XY 被拒收的同时必须回退到原腕角 0°，严禁“只拧腕不移 XY”
    linear_calls.clear()
    res_rej = cp.execute_descend_and_pick(
        MagicMock(),
        start_ticks,
        surface_z_mm=surface_z,
        object_height_mm=29.7,
        object_width_mm=35.3,
        roll_deg=77.1,
        target_xy_mm=(195.7, 139.2),
        max_target_xy_shift_mm=38.0,
    )
    assert res_rej["ok"] is True
    assert abs(linear_calls[0]["tx"] - 195.7) <= 1.5
    assert abs(linear_calls[0]["ty"] - 39.2) <= 1.5
    assert abs(linear_calls[0]["roll"] - 0.0) <= 1.5


def test_descend_and_pick_recenters_on_gap_unknown(monkeypatch: pytest.MonkeyPatch) -> None:
    """轻度偏离张合轴（触发 across_p > w/2 + 8）时，闭环自动重居中并标记 gap_recentered 而非放弃。"""
    surface_z = -106.0
    start_ticks = _make_start_ticks(215.0, 105.0, -23.2, pitch=90.0, roll=-40.9, grip=kinematics.gripper_open_tick())
    linear_calls: list[dict[str, Any]] = []

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append({"tx": round(tx, 1), "ty": round(ty, 1), "roll": round(float(kw.get("roll_deg", 0.0)), 1)})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.0

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: {**fb, 6: 1650})
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda *a, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1650, "load": 180},
    )

    res = cp.execute_descend_and_pick(
        MagicMock(),
        start_ticks,
        surface_z_mm=surface_z,
        object_height_mm=30.0,
        object_width_mm=35.8,
        roll_deg=-40.9,
        object_center_xy_mm=(238.9, 79.7),
    )
    assert res["ok"] is True
    assert res.get("gap_recentered") is True
    assert not res.get("gap_unknown")
    assert math.hypot(linear_calls[0]["tx"] - 215.0, linear_calls[0]["ty"] - 105.0) > 10.0


def test_far_hover_ff_and_far_container_retreat_boost(monkeypatch: pytest.MonkeyPatch) -> None:
    """验证远端悬停前馈（<=240mm 无偏、285mm 外延上抬、>305mm 衰减）以及远端容器撤离上抬补偿。"""
    from so101.motion.pick_primitives import _compute_far_hover_ff

    assert _compute_far_hover_ff(200.0, 0.0, -20.0) == (200.0, 0.0, -20.0)
    fx_285, fy_285, fz_285 = _compute_far_hover_ff(285.0, 0.0, -20.0)
    assert fx_285 == pytest.approx(285.0 + 45.0 * 0.16, abs=0.1)
    assert fy_285 == pytest.approx(0.0, abs=1e-6)
    assert fz_285 == pytest.approx(-20.0 + 45.0 * 0.16, abs=0.1)

    fx_315, _, fz_315 = _compute_far_hover_ff(315.0, 0.0, -20.0)
    assert 0.0 < (fx_315 - 315.0) < (fx_285 - 285.0)
    assert fz_315 == pytest.approx(-10.0, abs=0.1)

    # 远端容器撤离（r ≈ 291mm > 255mm）须优先尝试 safe_rim_z + ret_ff_z；近端容器保持精确 rim_z + 40.0
    surface_z = -104.0
    target_h = 88.0
    rim_z = surface_z + target_h  # -16.0mm
    start_ticks = _make_start_ticks(200.0, 40.0, 60.0, pitch=82.0, roll=0.0)
    released = {"done": False}
    retreat_zs: list[float] = []

    def fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        end_pose = kinematics.fk_ticks(last)
        if not released["done"]:
            sol_lo, _, _ = kinematics.solve_ik_flexible_pitch(
                end_pose["x_mm"], end_pose["y_mm"], rim_z + 10.0, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=last
            )
            if sol_lo is not None:
                last = {**last, **sol_lo}
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        if released["done"]:
            retreat_zs.append(round(float(tz), 1))
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.1

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"elapsed_s": 0.1, "aborted": False, "holding": False}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res_far = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=260.0,
        place_y_mm=-130.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=None,
    )
    assert res_far["ok"] is True
    assert len(retreat_zs) == 1
    assert retreat_zs[0] > rim_z + 40.0 + 10.0

    released["done"] = False
    retreat_zs.clear()
    res_near = cp.execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=235.0,
        place_y_mm=-15.0,
        surface_z_mm=surface_z,
        place_height_mm=104.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=target_h,
        roll_deg=0.0,
        post_release_scan_ticks=None,
    )
    assert res_near["ok"] is True
    assert len(retreat_zs) == 1
    assert retreat_zs[0] == pytest.approx(rim_z + 40.0, abs=0.2)


def test_descend_and_pick_backs_off_negative_fixed_gap_instead_of_clamping_zero(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """复现 1e7a66cf17f7 #2：fixed_gap < 0 时禁止一刀切退让 0mm 硬砸，须优先张爪并部分/优先退让避开物体。"""
    surface_z = -105.0
    start_ticks = _make_start_ticks(300.0, 50.0, -26.0, pitch=88.0, roll=106.0, grip=1900)
    linear_calls: list[dict[str, Any]] = []

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append({"tx": round(tx, 1), "ty": round(ty, 1), "tz": round(tz, 1)})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.0

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: {**fb, 6: 1650})
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda *a, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1650, "load": 180},
    )

    # 模拟 fixed_edge 已落入爪尖后方 (-13mm)，同时物体较宽且动爪仅余 ~25mm
    fe_xy = (303.1, 64.2)
    me_xy = (346.8, 87.0)
    res = cp.execute_descend_and_pick(
        MagicMock(),
        start_ticks,
        surface_z_mm=surface_z,
        object_height_mm=28.0,
        object_width_mm=49.0,
        roll_deg=106.0,
        target_xy_mm=(316.0, 62.0),
        max_target_xy_shift_mm=38.0,
        object_center_xy_mm=(324.9, 75.6),
        object_jaw_edges_xy_mm=(fe_xy, me_xy),
    )
    assert res["ok"] is True
    assert float(res.get("fixed_gap_shift_mm", 0.0)) > 8.0
    assert float(res.get("fixed_gap_mm", -99.0)) >= 4.0
    assert float(res.get("moving_gap_mm", 0.0)) >= 2.0


def test_descend_and_pick_fuses_align_and_approach_without_diagonal_smash(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """fast_approach=True 且 align_xy_err > 6.5mm 时，须单次融合 [align_wp, approach_wp] 消除斜插擦顶与刹停抽搐。"""
    surface_z = -85.0
    start_ticks = _make_start_ticks(220.0, 20.0, 10.0, pitch=90.0, roll=0.0, grip=kinematics.gripper_open_tick())
    pose_h = kinematics.fk_ticks(start_ticks)
    path_calls: list[dict[str, Any]] = []
    linear_calls: list[dict[str, Any]] = []

    def fake_path(bus, ticks, wps, **kw):
        path_calls.append({
            "n_wps": len(wps),
            "poses": [kinematics.fk_ticks(w) for w in wps],
            "blend_ticks": kw.get("blend_ticks"),
            "settle_after_s": kw.get("settle_after_s"),
            "max_speed_rad_s": kw.get("max_speed_rad_s"),
            "enable_gravity_trim": kw.get("enable_gravity_trim"),
            "waypoint_speeds": kw.get("waypoint_speeds"),
            "waypoint_blends": kw.get("waypoint_blends"),
            "contact_stop_on_load": kw.get("contact_stop_on_load"),
            "contact_stop_from_wp_idx": kw.get("contact_stop_from_wp_idx"),
        })
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.25, blocked=False, aborted=False)

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append({"tx": round(tx, 1), "ty": round(ty, 1), "tz": round(tz, 1), "contact": bool(kw.get("contact_stop_on_load"))})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.0

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: {**fb, 6: 1650})
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda *a, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1650, "load": 180},
    )

    res = cp.execute_descend_and_pick(
        MagicMock(),
        start_ticks,
        surface_z_mm=surface_z,
        object_height_mm=25.0,
        object_width_mm=28.0,
        target_xy_mm=(pose_h["x_mm"] + 14.0, pose_h["y_mm"]),
        max_target_xy_shift_mm=38.0,
        fast_approach=True,
    )
    assert res["ok"] is True
    assert len(path_calls) == 1
    p = path_calls[0]
    # 融合为单次多速连续轨迹 [align_wp, approach_wp, grasp_wp]：高空全速，末段无缝降速并启用负载触停保护
    assert p["n_wps"] == 3
    assert p["enable_gravity_trim"] is False
    assert p["waypoint_speeds"][0] == pytest.approx(2.75)
    assert p["waypoint_speeds"][1] == pytest.approx(2.75)
    assert 0.8 <= p["waypoint_speeds"][2] <= 1.15
    assert p["contact_stop_on_load"] is True
    assert p["contact_stop_from_wp_idx"] == 2
    # wp0 在当前高位纯水平对齐，wp1 垂降至物顶安全高度，wp2 轻柔触桌
    assert p["poses"][0]["z_mm"] == pytest.approx(pose_h["z_mm"], abs=1.0)
    assert p["poses"][0]["z_mm"] > p["poses"][1]["z_mm"] + 10.0
    assert p["poses"][1]["z_mm"] > p["poses"][2]["z_mm"] + 10.0
    # 下探已全程融合，剩余仅 1 段持物垂直抬升
    assert len(linear_calls) == 1


def test_descend_and_pick_adds_outer_fixed_jaw_droop_pad_at_far_reach(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """远端（r=290mm）且固定爪位于外侧 +X（roll=-85°）时，need_fixed_mm 须高于内侧（roll=+85°）。"""
    surface_z = -102.0

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=kw.get("roll_deg", 0.0), seed_ticks=ticks
        )
        assert sol is not None
        return {**ticks, **sol}, 0.2, False, False, 0.0

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: {**fb, 6: 1650})
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda *a, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1650, "load": 180},
    )

    def _run(roll: float) -> float:
        tx, ty, _ = kinematics.compensate_single_jaw_xy(
            290.0, 0.0, -25.0, object_width_mm=34.0, pitch_deg=90.0, roll_deg=roll, clearance_mm=7.0
        )
        st = _make_start_ticks(tx, ty, -25.0, pitch=90.0, roll=roll, grip=kinematics.gripper_open_tick())
        res = cp.execute_descend_and_pick(
            MagicMock(),
            st,
            surface_z_mm=surface_z,
            object_height_mm=26.0,
            object_width_mm=34.0,
            roll_deg=roll,
            object_center_xy_mm=(290.0, 0.0),
        )
        assert res["ok"] is True
        return float(res["need_fixed_mm"])

    assert _run(-85.0) > _run(85.0) + 1.5


def test_hover_xy_lifts_over_container_with_tight_blend_and_start_table_z(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """离开筐口（curr_z=+13.6mm, corridor_obs=86mm）飞向较低桌面目标时，须按起点较高桌面高度抬至 +38mm 净空且 blend_ticks=35。"""
    surface_z = -105.0
    # 模拟桌面在筐口起点 y=-147mm 处略高、在目标 y=+30mm 处略低
    table_plane = [0.0, -0.05, -102.0]  # z(y=-147)=-94.65, z(y=+30)=-103.5
    start_ticks = _make_start_ticks(245.5, -147.4, 13.6, pitch=85.0, roll=0.0, grip=kinematics.gripper_open_tick())
    captured: dict[str, Any] = {}

    def fake_path(bus, ticks, wps, **kw):
        captured["wp_poses"] = [kinematics.fk_ticks(w) for w in wps]
        captured["blend_ticks"] = kw.get("blend_ticks")
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.3, blocked=False, aborted=False)

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_hover_xy(
        MagicMock(),
        start_ticks,
        target_x_mm=195.0,
        target_y_mm=30.0,
        surface_z_mm=surface_z,
        table_plane=table_plane,
        hover_clearance_mm=75.0,
        corridor_obstacle_z_mm=86.0,
        object_width_mm=28.0,
        roll_deg=0.0,
    )

    assert res["ok"] is True
    wp_poses = captured["wp_poses"]
    # 起点未达 ref_table_z + 86 + 38 = -94.65 + 124 = +29.35mm，必须先原地垂直抬升（wp_lift）再越障飞往目标
    assert len(wp_poses) == 3
    assert math.hypot(wp_poses[0]["x_mm"] - 245.5, wp_poses[0]["y_mm"] - (-147.4)) <= 3.0
    assert wp_poses[0]["z_mm"] >= (-94.65 + 86.0 + 37.0)
    assert captured["blend_ticks"] == 35


def test_refine_container_place_xy_from_3d_centers_full_rim_and_clipped_wall() -> None:
    """复现 4da95f7c / f00ba7b5 / 9379a613：用 3D 容器口沿中心与边缘裁切补偿纠正落到容器近边的问题，同时不误偏远墙单边。"""
    from so101.agent.handlers.helpers import _refine_container_place_xy_from_3d

    # 1) 完整双侧口沿（4da95f7c s02）：2D 视差落在近边 -171.4，3D 实测中心在 -213.0 -> 直接对齐 3D 容器中心
    rx, ry, meta = _refine_container_place_xy_from_3d(
        247.1,
        -171.4,
        {
            "reliable": True,
            "is_elevated": True,
            "valid_ratio": 0.92,
            "rim_height_mm": 84.9,
            "rim_center_xy_mm": [248.3, -213.0],
            "rim_span_xy_mm": [79.1, 65.8],
            "clipped_edges": [],
        },
        None,
        is_container_target=True,
    )
    assert meta is not None and meta["mode"] == "rim_center_3d"
    assert rx == pytest.approx(248.3, abs=0.2)
    assert ry == pytest.approx(-213.0, abs=0.2)

    # 2) 右边缘裁切单壁（f00ba7b5 s01）：仅拍到近侧壁 y=-179.7（span_y=19.8），沿远离相机方向推入框内中心约 -212mm
    rx2, ry2, meta2 = _refine_container_place_xy_from_3d(
        227.2,
        -179.3,
        {
            "reliable": True,
            "is_elevated": True,
            "valid_ratio": 0.949,
            "rim_height_mm": 88.0,
            "rim_center_xy_mm": [227.0, -179.7],
            "rim_span_xy_mm": [82.3, 19.8],
            "clipped_edges": ["right"],
        },
        None,
        is_container_target=True,
    )
    assert meta2 is not None and meta2["mode"] == "border_wall_offset_y"
    assert rx2 == pytest.approx(227.0, abs=0.2)
    assert -218.0 <= ry2 <= -207.0

    # 3) 未裁切单远壁（9379a613 s03）：clipped_edges 为空且 rim_c 距 dst 58mm -> 严禁误偏
    rx3, ry3, meta3 = _refine_container_place_xy_from_3d(
        279.5,
        -127.6,
        {
            "reliable": True,
            "is_elevated": True,
            "valid_ratio": 0.938,
            "rim_height_mm": 58.1,
            "rim_center_xy_mm": [281.4, -185.3],
            "rim_span_xy_mm": [88.7, 25.7],
            "clipped_edges": [],
        },
        None,
        is_container_target=True,
    )
    assert meta3 is None
    assert (rx3, ry3) == (279.5, -127.6)


def test_place_xy_one_shot_correction_closes_residual_sag_before_release(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """高容器投放首拍到位若仍残留 14mm 水平短少（9<err<=24.5 且未遇阻），松爪前须补发一拍直推微调对齐中心。"""
    surface_z = -100.0
    start_ticks = _make_start_ticks(190.0, -20.0, 90.0, pitch=82.0, roll=0.0)
    calls: list[dict[str, Any]] = []
    released = {"done": False}

    def fake_path(bus, ticks, wps, **kw):
        calls.append({"n_wps": len(wps), "maintain_grip": kw.get("maintain_grip")})
        last = dict(wps[-1])
        end_pose = kinematics.fk_ticks(last)
        if len(calls) == 1:
            # 模拟首拍即使有前馈，实测仍较真实目标中心向底座短少约 15mm
            sol_short, _, _ = kinematics.solve_ik_flexible_pitch(
                245.0 - 12.0,
                -185.0 + 14.0,
                end_pose["z_mm"] - 8.0,
                preferred_pitch_deg=90.0,
                roll_deg=0.0,
                seed_ticks=last,
            )
            assert sol_short is not None
            achieved = {**last, **sol_short}
        else:
            # 模拟第二拍仍有同方向轻微重力下垂，在前馈直推后精准落在目标中心附近
            sol_corr_real, _, _ = kinematics.solve_ik_flexible_pitch(
                end_pose["x_mm"] - 6.0,
                end_pose["y_mm"] + 6.0,
                end_pose["z_mm"] - 3.0,
                preferred_pitch_deg=90.0,
                roll_deg=0.0,
                seed_ticks=last,
            )
            achieved = {**last, **sol_corr_real} if sol_corr_real is not None else last
        return MotionResult(achieved, kinematics.fk_ticks(achieved), 0.35, False, False)

    def fake_gripper(bus, open_gripper=True, **kw):
        if open_gripper:
            released["done"] = True
        return {"open": open_gripper, "aborted": False, "timed_out": False, "holding": False, "elapsed_s": 0.1}

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        bus=object(),  # type: ignore[arg-type]
        curr_ticks=start_ticks,
        place_x_mm=245.0,
        place_y_mm=-185.0,
        surface_z_mm=surface_z,
        place_height_mm=110.0,
        held_width_mm=28.0,
        target_height_mm=85.0,
        roll_deg=0.0,
    )
    assert res["ok"] is True
    assert res["placed"] is True
    assert released["done"] is True
    # 至少包含：主融合投放 + 1 拍直推微调（均开启 maintain_grip=True）
    assert len(calls) >= 2
    assert calls[0]["maintain_grip"] is True
    assert calls[1]["maintain_grip"] is True
    assert float(res["release_xy_err_mm"]) <= 12.0


def test_hover_xy_keeps_start_roll_during_vertical_lift_and_rotates_during_flight(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """放完物品后起飞飞往下一目标时，wp_lift 必须保持当前腕角垂直离沿（紧融合 30 ticks），J5 旋转融入高空水平飞行。"""
    surface_z = -100.0
    start_ticks = _make_start_ticks(240.0, -170.0, -10.0, pitch=85.0, roll=-75.0, grip=kinematics.gripper_open_tick())
    captured: dict[str, Any] = {}

    def fake_path(bus, ticks, wps, **kw):
        captured["wp_poses"] = [kinematics.fk_ticks(w) for w in wps]
        captured["waypoint_blends"] = kw.get("waypoint_blends")
        last = dict(wps[-1])
        return MotionResult(last, kinematics.fk_ticks(last), 0.3, False, False)

    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_path)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_hover_xy(
        MagicMock(),
        start_ticks,
        target_x_mm=200.0,
        target_y_mm=30.0,
        surface_z_mm=surface_z,
        hover_clearance_mm=70.0,
        corridor_obstacle_z_mm=85.0,
        object_width_mm=28.0,
        roll_deg=35.0,
    )
    assert res["ok"] is True
    wp_poses = captured["wp_poses"]
    assert len(wp_poses) == 3
    # wp0 垂直脱离容器：保持原腕角 -75°，不原地甩腕；且采用紧融合半径 30 ticks 防碰框沿
    assert abs(wp_poses[0]["roll_deg"] - (-75.0)) < 3.0
    assert captured["waypoint_blends"][0] == 30
    # wp1 / wp2 高空飞往目标时同步转至目标腕角 +35°
    assert abs(wp_poses[1]["roll_deg"] - 35.0) < 3.0
    assert abs(wp_poses[2]["roll_deg"] - 35.0) < 3.0
