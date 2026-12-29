"""回归测试：动态 3D 球形臂展、J5 单圈禁区拦截、单动爪圆弧间隙模型与非扫描位严格外参。"""
from __future__ import annotations

import math
from contextlib import contextmanager
from types import SimpleNamespace
from typing import Iterator
from unittest.mock import MagicMock

import numpy as np

from so101 import kinematics
from so101.agent.harness import validate_tool_call
from so101.domain.rgbd_perception import camera_pose_at_ticks
from so101.kinematics import fk
from so101.motion.calibrated_pick import _moving_pad_span, _projected_grasp_gaps
from so101.motion.presets import safe_move_to_preset
from so101.motion.trajectory import (
    clear_hardware_joint_limits,
    execute_cartesian_path,
    reachable_grasp_roll,
    set_hardware_joint_limits,
    wrist_path_crosses_gap,
    wrist_tick_ranges,
)


@contextmanager
def _with_joint_calib(calib: dict[int, tuple[int, float]]) -> Iterator[None]:
    orig = fk.get_arm_joint_calib
    fk.get_arm_joint_calib = lambda: dict(calib)  # type: ignore[assignment]
    try:
        yield
    finally:
        fk.get_arm_joint_calib = orig  # type: ignore[assignment]


def test_spherical_reach_unlocks_far_tabletop_and_shrinks_at_high_z() -> None:
    # 1. 此前被 X_MAX=325 / R=335 误拦的远端桌面点 (365, 0, 0) 如今可精确求逆解
    sol_far, err_far, msg_far = kinematics.solve_ik_flexible_pitch(365.0, 0.0, 0.0, preferred_pitch_deg=90.0, roll_deg=-90.0)
    assert sol_far is not None, msg_far
    assert err_far <= 3.0

    # 2. 工具校验同样放行合理远端桌面点，并拒绝明显超出三维球形包络的目标
    v_ok = validate_tool_call("move_to", {"x_mm": 365.0, "y_mm": 0.0, "z_mm": 10.0})
    assert v_ok.ok is True
    v_far = validate_tool_call("move_to", {"x_mm": 460.0, "y_mm": 0.0, "z_mm": 50.0})
    assert v_far.ok is False

    # 3. 球形包络随高度 Z 变化：赤道面 (z≈117mm) 最大，高空 (z=250mm) 水平最大半径明显收窄
    r_mid = kinematics.max_horizontal_reach_mm(116.6)
    r_high = kinematics.max_horizontal_reach_mm(250.0)
    assert r_mid > r_high + 15.0
    ok_high_far, _ = kinematics.check_spherical_reach(r_mid - 5.0, 0.0, 250.0)
    assert ok_high_far is False


def test_j5_single_turn_gap_guard_blocks_wrap_crossing() -> None:
    # 模拟 J5 装机零偏 +180°：[-150°, +150°] 映射到单圈编码器时被 0/4095 拆分为两段，中间形成禁区
    calib = {1: (1, 0.0), 2: (1, 0.0), 3: (1, 0.0), 4: (1, 0.0), 5: (1, 180.0)}
    with _with_joint_calib(calib):
        clear_hardware_joint_limits()
        ranges = wrist_tick_ranges()
        assert len(ranges) == 2
        # 从左段跨越禁区到右段必须被判定为越界
        assert wrist_path_crosses_gap(ranges[0][1] - 50, ranges[1][0] + 50, ranges) is True
        # 同一区段内移动安全放行
        assert wrist_path_crosses_gap(ranges[0][0] + 20, ranges[0][1] - 20, ranges) is False

        # execute_cartesian_path 动臂前直接拦截，不向总线写入任何目标
        bus = MagicMock()
        start = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: ranges[0][1] - 50, 6: 2500}
        wp = {**start, 5: ranges[1][0] + 50}
        mr = execute_cartesian_path(bus, start, [wp], timeout_s=1.0)
        assert mr.blocked is True
        bus.sync_set_goals.assert_not_called()

        # reachable_grasp_roll 在当前合法区段内返回可达腕角
        r_deg = reachable_grasp_roll(ranges[0][0] + 120, 0.0, tolerance_deg=45.0)
        assert r_deg is None or ranges[0][0] <= fk.joint_deg_to_tick(5, r_deg) <= ranges[0][1]


def test_safe_move_to_preset_require_exact_j5_preserves_wrist_on_lift(monkeypatch) -> None:
    captured_wps: list[dict[int, int]] = []

    def fake_path(bus, start, wps, **kw):
        captured_wps.extend(wps)
        return kinematics.MotionResult(dict(wps[-1]), fk.fk_ticks(wps[-1]), 0.1, False, False)

    monkeypatch.setattr("so101.motion.presets.execute_cartesian_path", fake_path)
    sol_low, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 0.0, 10.0, preferred_pitch_deg=90.0, roll_deg=-90.0)
    assert sol_low is not None
    start = {**sol_low, 5: 1020, 6: 2600}
    preset = {**start, 2: start[2] - 80, 5: 1050}

    _, mr = safe_move_to_preset(MagicMock(), start, preset, require_exact_j5=True)
    assert not mr.blocked
    assert len(captured_wps) >= 2
    # 第一段低位原地抬升必须严格保留当前 J5=1020，不翻到另一侧
    assert captured_wps[0][5] == 1020


def test_moving_pad_span_and_projected_grasp_gaps() -> None:
    sol, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 40.0, 20.0, preferred_pitch_deg=90.0, roll_deg=-90.0)
    assert sol is not None
    ticks = {**sol, 6: kinematics.gripper_open_tick()}
    wrist = fk.fk_wrist_tf_ticks(ticks)
    span_narrow = _moving_pad_span(math.radians(25.0), 30.0, wrist)
    span_wide = _moving_pad_span(math.radians(65.0), 30.0, wrist)
    assert span_wide > span_narrow > 15.0

    # 将物体放在定爪 +e_x 方向 35mm 处（宽 40mm），两侧均应获得正净隙
    tip = fk.fk_ticks(ticks)
    ex, ey, _ = fk.jaw_opening_dir_world(ticks)
    obj_xy = (tip["x_mm"] + ex * 35.0, tip["y_mm"] + ey * 35.0)
    gaps = _projected_grasp_gaps(ticks, obj_xy, 40.0, tip["z_mm"] + 35.0)
    assert gaps is not None
    assert gaps[0] > 10.0 and gaps[1] > 10.0


def test_camera_pose_at_ticks_require_wrist_blocks_silent_scan_fallback() -> None:
    fx = fy = 400.0
    cx, cy = 320.0, 240.0
    dz = 226.0
    h_w2p = np.array(
        [
            [0.0, -fx / dz, cx],
            [-fy / dz, 0.0, cy + fy * 205.0 / dz],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    calib_no_scan = {
        "calibrated": True,
        "homography": np.linalg.inv(h_w2p).tolist(),
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -6.0,
    }
    # require_wrist=False 保持兼容回退；require_wrist=True 必须拒绝静默回退扫描位
    assert camera_pose_at_ticks(calib_no_scan, {}, require_wrist=False) is not None
    assert camera_pose_at_ticks(calib_no_scan, {}, require_wrist=True) is None
    assert camera_pose_at_ticks(calib_no_scan, dict(kinematics.SAFE_HOME_TICKS), require_wrist=True) is None


def _make_synthetic_handeye_calib() -> dict:
    # 桌面线性单应：u=500 -> y=0, u 增大向 -Y（右侧）；v=500 -> x=220, v 减小向 +X（前方）
    # pixel = (u_norm/1000 * 640, v_norm/1000 * 480)
    # x_mm = 220 + (240 - py) * 0.65, y_mm = (320 - px) * 0.65
    h_p2w = np.array(
        [
            [0.0, -0.65, 220.0 + 240.0 * 0.65],
            [-0.65, 0.0, 320.0 * 0.65],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return {
        "calibrated": True,
        "homography": h_p2w.tolist(),
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": 0.0,
        "scan_camera_pos_mm": [180.0, 0.0, 260.0],
    }


def test_aligned_place_roll_aligns_pen_to_pencil_case_across_j1_rotation() -> None:
    # 1. 在左侧 (200, +110, 25) 抓取沿 +X 方向（dx=140, dy=0）的笔
    grasp_roll, _, _ = kinematics.solve_perpendicular_roll_deg(
        200.0, 110.0, 25.0, 140.0, 0.0, pitch_deg=90.0, preferred_roll_deg=-90.0
    )
    grasp_sol, _, _ = kinematics.solve_ik_flexible_pitch(
        200.0, 110.0, 25.0, preferred_pitch_deg=90.0, roll_deg=grasp_roll
    )
    assert grasp_sol is not None
    skew = kinematics.compute_held_axis_skew_deg(grasp_sol, 140.0, 0.0)
    assert abs(skew) < 3.0

    # 2. 跨区放到右侧 (220, -110, 45) 沿 +Y 方向（dx=0, dy=180）的铅笔盒（J1 大幅偏航旋转）
    place_roll, rotated, axis_len, _ = kinematics.solve_aligned_place_roll_deg(
        220.0,
        -110.0,
        45.0,
        0.0,
        180.0,
        held_axis_skew_deg=skew,
        held_length_mm=140.0,
        pitch_deg=90.0,
        current_roll_deg=grasp_roll,
        seed_ticks=grasp_sol,
    )
    assert axis_len == 180.0
    assert rotated is True

    # 用正解核验放置姿态下手持笔轴在世界系 XY 确实平行于 (0, 1)
    place_sol, _, _ = kinematics.solve_ik_flexible_pitch(
        220.0, -110.0, 45.0, preferred_pitch_deg=90.0, roll_deg=place_roll, seed_ticks=grasp_sol
    )
    assert place_sol is not None
    T_p = fk.fk_wrist_tf_ticks(place_sol)
    sr, cr = math.sin(math.radians(skew)), math.cos(math.radians(skew))
    vx = T_p[0][0] * sr + T_p[0][1] * cr
    vy = T_p[1][0] * sr + T_p[1][1] * cr
    # 与目标轴 (0, 1) 的夹角（忽略 180° 首尾对称）应 < 3°
    ang_err = abs(math.degrees(math.atan2(abs(vx), abs(vy))))
    assert ang_err < 3.0

    # 3. 即使抓取时存在 22° 斜夹偏差，放置解算仍应精确补偿回目标长轴
    place_roll_skew, _, _, _ = kinematics.solve_aligned_place_roll_deg(
        220.0,
        -110.0,
        45.0,
        120.0,
        120.0,
        held_axis_skew_deg=22.0,
        held_length_mm=140.0,
        pitch_deg=90.0,
        current_roll_deg=-90.0,
    )
    sol_sk, _, _ = kinematics.solve_ik_flexible_pitch(
        220.0, -110.0, 45.0, preferred_pitch_deg=90.0, roll_deg=place_roll_skew
    )
    assert sol_sk is not None
    T_sk = fk.fk_wrist_tf_ticks(sol_sk)
    sr2, cr2 = math.sin(math.radians(22.0)), math.cos(math.radians(22.0))
    vx2 = T_sk[0][0] * sr2 + T_sk[0][1] * cr2
    vy2 = T_sk[1][0] * sr2 + T_sk[1][1] * cr2
    dot = abs((vx2 * 1.0 + vy2 * 1.0) / (math.hypot(vx2, vy2) * math.sqrt(2.0)))
    assert math.degrees(math.acos(min(1.0, dot))) < 3.0

    # 4. 远端前倾放置长杆时应计算出正的杆端倾斜下垂量 shaft_tip_drop_mm
    _, _, _, tip_drop_far = kinematics.solve_aligned_place_roll_deg(
        365.0,
        0.0,
        30.0,
        160.0,
        0.0,
        held_axis_skew_deg=0.0,
        held_length_mm=160.0,
        pitch_deg=90.0,
        current_roll_deg=-90.0,
    )
    assert tip_drop_far > 5.0


def test_dispatch_place_axis_active_for_pen_and_skipped_for_round_object() -> None:
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.agent.sim import DryRunArm
    from so101.domain.agent import AgentRunSpec

    calib = _make_synthetic_handeye_calib()

    def _new_ctx() -> SessionContext:
        arm = DryRunArm(dict(kinematics.SAFE_HOME_TICKS))
        return SessionContext(
            spec=AgentRunSpec(instruction="把物体放到长盒子里", dry_run=True),
            bus=None,
            dry_arm=arm,
            init_ticks=dict(kinematics.SAFE_HOME_TICKS),
            handeye_calib=calib,
            surface_z_mm=0.0,
            table_plane=None,
            scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
            cruise_z=120.0,
            grasp_z=15.0,
            at_scan_pose=True,
            has_initial_empty_scan=True,
        )

    # Case A: 细长笔（有 axis_u1..v2）放入与之垂直的长笔盒（有 place_axis_u1..v2）
    ctx_pen = _new_ctx()
    out_h, _, _, _, _ = dispatch_tool_call(
        ctx_pen,
        "hover_pixel",
        {
            "u": 350,
            "v": 500,
            "object_width_mm": 10,
            "object_height_mm": 10,
            "axis_u1": 350,
            "axis_v1": 300,
            "axis_u2": 350,
            "axis_v2": 700,
            "place_u": 700,
            "place_v": 500,
            "place_target_height_mm": 35,
            "place_axis_u1": 560,
            "place_axis_v1": 500,
            "place_axis_u2": 840,
            "place_axis_v2": 500,
            "why": "笔放笔盒",
        },
        ctx_pen.read_ticks_now(),
    )
    assert out_h["ok"] is True
    assert ctx_pen.saved_place_axis_uv == (560.0, 500.0, 840.0, 500.0)
    out_dp, _, _, _, holding = dispatch_tool_call(
        ctx_pen,
        "descend_and_pick",
        {"object_height_mm": 10, "place_height_mm": 50, "why": "下抓并接力对齐放进笔盒"},
        ctx_pen.read_ticks_now(),
    )
    assert out_dp["ok"] is True and out_dp["placed"] is True and holding is False
    assert "place_align" in out_dp and out_dp["place_align"]["rotated"] is True
    assert ctx_pen.held_axis_known is False and ctx_pen.saved_place_axis_uv is None

    # Case B: 圆球（无 axis_u1..v2）放入长盒子（即使误传 place_axis_u1..v2 也应静默忽略不瞎转腕）
    ctx_ball = _new_ctx()
    out_hb, _, _, _, _ = dispatch_tool_call(
        ctx_ball,
        "hover_pixel",
        {
            "u": 350,
            "v": 500,
            "object_width_mm": 32,
            "object_height_mm": 32,
            "place_u": 700,
            "place_v": 500,
            "place_target_height_mm": 35,
            "place_axis_u1": 560,
            "place_axis_v1": 500,
            "place_axis_u2": 840,
            "place_axis_v2": 500,
            "why": "圆球放盒子",
        },
        ctx_ball.read_ticks_now(),
    )
    assert out_hb["ok"] is True
    out_dpb, _, _, _, _ = dispatch_tool_call(
        ctx_ball,
        "descend_and_pick",
        {"object_height_mm": 32, "place_height_mm": 60, "why": "下抓圆球放盒子"},
        ctx_ball.read_ticks_now(),
    )
    assert out_dpb["ok"] is True and out_dpb["placed"] is True
    assert "place_align" not in out_dpb


def test_off_center_grasp_preserves_local_width_and_detects_handle_offset() -> None:
    from so101.agent.dispatch import _fuse_homography_object_size, _is_off_center_grasp

    calib = _make_synthetic_handeye_calib()
    # 斜放 45° 的螺丝刀：轴对齐外接框 span_u=200, span_v=200（约 83x62mm），但手柄处局部宽度仅 18mm
    args_diag = {"span_u": 200.0, "span_v": 200.0, "off_center_grasp": True}
    w_local, _, fp = _fuse_homography_object_size(
        calib, 500.0, 500.0, args_diag, 18.0, 20.0, preserve_local_width=True
    )
    assert fp is not None and fp["short_mm"] > 50.0
    assert w_local == 18.0

    # 即使 preserve_local_width=True，估大（如小物体实测 20mm 却估 75mm）仍必须防压顶截断
    args_small = {"span_u": 50.0, "span_v": 50.0, "off_center_grasp": True}
    w_capped, _, _ = _fuse_homography_object_size(
        calib, 500.0, 500.0, args_small, 75.0, 22.0, preserve_local_width=True
    )
    assert w_capped < 30.0

    # 即使未显式传 off_center_grasp，抓点偏向长轴一端 >=12mm 时也应自动判定为偏心抓点
    axis_args = {"axis_u1": 500.0, "axis_v1": 300.0, "axis_u2": 500.0, "axis_v2": 700.0}
    assert _is_off_center_grasp(axis_args, calib, 220.0, 0.0, 10.0) is False
    assert _is_off_center_grasp(axis_args, calib, 260.0, 0.0, 10.0) is True


def test_hover_3d_off_center_grasp_measures_local_handle_section() -> None:
    from so101.domain.rgbd_perception import DepthFrame, analyze_hover_target_3d, camera_pose_at_ticks

    fx = fy = 400.0
    cx, cy = 320.0, 240.0
    h, w = 480, 640
    # 构造悬停直下相机（无 scan_ticks 走纯单应几何）
    h_w2p = np.array(
        [
            [0.0, -fx / 215.0, cx],
            [-fy / 215.0, 0.0, cy + fy * 220.0 / 215.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    calib = {
        "calibrated": True,
        "homography": np.linalg.inv(h_w2p).tolist(),
        "image_width": w,
        "image_height": h,
        "surface_z_mm": 0.0,
    }
    geom = camera_pose_at_ticks(calib, dict(kinematics.SAFE_HOME_TICKS), require_wrist=False)
    assert geom is not None
    cam_z = float(geom.c_base[2])
    depth_mm = np.full((h, w), cam_z, dtype=np.float64)
    yy, xx = np.mgrid[0:h, 0:w]
    wx = float(geom.c_base[0]) + (geom.cy - yy) * (cam_z / geom.fy)
    wy = float(geom.c_base[1]) + (geom.cx - xx) * (cam_z / geom.fx)
    # 头重脚轻工具：厚手柄在 X in [195, 225], Y in [-13, 13], 高度 30mm；细杆在 X in [225, 295], Y in [-4, 4], 高度 8mm
    handle = (wx >= 195.0) & (wx <= 225.0) & (np.abs(wy) <= 13.0)
    shaft = (wx > 225.0) & (wx <= 295.0) & (np.abs(wy) <= 4.0)
    depth_mm[shaft] = cam_z - 8.0
    depth_mm[handle] = cam_z - 30.0
    frame = DepthFrame(
        depth_u16=np.round(depth_mm * 10.0).astype(np.uint16),
        depth_scale_mm=0.1,
        width=w,
        height=h,
        timestamp=0.0,
        seq=1,
        device="/dev/video0",
        rotate=0,
        usb_speed_mbps=5000,
    )

    res = analyze_hover_target_3d(
        frame,
        dict(kinematics.SAFE_HOME_TICKS),
        calib,
        (210.0, 0.0),
        expected_obj_height_mm=30.0,
        off_center_grasp=True,
    )
    assert res["reliable"] is True
    assert res["off_center_grasp"] is True
    assert 26.0 <= res["height_mm"] <= 34.0
    assert 20.0 <= res["width_mm"] <= 34.0
    assert abs(res["center_xy_mm"][0] - 210.0) <= 6.0


def test_execute_place_xy_keeps_current_roll_during_low_vertical_lift(monkeypatch) -> None:
    from so101.motion import calibrated_pick as cp

    # 起点在低空 (200, 80, 35)，当前 roll=-90°，目标放置到 (200, -80, 45) 并旋转到 roll=0°
    start_sol, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 80.0, 35.0, preferred_pitch_deg=90.0, roll_deg=-90.0)
    assert start_sol is not None
    start_ticks = {**start_sol, 6: kinematics.gripper_close_tick() + 260}
    recorded_linear_rolls: list[float] = []
    recorded_path_wp_rolls: list[list[float]] = []
    recorded_path_blends: list[Any] = []

    def fake_linear(bus, cur_t, *, tx, ty, tz, pitch_deg, roll_deg, keep_grip, abort, **kwargs):
        recorded_linear_rolls.append(float(roll_deg))
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_t)
        assert sol is not None
        nxt = {**cur_t, **sol}
        return nxt, 0.2, False, False, 0.0

    def fake_cart_path(bus, cur_t, wps, **kwargs):
        recorded_path_wp_rolls.append([float(fk.fk_ticks(w)["roll_deg"]) for w in wps])
        recorded_path_blends.append(kwargs.get("waypoint_blends"))
        final_t = dict(wps[-1])
        return kinematics.MotionResult(
            aborted=False, blocked=False, elapsed_s=0.3, achieved_ticks=final_t, achieved_pose=fk.fk_ticks(final_t)
        )

    def fake_gripper(bus, *, open_gripper=True, **kwargs):
        return {"ok": True, "elapsed_s": 0.1, "holding": False, "gripper_tick": kinematics.gripper_open_tick()}

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "execute_cartesian_path", fake_cart_path)
    monkeypatch.setattr(cp.motion, "execute_gripper", fake_gripper)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))

    res = cp.execute_place_xy(
        object(),  # type: ignore[arg-type]
        start_ticks,
        place_x_mm=200.0,
        place_y_mm=-80.0,
        surface_z_mm=0.0,
        place_height_mm=45.0,
        held_width_mm=12.0,
        held_height_mm=12.0,
        shaft_tip_drop_mm=10.0,
        target_height_mm=30.0,
        roll_deg=0.0,
    )
    assert res["ok"] is True and res["placed"] is True
    # 低空垂直爬升已融合进主轨迹首路点：首路点保持起始 roll=-90° 且紧融合 25 ticks 防低空旋腕刮碰，高空转至目标 roll=0°
    assert len(recorded_path_wp_rolls) >= 1 and len(recorded_path_wp_rolls[0]) == 3
    assert abs(recorded_path_wp_rolls[0][0] - (-90.0)) < 2.0
    assert abs(recorded_path_wp_rolls[0][1] - 0.0) < 2.0
    assert abs(recorded_path_wp_rolls[0][2] - 0.0) < 2.0
    assert recorded_path_blends[0][0] == 25
    assert recorded_path_blends[0][1] == 30
    assert len(recorded_linear_rolls) >= 1 and abs(recorded_linear_rolls[0] - 0.0) < 2.0
    # 确认 shaft_tip_drop_mm 已抬高最小口沿释放高度：target_h(30) + max(8, 12*0.45)=8 + tip_drop(10) + 8 = 56mm
    assert res["drop_z_mm"] >= 55.5


def test_verifier_does_not_misclassify_container_nouns_as_place_tasks() -> None:
    from so101.agent.verifier import is_place_instruction, verify_done

    # 纯抓取指令即使物体名称包含“盖/盒/碗/盘”，也绝不可误判为放置任务
    for pick_only in ("把瓶盖拿起来", "把铅笔盒抓起来", "拿起桌上的碗", "抓起小盘子", "pick up the bottle cap"):
        assert is_place_instruction(pick_only) is False, f"误判为放置任务: {pick_only}"
        chk = verify_done(
            success=True,
            instruction=pick_only,
            blocked=False,
            aborted=False,
            close_commanded=True,
            last_holding=True,
            ever_held=True,
            z_mm=120.0,
            grasp_z=15.0,
            placed_ok=False,
        )
        assert chk.ok is True, f"纯抓取被误拦截: {pick_only} -> {chk.reason}"

    # 真正的放置/装入/分类/罩盖指令仍须准确识别
    for place_cmd in (
        "把笔装入铅笔盒",
        "把番茄分类放到左右木框",
        "把纸杯盖到小球上",
        "把螺丝刀塞进工具盒",
        "把红球分拣归类",
        "insert the pen into the case",
    ):
        assert is_place_instruction(place_cmd) is True, f"漏判放置任务: {place_cmd}"


def test_prompt_uses_dynamic_spherical_reach_instead_of_stale_325() -> None:
    from so101.agent.prompts import build_system_prompt

    prompt = build_system_prompt(
        "抓起远端物体",
        handeye_calibrated=True,
        surface_z_mm=0.0,
    )
    expected_reach = f"{kinematics.max_horizontal_reach_mm(0.0):.0f}"
    assert "[90, 325]" not in prompt
    assert expected_reach in prompt


def test_gripper_light_contact_holding_and_post_lift_dual_frame_check(monkeypatch) -> None:
    from types import SimpleNamespace
    from so101.motion import calibrated_pick as cp

    monkeypatch.setattr(kinematics.gripper, "gripper_close_tick", lambda: 1568)
    monkeypatch.setattr(kinematics.gripper, "gripper_open_tick", lambda: 2850)
    monkeypatch.setattr(kinematics.gripper, "gripper_hold_range", lambda: (1670, 2760))

    # 1. 贴近空闭（gap=16）仍要求 >=140，防止空闭漂移误报
    assert kinematics.gripper_contact_load_threshold(1568 + 16, effective_close_tick=1568) == 140
    assert kinematics.is_gripper_holding(1568 + 16, load=128, effective_close_tick=1568) is False
    assert kinematics.is_gripper_holding(1568 + 16, load=145, effective_close_tick=1568) is True

    # 2. 远离空闭（gap=29，如实测细笔）允许轻接触负载 >=120
    assert kinematics.gripper_contact_load_threshold(1568 + 29, effective_close_tick=1568) == 120
    assert kinematics.is_gripper_holding(1568 + 29, load=128, effective_close_tick=1568) is True
    assert kinematics.is_gripper_holding(1568 + 29, load=110, effective_close_tick=1568) is False

    # 3. 抬升后双帧复核：滑落到无负载预紧位（位置仍在标定持物区但负载已归零）必须判为滑落
    start_sol, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 0.0, 95.0, preferred_pitch_deg=90.0, roll_deg=-90.0)
    assert start_sol is not None
    start_ticks = {**start_sol, 6: 2850}

    def fake_linear(bus, cur_t, *, tx, ty, tz, pitch_deg, roll_deg, keep_grip, abort, **kwargs):
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_t)
        assert sol is not None
        return {**cur_t, **sol}, 0.1, False, False, 0.0

    class _FakeBusSlip:
        def __init__(self, responses):
            self._responses = list(responses)
        def read_status(self, sid):
            item = self._responses.pop(0) if len(self._responses) > 1 else self._responses[0]
            if isinstance(item, Exception):
                raise item
            return item

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))
    monkeypatch.setattr(cp.time, "sleep", lambda _: None)

    # Case A: 单帧总线抖动后连读 2 帧有效持物 -> 通过复核
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda bus, open_gripper=False, **kw: {
            "ok": True,
            "elapsed_s": 0.1,
            "holding": not open_gripper,
            "gripper_tick": 1760,
            "contact_tick": 1760,
            "gripper_goal_tick": 1740,
            "load": 180,
        },
    )
    bus_glitch = _FakeBusSlip(
        [
            RuntimeError("transient"),
            SimpleNamespace(position=1758, load=175, error=None),
            SimpleNamespace(position=1757, load=172, error=None),
        ]
    )
    res_ok = cp.execute_descend_and_pick(
        bus_glitch, start_ticks, surface_z_mm=0.0, object_height_mm=20.0, object_width_mm=18.0
    )
    assert res_ok["holding"] is True and res_ok["slipped_after_lift"] is False

    # Case B: 闭爪接触位 1760、预紧目标 1735（preload=25），抬升后 J6 走到了 1735 且无负载（load=35）-> 拦截假持物
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda bus, open_gripper=False, **kw: {
            "ok": True,
            "elapsed_s": 0.1,
            "holding": not open_gripper,
            "gripper_tick": 1756,
            "contact_tick": 1760,
            "gripper_goal_tick": 1735,
            "load": 180,
        },
    )
    bus_slip = _FakeBusSlip(
        [
            SimpleNamespace(position=1736, load=35, error=None),
            SimpleNamespace(position=1735, load=30, error=None),
        ]
    )
    res_slip = cp.execute_descend_and_pick(
        bus_slip, start_ticks, surface_z_mm=0.0, object_height_mm=20.0, object_width_mm=18.0
    )
    assert res_slip["holding"] is False and res_slip["slipped_after_lift"] is True


def test_planner_inventory_sort_expands_unplaced_and_handles_already_complete() -> None:
    from so101.agent.planning.decomposer import plan_complex_task
    from so101.agent.planning.runner import SubtaskRunner

    # 1. 分类清点：3 件中 1 件已在目标盒内，展开为 2 条精确子任务并跳过已归位实物
    def fake_caller_partial(cfg, messages, tools, **kw):
        return {
            "latency_ms": 120,
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "红番茄放左盒",
                        "instruction": "把红番茄放到左侧木盒里",
                        "goal_type": "pick_place",
                        "source_instances": [
                            {"source": "左下红番茄", "at_destination": False},
                            {"source": "左盒内红番茄", "at_destination": True},
                        ],
                    },
                    {
                        "title": "青番茄放右盒",
                        "instruction": "把青番茄放到右侧木盒里",
                        "goal_type": "pick_place",
                        "source_instances": [
                            {"source": "中下青番茄", "at_destination": False},
                        ],
                    },
                ],
            },
        }

    plan = plan_complex_task(
        instruction="把桌上的番茄按颜色分类放到左右盒子里",
        scan_image_b64="AA==",
        cfg={},
        llm_caller=fake_caller_partial,
    )
    assert plan.used_planner is True and plan.feasible is True and plan.already_complete is False
    assert len(plan.subtasks) == 2
    assert "左下红番茄" in plan.subtasks[0].instruction
    assert "中下青番茄" in plan.subtasks[1].instruction

    # 2. 仅剩 1 件未归位时，SubtaskRunner 仍能正常激活并聚焦该单件
    def fake_caller_one_left(cfg, messages, tools, **kw):
        return {
            "latency_ms": 90,
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "红番茄放左盒",
                        "instruction": "把红番茄放到左侧木盒里",
                        "goal_type": "pick_place",
                        "source_instances": [
                            {"source": "左盒内红番茄", "at_destination": True},
                            {"source": "右下红番茄", "at_destination": False},
                        ],
                    }
                ],
            },
        }

    plan_one = plan_complex_task(
        instruction="把桌上的红番茄分类放进左盒",
        scan_image_b64="AA==",
        cfg={},
        llm_caller=fake_caller_one_left,
    )
    assert plan_one.used_planner is True and len(plan_one.subtasks) == 1 and plan_one.already_complete is False
    runner = SubtaskRunner("把桌上的红番茄分类放进左盒")
    assert runner.activate(plan_one) is True
    assert "右下红番茄" in runner.current_instruction()

    # 3. 所有实物均已在目标容器内 -> already_complete=True，直接完结无需搬运
    def fake_caller_done(cfg, messages, tools, **kw):
        return {
            "latency_ms": 80,
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "红番茄放左盒",
                        "instruction": "把红番茄放到左侧木盒里",
                        "goal_type": "pick_place",
                        "source_instances": [
                            {"source": "左盒内红番茄", "at_destination": True},
                        ],
                    }
                ],
            },
        }

    plan_done = plan_complex_task(
        instruction="把桌上的红番茄分类放进左盒",
        scan_image_b64="AA==",
        cfg={},
        llm_caller=fake_caller_done,
    )
    assert plan_done.used_planner is True and plan_done.already_complete is True and plan_done.subtasks == []


def test_hover_3d_crescent_occlusion_guards_width_height_and_roll() -> None:
    import numpy as np
    from unittest.mock import patch
    from so101.agent import dispatch as dp
    from so101.agent.context import SessionContext
    from so101.domain.agent import AgentRunSpec
    from so101.hardware.depth_cam import DepthFrame

    calib = _make_synthetic_handeye_calib()
    scan_ticks = dict(kinematics.SAFE_HOME_TICKS)
    dummy_df = DepthFrame(
        depth_u16=np.full((60, 80), 2000, dtype=np.uint16),
        width=80,
        height=60,
        timestamp=1.0,
        seq=1,
        depth_scale_mm=0.1,
        device="/dev/video0",
        rotate=0,
        usb_speed_mbps=5000,
    )
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把桌上的小球放到盘子里", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(scan_ticks),
        handeye_calib=calib,
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(scan_ticks),
        cruise_z=120.0,
        grasp_z=15.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=dummy_df,
        primary_camera="/dev/video2",
    )

    fake_scan_3d = {
        "reliable": True,
        "height_mm": 44.9,
        "width_mm": 54.6,
        "length_mm": 60.9,
        "fg_points": 4700,
        "valid_ratio": 0.98,
    }
    fake_hover_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 88.0,
        "width_mm": 35.1,
        "length_mm": 54.8,
        "elongation": 1.56,
        "delta_xy_mm": [-8.0, -4.0],
        "delta_norm_mm": 8.9,
        "recommended_roll_deg": 69.7,
        "valid_ratio": 0.92,
        "fg_points": 5400,
        "is_hollow_container": False,
        "table_bias_mm": -10.0,
    }
    fake_hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [260.0, 0.0],
        "target_xy_mm": [260.0, 42.0],
        "hover_z_mm": 110.0,
        "gravity_trim": {2: -55, 4: -25},
        "achieved": kinematics.fk_ticks(scan_ticks),
        "elapsed_s": 1.2,
    }

    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(fake_scan_3d)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_3d)),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df),
        patch.object(ctx, "read_ticks_now", return_value=dict(scan_ticks)),
    ):
        out, _, _, _, _ = dp.dispatch_tool_call(
            ctx,
            "hover_pixel",
            {
                "u": 500,
                "v": 500,
                "span_u": 160,
                "span_v": 160,
                "object_width_mm": 68,
                "object_height_mm": 68,
                "auto_descend": False,
            },
            scan_ticks,
        )

    assert out["ok"] is True
    h3 = out["hover_3d_servo"]
    assert h3["recommended_roll_deg"] is None
    assert h3.get("roll_suppressed_reason") == "isotropic_or_clipped_hover"
    assert float(h3["width_mm"]) >= 54.0
    assert float(h3["height_mm"]) == 44.9


def test_sse_chat_stream_reassembles_fragmented_tool_calls_and_usage() -> None:
    import io
    import time
    from so101.integrations.llm import _read_sse_chat_response

    sse_payload = (
        b'data: {"choices":[{"index":0,"delta":{"reasoning_content":"step1 "}}]}\n\n'
        b'data: {"choices":[{"index":0,"delta":{"tool_calls":[{"index":0,"id":"call_abc","type":"function","function":{"name":"hover_","arguments":"{\\"u\\": 290"}}]}}]}\n\n'
        b'data: {"choices":[{"index":0,"delta":{"tool_calls":[{"index":0,"function":{"name":"pixel","arguments":", \\"v\\": 320}"}}]}}]}\n\n'
        b'data: {"choices":[{"index":0,"delta":{},"finish_reason":"tool_calls"}],"usage":{"prompt_tokens":120,"completion_tokens":35,"total_tokens":155}}\n\n'
        b'data: [DONE]\n\n'
    )

    class _FakeResp(io.BytesIO):
        headers = {"Content-Type": "text/event-stream; charset=utf-8"}

    data = _read_sse_chat_response(_FakeResp(sse_payload), total_deadline=time.monotonic() + 5.0)
    msg = data["choices"][0]["message"]
    assert msg["reasoning_content"] == "step1 "
    assert len(msg["tool_calls"]) == 1
    assert msg["tool_calls"][0]["id"] == "call_abc"
    assert msg["tool_calls"][0]["function"]["name"] == "hover_pixel"
    assert msg["tool_calls"][0]["function"]["arguments"] == '{"u": 290, "v": 320}'
    assert data["usage"]["total_tokens"] == 155


def test_low_object_grasp_z_balanced_jaw_margin_and_hover_rgb_edge() -> None:
    import io
    import numpy as np
    from PIL import Image
    from so101.domain.rgbd_perception import (
        ScanDepthGeometry,
        compute_graze_margin_mm,
        measure_hover_rgb_jaw_edges_mm,
    )
    from so101.motion.cartesian_primitives import _compute_grasp_z, compute_fixed_jaw_clearance_mm
    from unittest.mock import patch

    # 1. 全物体安稳停在桌面 >=+1.5mm 防砸桌偏移：<=15mm 留 +1.5mm，30mm 留 +2.2mm，67mm 留 ~5.2mm
    assert abs((_compute_grasp_z(-80.0, 8.0) - (-80.0)) - 1.5) <= 0.05
    assert abs((_compute_grasp_z(-80.0, 12.0) - (-80.0)) - 1.5) <= 0.05
    assert abs((_compute_grasp_z(-80.0, 15.0) - (-80.0)) - 1.5) <= 0.05
    assert abs((_compute_grasp_z(-80.0, 20.0) - (-80.0)) - 1.8) <= 0.1
    assert abs((_compute_grasp_z(-80.0, 30.0) - (-80.0)) - 2.2) <= 0.2
    assert 4.5 <= (_compute_grasp_z(-80.0, 67.0) - (-80.0)) <= 6.0

    # 2. 紧凑固定爪退让（67mm 球 ~6.0mm、细物 ~9.5mm），贴近外缘不顶边不偏远
    assert 5.5 <= compute_fixed_jaw_clearance_mm(67.0, 105.0) <= 7.5
    assert 5.5 <= compute_graze_margin_mm(67.0, 105.0) <= 7.5
    assert 8.5 <= compute_fixed_jaw_clearance_mm(10.0, 105.0) <= 10.0

    # 3. 悬停 RGB 自适应色差边缘实测（零深度依赖检测 12mm 细笔外缘）
    # 构造垂直向下俯拍的合成木色桌面 + 一根位于 x∈[274, 286]mm、y∈[-30, 30]mm 的深色笔杆
    img_w, img_h = 320, 240
    fx = fy = 300.0
    cx, cy = 160.0, 120.0
    c_base = np.array([275.0, 0.0, 100.0], dtype=np.float64)
    # 相机光轴竖直向下 (-Z_base)，相机 X 轴 = +X_base，相机 Y 轴 = -Y_base
    r_c2b = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    geom = ScanDepthGeometry(
        fx=fx, fy=fy, cx=cx, cy=cy, img_w=float(img_w), img_h=float(img_h),
        r_c2b=r_c2b, c_base=c_base, z_table=0.0, table_plane=None,
    )
    arr = np.full((img_h, img_w, 3), [196, 168, 136], dtype=np.uint8)
    # 在 z_plane=5mm (cam_dist=95mm) 上，dx = (u-160)*95/300 -> x = 275 + dx
    # 笔宽 12mm: x ∈ [274, 286] -> u ∈ [157, 195]；y ∈ [-25, 25] -> v ∈ [41, 199]
    arr[45:165, 157:195] = [35, 38, 42]
    buf = io.BytesIO()
    Image.fromarray(arr).save(buf, format="JPEG", quality=92)
    rgb_jpg = buf.getvalue()

    fake_tip = {"x_mm": 265.0, "y_mm": 0.0, "z_mm": 55.0}
    with (
        patch("so101.domain.rgbd_perception.camera_pose_at_ticks", return_value=geom),
        patch("so101.kinematics.fk.fk_ticks", return_value=fake_tip),
        patch("so101.kinematics.fk.jaw_opening_dir_world", return_value=(1.0, 0.0, 0.0)),
    ):
        edge = measure_hover_rgb_jaw_edges_mm(
            rgb_jpg,
            {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2200},
            {"homography": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]},
            (280.0, 0.0),
            expected_width_mm=12.0,
            object_height_mm=10.0,
        )
    assert isinstance(edge, dict) and edge["reliable"] is True
    assert 9.5 <= edge["span_mm"] <= 14.5
    assert 7.0 <= edge["s_fixed_mm"] <= 11.0


def test_llm_post_retry_escalates_stream_socket_timeout_and_recovers(monkeypatch):
    """流式多模态首包慢时，_post_json_with_retry 必须给足首包窗口并逐次放宽 socket timeout，不再 15s 连续掐死。"""
    import io
    from so101.integrations import llm as llm_mod

    seen_timeouts: list[float] = []
    seen_streams: list[bool] = []

    class _FakeResp:
        headers = {"Content-Type": "application/json"}
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False
        def read(self):
            return b'{"choices":[{"message":{"role":"assistant","content":"ok"}}]}'

    def fake_urlopen(req, timeout=None):
        seen_timeouts.append(float(timeout))
        body = __import__("json").loads(req.data.decode("utf-8"))
        seen_streams.append(bool(body.get("stream")))
        if len(seen_timeouts) < 3:
            raise TimeoutError("The read operation timed out")
        return _FakeResp()

    monkeypatch.setattr(llm_mod.urllib.request, "urlopen", fake_urlopen)
    monkeypatch.setattr(llm_mod.time, "sleep", lambda _s: None)

    data, _ = llm_mod._post_json_with_retry(
        "https://example.com/v1/chat/completions",
        "sk-test",
        {"model": "qwen3.8-flash", "messages": [{"role": "user", "content": "hi"}], "stream": True},
        timeout_s=75.0,
        max_retries=3,
    )
    assert data["choices"][0]["message"]["content"] == "ok"
    assert len(seen_timeouts) == 3
    assert seen_timeouts[0] >= 25.0
    assert seen_timeouts[1] > seen_timeouts[0]
    assert seen_timeouts[2] >= seen_timeouts[1]


def test_projected_grasp_gaps_accounts_for_measured_edge_and_tcp_taper() -> None:
    """实测外缘比对称模型更偏定爪侧、或高肩部受 TCP 斜度影响时，净隙应按保守下界并驱动下探避让。"""
    sol, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 20.0, -75.0, preferred_pitch_deg=82.0, roll_deg=-90.0)
    assert sol is not None
    ticks = {**sol, 6: kinematics.gripper_open_tick()}
    tip = fk.fk_ticks(ticks)
    ex, ey, _ = fk.jaw_opening_dir_world(ticks)
    h_exy = math.hypot(ex, ey)
    ux, uy = ex / h_exy, ey / h_exy

    # 物体标称中心在 +30mm、宽 30mm（对称左缘在 +15mm，定爪指尖本有 15mm），但实测固定爪侧外缘突出到 +9mm（且肩部高 45mm）
    obj_xy = (tip["x_mm"] + ux * 30.0, tip["y_mm"] + uy * 30.0)
    fe_xy = (tip["x_mm"] + ux * 9.0, tip["y_mm"] + uy * 9.0)
    me_xy = (tip["x_mm"] + ux * 58.0, tip["y_mm"] + uy * 58.0)
    gaps_sym = _projected_grasp_gaps(ticks, obj_xy, 30.0, tip["z_mm"] + 45.0)
    gaps_edge = _projected_grasp_gaps(ticks, obj_xy, 30.0, tip["z_mm"] + 45.0, jaw_edges_xy=(fe_xy, me_xy))
    assert gaps_sym is not None and gaps_edge is not None
    assert gaps_sym[0] < 15.0  # TCP 斜度 + 腕俯仰侵占应压低纯指尖净隙
    assert gaps_edge[0] < gaps_sym[0] - 4.0  # 实测突出外缘进一步拉近定爪


def test_descend_and_pick_retreats_using_measured_jaw_edges_and_keeps_widened_tick(monkeypatch) -> None:
    """当悬停透传的实测外缘距定爪过近时，execute_descend_and_pick 必须沿 -e_x 外退且保留加宽后的张口刻度。"""
    from so101.motion import calibrated_pick as cp

    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(258.0, 168.0, 25.0, preferred_pitch_deg=90.0, roll_deg=15.0)
    assert sol_h is not None
    init_ticks = {**sol_h, 6: kinematics.gripper_tick_for_opening_mm(80.0)}
    pose_h = fk.fk_ticks(init_ticks)
    ex, ey, _ = fk.jaw_opening_dir_world(init_ticks)
    h_exy = math.hypot(ex, ey)
    ux, uy = ex / h_exy, ey / h_exy

    # 复现梨偏心抓取场景：对称中心看似有偏置，但真实定爪侧外缘距悬停点仅 -1.5mm（定爪已贴入物体边缘内）
    obj_xy = (pose_h["x_mm"] + ux * 26.0, pose_h["y_mm"] + uy * 26.0)
    fe_xy = (pose_h["x_mm"] - ux * 1.5, pose_h["y_mm"] - uy * 1.5)
    me_xy = (pose_h["x_mm"] + ux * 52.0, pose_h["y_mm"] + uy * 52.0)

    seen_pre_ticks: list[int] = []

    class _DummyBus:
        def sync_set_goal_speeds(self, _sp):
            pass

        def set_goal(self, sid, val, ignore_status=True):
            if sid == 6:
                seen_pre_ticks.append(int(val))

    def fake_linear(_bus, ticks, **kw):
        sol_d, _, _ = kinematics.solve_ik_flexible_pitch(
            kw["tx"], kw["ty"], kw["tz"], preferred_pitch_deg=kw["pitch_deg"], roll_deg=kw["roll_deg"], seed_ticks=ticks
        )
        out = dict(ticks)
        if sol_d is not None:
            out.update(sol_d)
        return out, 0.2, False, False, 0.1

    monkeypatch.setattr(cp, "preflight_cartesian_waypoints", lambda wps, seed_ticks=None: (True, "ok", seed_ticks or {}))
    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda _bus, fb=None: dict(fb or {}))
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda _bus, open_gripper=False, abort_fn=None: (
            seen_pre_ticks.append(kinematics.gripper_open_tick())
            if open_gripper
            else None
        ) or {"holding": not open_gripper, "position_tick": 2100, "load": 180, "elapsed_s": 0.2, "aborted": False},
    )
    monkeypatch.setattr(
        cp.motion,
        "verify_holding_after_lift",
        lambda _bus, abort_fn=None: {"holding": True, "samples": [(2100, 180)], "elapsed_s": 0.1, "aborted": False},
        raising=False,
    )

    res = cp.execute_descend_and_pick(
        _DummyBus(),
        init_ticks,
        surface_z_mm=-84.0,
        object_height_mm=40.0,
        object_width_mm=50.0,
        roll_deg=15.0,
        target_xy_mm=(pose_h["x_mm"], pose_h["y_mm"]),
        object_center_xy_mm=obj_xy,
        object_jaw_edges_xy_mm=(fe_xy, me_xy),
    )
    assert res["ok"] is True
    assert float(res.get("fixed_gap_shift_mm", 0.0)) >= 8.0
    assert float(res.get("fixed_gap_mm", 0.0)) >= 6.5


def test_hover_off_center_grasp_keeps_measured_jaw_span_and_never_pulls_fixed_jaw_into_edge() -> None:
    """off_center_grasp 局部 PCA 偏窄时，hover_pixel 不得拉窄宽度，且必须凭 jaw_edge_3d 保底定爪安全外退。"""
    import time
    from unittest.mock import patch
    from so101.agent.context import SessionContext
    from so101.agent.handlers.hover import handle_hover_pixel
    from so101.domain.agent import AgentRunSpec

    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.35, 390.0], [-0.35, 0.0, 175.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -84.0,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把梨放盘里", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-84.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-60.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        primary_camera="/dev/video4",
        scan_depth_frame=object(),
    )

    sol_hover, _, _ = kinematics.solve_ik_flexible_pitch(250.0, 165.0, 30.0, preferred_pitch_deg=90.0, roll_deg=15.0)
    assert sol_hover is not None
    hover_ticks = {**sol_hover, 6: kinematics.gripper_open_tick()}
    tip_hover = fk.fk_ticks(hover_ticks)
    ex, ey, _ = fk.jaw_opening_dir_world(hover_ticks)
    h_exy = math.hypot(ex, ey)
    ux, uy = ex / h_exy, ey / h_exy

    scan_meta = {
        "reliable": True,
        "height_mm": 40.0,
        "width_mm": 50.0,
        "length_mm": 60.0,
        "center_xy_mm": [275.0, 145.0],
        "valid_ratio": 0.99,
        "fg_points": 3000,
    }
    # 悬停 3D 局部切片 PCA 偏窄为 26.0，但同帧 jaw_edge_3d 沿张合轴实测跨度 44.0、定爪外缘距现仅 8.0mm
    fe_3d = [round(tip_hover["x_mm"] + ux * 8.0, 1), round(tip_hover["y_mm"] + uy * 8.0, 1)]
    me_3d = [round(tip_hover["x_mm"] + ux * 52.0, 1), round(tip_hover["y_mm"] + uy * 52.0, 1)]
    hover_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 40.0,
        "width_mm": 26.0,
        "length_mm": 51.0,
        "elongation": 1.96,
        "delta_xy_mm": [-4.0, -3.0],
        "delta_norm_mm": 5.0,
        "table_bias_mm": 0.0,
        "valid_ratio": 0.94,
        "fg_points": 3200,
        "off_center_grasp": True,
        "is_hollow_container": False,
        "recommended_roll_deg": None,
        "jaw_edge_3d": {
            "s_fixed_mm": 8.0,
            "s_moving_mm": 52.0,
            "span_mm": 44.0,
            "fixed_edge_xy_mm": fe_3d,
            "moving_edge_xy_mm": me_3d,
            "jaw_dir_xy": [round(ux, 4), round(uy, 4)],
            "band_points": 3000,
        },
    }

    with (
        patch("so101.agent.handlers.hover._dp") as dp_mock,
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=object()),
        patch.object(ctx, "read_ticks_now", return_value=hover_ticks),
    ):
        dp_inst = dp_mock.return_value
        dp_inst.measure_scan_target_3d.return_value = scan_meta
        dp_inst.measure_scan_jaw_edges_3d.return_value = None
        dp_inst.execute_hover_xy.return_value = {
            "ok": True,
            "aborted": False,
            "blocked": False,
            "target_xy_mm": [round(tip_hover["x_mm"], 1), round(tip_hover["y_mm"], 1)],
            "hover_z_mm": 30.0,
            "achieved": tip_hover,
            "elapsed_s": 0.5,
        }
        dp_inst.analyze_hover_target_3d.return_value = hover_3d
        out, _, _, _, _ = handle_hover_pixel(
            ctx,
            {
                "u": 500,
                "v": 400,
                "object_width_mm": 55,
                "object_height_mm": 45,
                "off_center_grasp": True,
                "auto_descend": False,
                "why": "偏心抓取防撞测试",
            },
            hover_ticks,
        )
    assert out["ok"] is True
    assert float(ctx.held_object_width_mm or 0.0) >= 44.0
    assert ctx.hover_jaw_edges_xy_mm == ((fe_3d[0], fe_3d[1]), (me_3d[0], me_3d[1]))
    assert ctx.last_hover_target_xy is not None
    # 验证最终目标 XY 相对实测固定爪外缘保持 >= 6.5mm 紧凑安全净隙，绝不被拉进物体内部
    final_gap = (fe_3d[0] - ctx.last_hover_target_xy[0]) * ux + (fe_3d[1] - ctx.last_hover_target_xy[1]) * uy
    assert final_gap >= 6.5


def test_llm_stream_remote_disconnect_falls_back_to_non_stream_on_second_attempt(monkeypatch) -> None:
    """流式遇到 Remote end closed 后，第 2 次尝试必须立刻降级非流式并关闭长连接复用，不再拖到第 4 次。"""
    import json as _json
    from so101.integrations import llm as llm_mod

    seen_streams: list[bool] = []
    seen_conn_headers: list[str | None] = []

    class _FakeResp:
        headers = {"Content-Type": "application/json"}

        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def read(self):
            return b'{"choices":[{"message":{"role":"assistant","content":"ok"}}]}'

    def fake_urlopen(req, timeout=None):
        body = _json.loads(req.data.decode("utf-8"))
        seen_streams.append(bool(body.get("stream")))
        seen_conn_headers.append(req.get_header("Connection"))
        if len(seen_streams) == 1:
            raise RuntimeError("Remote end closed connection without response")
        return _FakeResp()

    monkeypatch.setattr(llm_mod.urllib.request, "urlopen", fake_urlopen)
    monkeypatch.setattr(llm_mod.time, "sleep", lambda _s: None)

    data, _ = llm_mod._post_json_with_retry(
        "https://example.com/v1/chat/completions",
        "sk-test",
        {"model": "qwen3.8-flash", "messages": [{"role": "user", "content": "hi"}], "stream": True},
        timeout_s=75.0,
        max_retries=3,
    )
    assert data["choices"][0]["message"]["content"] == "ok"
    assert seen_streams == [True, False]
    assert seen_conn_headers[1] == "close"


def test_format_retry_inherits_enable_thinking_false(monkeypatch) -> None:
    """快速步（enable_thinking=False）触发格式重试时必须保持非思考模式，不得重新打开 1024 思考预算。"""
    from so101.agent.llm_caller import _call_llm_with_format_retry

    seen_calls: list[dict] = []

    def fake_abortable(_cfg, _msgs, _ev, **kw):
        seen_calls.append(kw)
        if len(seen_calls) == 1:
            return {"tool_name": "", "tool_args": {}, "thought": "no tool", "latency_ms": 100}
        return {"tool_name": "place_pixel", "tool_args": {"u": 500, "v": 500, "place_height_mm": 30, "why": "ok"}, "thought": "ok", "latency_ms": 90}

    monkeypatch.setattr("so101.agent.loop._call_llm_abortable", fake_abortable)
    res = _call_llm_with_format_retry(
        {"llm_model": "qwen3.8-flash"},
        [{"role": "system", "content": "s"}, {"role": "user", "content": "u"}],
        surface_z_mm=-80.0,
        thinking_budget=0,
        enable_thinking=False,
    )
    assert res["tool_name"] == "place_pixel"
    assert len(seen_calls) == 2
    assert seen_calls[1]["enable_thinking"] is False
    assert seen_calls[1]["thinking_budget"] is None


def test_translucent_thin_object_rgb_gradient_edge_and_hover_red_danger_line() -> None:
    """浅色/透明细物（本体接近桌面色、仅边缘有高光梯度）也能被悬停 RGB 梯度抠出，且悬停图包含 u=520 红虚线。"""
    import io
    from PIL import Image
    from unittest.mock import patch
    from so101.domain.rgbd_perception import ScanDepthGeometry, measure_hover_rgb_jaw_edges_mm
    from so101.domain.vision import draw_vlm_coordinate_grid

    img_w, img_h = 320, 240
    fx = fy = 300.0
    cx, cy = 160.0, 120.0
    geom = ScanDepthGeometry(
        fx=fx, fy=fy, cx=cx, cy=cy, img_w=float(img_w), img_h=float(img_h),
        r_c2b=np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64),
        c_base=np.array([275.0, 0.0, 100.0], dtype=np.float64),
        z_table=0.0, table_plane=None,
    )
    arr = np.full((img_h, img_w, 3), [194, 166, 134], dtype=np.uint8)
    # 透明笔本体几乎与木桌同色（色差 < 12），仅两侧壁有 2px 高光反光边（x∈[274,286] -> u∈[157,195]）
    arr[45:165, 157:195] = [198, 172, 142]
    arr[45:165, 157:160] = [235, 228, 218]
    arr[45:165, 192:195] = [235, 228, 218]
    buf = io.BytesIO()
    Image.fromarray(arr).save(buf, format="JPEG", quality=92)
    rgb_jpg = buf.getvalue()

    with (
        patch("so101.domain.rgbd_perception.camera_pose_at_ticks", return_value=geom),
        patch("so101.kinematics.fk.fk_ticks", return_value={"x_mm": 265.0, "y_mm": 0.0, "z_mm": 55.0}),
        patch("so101.kinematics.fk.jaw_opening_dir_world", return_value=(1.0, 0.0, 0.0)),
    ):
        edge = measure_hover_rgb_jaw_edges_mm(
            rgb_jpg,
            {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2200},
            {"homography": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]},
            (280.0, 0.0),
            expected_width_mm=10.0,
            object_height_mm=10.0,
        )
    assert isinstance(edge, dict) and edge["reliable"] is True
    assert 8.5 <= edge["span_mm"] <= 15.0

    # 验证悬停俯拍图在 u=520 处绘制了红色虚线警示边界
    overlaid = draw_vlm_coordinate_grid(rgb_jpg, show_horizontal_guide=True, max_short_side=240)
    ov_arr = np.asarray(Image.open(io.BytesIO(overlaid)).convert("RGB"))
    danger_col = ov_arr[int(ov_arr.shape[0] * 0.2):int(ov_arr.shape[0] * 0.8), int(round(ov_arr.shape[1] * 0.52)), :]
    red_pixels = (danger_col[:, 0] > 180) & (danger_col[:, 1] < 130) & (danger_col[:, 2] < 130)
    assert int(np.count_nonzero(red_pixels)) >= 20


def test_hover_pixel_triggers_first_pick_zoom_only_for_thin_no_depth_object() -> None:
    """扫描位无深度前景且目标较细（<=22mm）时首抓即触发 4x 局部精读；有 3D 前景的大物体跳过精读。"""
    from unittest.mock import patch
    from so101.agent.context import SessionContext
    from so101.agent.handlers.hover import handle_hover_pixel
    from so101.domain.agent import AgentRunSpec

    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.35, 390.0], [-0.35, 0.0, 175.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -84.0,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(250.0, 100.0, 30.0, preferred_pitch_deg=90.0, roll_deg=0.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    tip_h = fk.fk_ticks(hover_ticks)

    zoom_calls: list[tuple[float, float]] = []

    def fake_refine(_raw, u0, v0, _why, object_width_mm=25.0):
        zoom_calls.append((u0, v0))
        return {"ok": True, "status": "ok", "u": u0 - 20.0, "v": v0}

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把笔放到文具盒", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-84.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-60.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_raw_primary=b"fake_jpg",
        scan_depth_frame=object(),
        refine_pick_fn=fake_refine,
    )

    with patch("so101.agent.handlers.hover._dp") as dp_mock:
        dp_inst = dp_mock.return_value
        dp_inst.measure_scan_target_3d.return_value = {"reliable": False, "reason": "no_foreground_at_target"}
        dp_inst.execute_hover_xy.return_value = {
            "ok": True, "aborted": False, "blocked": False,
            "target_xy_mm": [250.0, 100.0], "hover_z_mm": 30.0, "achieved": tip_h, "elapsed_s": 0.4,
        }
        out, _, _, _, _ = handle_hover_pixel(
            ctx,
            {"u": 275, "v": 440, "object_width_mm": 10, "object_height_mm": 12, "why": "透明笔"},
            hover_ticks,
        )
    assert out["ok"] is True
    assert len(zoom_calls) == 1
    assert out["pixel_uv"] == [255.0, 440.0]

    # 对照：扫描位 3D 已可靠测出时（如网球），首抓不得多花一次精读
    zoom_calls.clear()
    ctx.at_scan_pose = True
    with patch("so101.agent.handlers.hover._dp") as dp_mock:
        dp_inst = dp_mock.return_value
        dp_inst.measure_scan_target_3d.return_value = {"reliable": True, "height_mm": 50.0, "width_mm": 62.0, "length_mm": 64.0}
        dp_inst.execute_hover_xy.return_value = {
            "ok": True, "aborted": False, "blocked": False,
            "target_xy_mm": [250.0, 100.0], "hover_z_mm": 30.0, "achieved": tip_h, "elapsed_s": 0.4,
        }
        out2, _, _, _, _ = handle_hover_pixel(
            ctx,
            {"u": 275, "v": 440, "object_width_mm": 65, "object_height_mm": 65, "why": "网球"},
            hover_ticks,
        )
    assert out2["ok"] is True
    assert len(zoom_calls) == 0


def test_hover_3d_recovers_real_object_beneath_top_depth_spike() -> None:
    """悬停深度图顶部混入 6x12mm 悬浮尖刺（h≈70mm）时，应裁除尖刺并成功恢复下方 28mm 高真实物体点云。"""
    from so101.domain.rgbd_perception import DepthFrame, analyze_hover_target_3d, camera_pose_at_ticks

    fx = fy = 400.0
    cx, cy = 320.0, 240.0
    h, w = 480, 640
    h_w2p = np.array(
        [
            [0.0, -fx / 215.0, cx],
            [-fy / 215.0, 0.0, cy + fy * 220.0 / 215.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    calib = {
        "calibrated": True,
        "homography": np.linalg.inv(h_w2p).tolist(),
        "image_width": w,
        "image_height": h,
        "surface_z_mm": 0.0,
    }
    geom = camera_pose_at_ticks(calib, dict(kinematics.SAFE_HOME_TICKS), require_wrist=False)
    assert geom is not None
    cam_z = float(geom.c_base[2])
    depth_mm = np.full((h, w), cam_z, dtype=np.float64)
    yy, xx = np.mgrid[0:h, 0:w]
    wx = float(geom.c_base[0]) + (geom.cy - yy) * (cam_z / geom.fy)
    wy = float(geom.c_base[1]) + (geom.cx - xx) * (cam_z / geom.fx)
    # 下方真实 28mm 高物体（约 36mm 宽 × 90mm 长）
    real_obj = (wx >= 180.0) & (wx <= 270.0) & (np.abs(wy) <= 18.0)
    depth_mm[real_obj] = cam_z - 28.0
    # 顶部混入一个 6x10mm、高 72mm 的孤立立体尖刺（贴近物体中心）
    spike = (wx >= 220.0) & (wx <= 230.0) & (np.abs(wy) <= 3.0)
    depth_mm[spike] = cam_z - 72.0
    frame = DepthFrame(
        depth_u16=np.round(depth_mm * 10.0).astype(np.uint16),
        depth_scale_mm=0.1,
        width=w,
        height=h,
        timestamp=0.0,
        seq=1,
        device="/dev/video0",
        rotate=0,
        usb_speed_mbps=5000,
    )
    res = analyze_hover_target_3d(
        frame,
        dict(kinematics.SAFE_HOME_TICKS),
        calib,
        (225.0, 0.0),
        expected_obj_height_mm=28.0,
    )
    assert res["reliable"] is True
    assert 22.0 <= res["height_mm"] <= 34.0
    assert res["width_mm"] >= 26.0
    assert isinstance(res.get("jaw_edge_3d"), dict)


def test_hover_observation_gates_red_line_and_clear_hover_state_clears_center() -> None:
    """3D 已锁定外缘时隐藏红线防大物体误微调；未锁定时明确指出防写反方向；clear_hover_state 清理悬停物体中心。"""
    import io
    from PIL import Image
    from so101.agent.context import SessionContext
    from so101.agent.observe import build_observation_text
    from so101.domain.agent import AgentRunSpec
    from so101.domain.vision import draw_vlm_coordinate_grid

    sol, _, _ = kinematics.solve_ik_flexible_pitch(250.0, 20.0, 20.0, preferred_pitch_deg=88.0, roll_deg=14.0)
    assert sol is not None
    ticks = {**sol, 6: kinematics.gripper_open_tick()}
    pose = fk.fk_ticks(ticks)

    txt_confirmed = build_observation_text(
        step_idx=2, instruction="抓苹果", curr_ticks=ticks, curr_pose=pose,
        holding_est=False, at_scan_pose=False, held_object_width_mm=80.0,
        surface_z_mm=-84.0, table_plane=None, is_place_task=False,
        placed_ok=False, ever_held=False, wants_home=False, at_home_after_task=False,
        grasp_z=-74.0, max_motion_s=45.0, motion_used=3.0, recent_steps=[],
        last_motion_alert="", hover_edge_confirmed=True,
    )
    assert "禁止多余 move_relative 微调" in txt_confirmed

    txt_unconfirmed = build_observation_text(
        step_idx=2, instruction="抓香蕉", curr_ticks=ticks, curr_pose=pose,
        holding_est=False, at_scan_pose=False, held_object_width_mm=32.0,
        surface_z_mm=-84.0, table_plane=None, is_place_task=False,
        placed_ok=False, ever_held=False, wants_home=False, at_home_after_task=False,
        grasp_z=-74.0, max_motion_s=45.0, motion_used=3.0, recent_steps=[],
        last_motion_alert="", hover_edge_confirmed=False,
    )
    assert "direction='left'" in txt_unconfirmed and "严禁调用 'right'" in txt_unconfirmed

    # show_fixed_jaw_danger_line=False 时 u=520 处不得出现红色虚线
    buf = io.BytesIO()
    Image.new("RGB", (320, 240), (190, 165, 135)).save(buf, format="JPEG", quality=92)
    no_red = draw_vlm_coordinate_grid(buf.getvalue(), show_horizontal_guide=True, show_fixed_jaw_danger_line=False, max_short_side=240)
    ov = np.asarray(Image.open(io.BytesIO(no_red)).convert("RGB"))
    col = ov[int(ov.shape[0] * 0.2):int(ov.shape[0] * 0.8), int(round(ov.shape[1] * 0.52)), :]
    red_px = (col[:, 0] > 180) & (col[:, 1] < 130) & (col[:, 2] < 130)
    assert int(np.count_nonzero(red_px)) == 0

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="抓香蕉", dry_run=True),
        bus=None, dry_arm=None, init_ticks=ticks, handeye_calib=None,
        surface_z_mm=-84.0, table_plane=None, scan_ticks_map=None, cruise_z=120.0, grasp_z=-74.0,
    )
    ctx.last_pick_obj_xy_mm = (359.0, 31.0)
    ctx.hover_obj_center_xy_mm = (359.0, 31.0)
    ctx.clear_hover_state()
    assert ctx.hover_obj_center_xy_mm is None
    assert ctx.last_pick_obj_xy_mm == (359.0, 31.0)


def test_hover_axis_grasp_blocks_local_pca_roll_override_and_keeps_jaw_edge_clearance() -> None:
    """复现 0ff0a3c22ff3：扫描位已提供完整长轴时，悬停局部切片伪 PCA roll 不得改写腕角，且必须执行 jaw_edge_3d 避让。"""
    from unittest.mock import patch
    from so101.agent.context import SessionContext
    from so101.agent.handlers.hover import handle_hover_pixel
    from so101.domain.agent import AgentRunSpec

    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.35, 390.0], [-0.35, 0.0, 175.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -78.0,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把香蕉拿起来", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-78.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-60.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        primary_camera="/dev/video4",
        scan_depth_frame=object(),
    )

    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(290.0, 88.0, 10.0, preferred_pitch_deg=85.0, roll_deg=-17.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    tip_h = fk.fk_ticks(hover_ticks)
    ex, ey, _ = fk.jaw_opening_dir_world(hover_ticks)
    h_exy = math.hypot(ex, ey)
    ux, uy = ex / h_exy, ey / h_exy

    fe_3d = [round(tip_h["x_mm"] + ux * 9.5, 1), round(tip_h["y_mm"] + uy * 9.5, 1)]
    me_3d = [round(tip_h["x_mm"] + ux * 44.5, 1), round(tip_h["y_mm"] + uy * 44.5, 1)]
    hover_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 11.4,
        "width_mm": 34.7,
        "length_mm": 44.6,
        "elongation": 2.03,
        "delta_xy_mm": [-12.0, 6.0],
        "delta_norm_mm": 13.4,
        "table_bias_mm": -16.6,
        "valid_ratio": 0.93,
        "fg_points": 3900,
        "off_center_grasp": True,
        "is_hollow_container": False,
        "recommended_roll_deg": 19.5,
        "jaw_edge_3d": {
            "s_fixed_mm": 9.5,
            "s_moving_mm": 44.5,
            "span_mm": 35.0,
            "fixed_edge_xy_mm": fe_3d,
            "moving_edge_xy_mm": me_3d,
            "jaw_dir_xy": [round(ux, 4), round(uy, 4)],
            "band_points": 3100,
        },
    }

    with (
        patch("so101.agent.handlers.hover._dp") as dp_mock,
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=object()),
        patch.object(ctx, "read_ticks_now", return_value=hover_ticks),
    ):
        dp_inst = dp_mock.return_value
        dp_inst.measure_scan_target_3d.return_value = {"reliable": False, "reason": "no_foreground_at_target"}
        dp_inst.execute_hover_xy.return_value = {
            "ok": True, "aborted": False, "blocked": False,
            "target_xy_mm": [round(tip_h["x_mm"], 1), round(tip_h["y_mm"], 1)],
            "hover_z_mm": 10.0, "achieved": tip_h, "elapsed_s": 0.5,
        }
        dp_inst.analyze_hover_target_3d.return_value = hover_3d
        out, _, _, _, _ = handle_hover_pixel(
            ctx,
            {
                "u": 350, "v": 340,
                "axis_u1": 400, "axis_v1": 90, "axis_u2": 390, "axis_v2": 410,
                "object_width_mm": 45, "object_height_mm": 30,
                "off_center_grasp": True, "auto_descend": False,
                "why": "香蕉长轴抓取防扭腕",
            },
            hover_ticks,
        )

    assert out["ok"] is True
    assert out["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out["hover_3d_servo"]["roll_suppressed_reason"] == "axis_or_off_center_locked"
    assert ctx.hover_3d_refinement is not None
    assert abs(float(ctx.hover_3d_refinement["refined_roll_deg"]) - float(out["roll_deg"])) <= 0.1
    assert ctx.hover_jaw_edges_xy_mm == ((fe_3d[0], fe_3d[1]), (me_3d[0], me_3d[1]))
    assert ctx.depth_measured_height_mm is None
    assert ctx.last_hover_target_xy is not None
    final_gap = (fe_3d[0] - ctx.last_hover_target_xy[0]) * ux + (fe_3d[1] - ctx.last_hover_target_xy[1]) * uy
    assert final_gap >= 7.5


def test_select_descent_pitch_relaxes_at_far_reach_and_keeps_90_midrange() -> None:
    """复现 57696ed4acc1 vs f9545074cc99：中距保持 90°，远端外沿自动放宽俯仰留足 J2/J3 限位裕量。"""
    from so101.motion.pick_primitives import _joint_limit_margin_ticks, _select_descent_pitch

    # 1. 中距舒适区（同成功记录 f9545074cc99）：保持 90° 垂直下探不变
    sol_mid, _, _ = kinematics.solve_ik_flexible_pitch(253.7, 96.2, -5.0, preferred_pitch_deg=90.0, roll_deg=99.1)
    assert sol_mid is not None
    seed_mid = {**sol_mid, 6: kinematics.gripper_open_tick()}
    assert _select_descent_pitch(253.7, 96.2, -82.0, 89.8, 99.1, seed_mid) == 90.0

    # 2. 远端极限区（同失败记录 57696ed4acc1）：curr_pitch=77.7° 时绝不硬加 +6° 到 83.7° 把 J2 逼到限位边缘
    sol_far, _, _ = kinematics.solve_ik_flexible_pitch(307.0, 143.7, -3.2, preferred_pitch_deg=77.7, roll_deg=98.9)
    assert sol_far is not None
    seed_far = {**sol_far, 6: kinematics.gripper_open_tick()}
    chosen_pitch = _select_descent_pitch(294.5, 135.8, -78.0, 77.7, 98.9, seed_far)
    assert chosen_pitch <= 81.0
    sol_chosen, err_chosen, _ = kinematics.solve_ik_flexible_pitch(
        294.5, 135.8, -78.0, preferred_pitch_deg=chosen_pitch, roll_deg=98.9, seed_ticks=seed_far
    )
    assert sol_chosen is not None and err_chosen <= 1.2
    assert _joint_limit_margin_ticks(sol_chosen) >= 150


def test_descend_and_pick_recovers_from_underreach_but_not_load_contact(monkeypatch) -> None:
    """下探非触碰欠程（>4mm）自动触发 1 次受限安全补降；若已触发负载触碰保护则严禁继续下压。"""
    from types import SimpleNamespace
    from so101.motion import calibrated_pick as cp

    start_sol, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 0.0, 60.0, preferred_pitch_deg=90.0, roll_deg=0.0)
    assert start_sol is not None
    start_ticks = {**start_sol, 6: kinematics.gripper_open_tick()}
    calls: list[dict[str, object]] = []

    def fake_linear_underreach(bus, cur_t, *, tx, ty, tz, pitch_deg, roll_deg, keep_grip, abort, **kwargs):
        calls.append({"tz": round(float(tz), 1), "trim": bool(kwargs.get("enable_gravity_trim", True)), "contact": bool(kwargs.get("contact_stop_on_load", False))})
        # 首次下探模拟远端欠程停在目标上方 13mm，补降段（enable_gravity_trim=True）真实落到位
        actual_z = float(tz) + 13.0 if (len(calls) == 1 and not kwargs.get("enable_gravity_trim", True)) else float(tz)
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, actual_z, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_t)
        assert sol is not None
        return {**cur_t, **sol}, 0.1, False, False, 0.0

    class _BusOk:
        def read_status(self, sid):
            return SimpleNamespace(position=1850, load=240, error=None)

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear_underreach)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))
    monkeypatch.setattr(cp.time, "sleep", lambda _: None)
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda bus, open_gripper=False, **kw: {
            "ok": True, "elapsed_s": 0.1, "holding": not open_gripper,
            "gripper_tick": 1850, "contact_tick": 1850, "gripper_goal_tick": 1840, "load": 240,
        },
    )
    res = cp.execute_descend_and_pick(_BusOk(), start_ticks, surface_z_mm=-80.0, object_height_mm=20.0, object_width_mm=30.0)
    assert res["ok"] is True
    assert res.get("descent_underreach_recovered") is True
    assert res["descent_shortfall_mm"] <= 1.0
    # 第 1 次为无微调下探，第 2 次为带触停保护的补降
    assert calls[0]["trim"] is False and calls[0]["contact"] is True
    assert calls[1]["trim"] is True and calls[1]["contact"] is True

    # Case B: 若首次下探触发负载触碰（blocked=True），绝不继续补降硬顶
    calls_blk: list[dict[str, object]] = []

    def fake_linear_contact(bus, cur_t, *, tx, ty, tz, pitch_deg, roll_deg, keep_grip, abort, **kwargs):
        calls_blk.append({"tz": round(float(tz), 1), "trim": bool(kwargs.get("enable_gravity_trim", True))})
        is_first = len(calls_blk) == 1
        actual_z = float(tz) + 12.0 if is_first else float(tz)
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, actual_z, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_t)
        assert sol is not None
        return {**cur_t, **sol}, 0.1, False, is_first, 0.0

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear_contact)
    res_blk = cp.execute_descend_and_pick(_BusOk(), start_ticks, surface_z_mm=-80.0, object_height_mm=20.0, object_width_mm=30.0)
    assert res_blk.get("descent_underreach_recovered") is None
    assert res_blk["descent_stop_reason"] == "load_contact"
    assert len(calls_blk) == 2  # 仅下探 + 抬升，无补降


def test_scan_3d_snaps_empty_curved_hollow_to_nearest_body_and_hover_warns_on_large_drift() -> None:
    """复现 4d5975c05148：1) 弯曲香蕉中空落空时扫描 3D 自动吸附最近实体；2) 悬停 3D 偏差 >16mm 时保留红线并发出偏差预警。"""
    import numpy as np
    from so101.agent.context import SessionContext
    from so101.agent.loop import _is_hover_edge_confirmed
    from so101.agent.observe import format_depth_context_note, is_hover_3d_xy_aligned
    from so101.domain.agent import AgentRunSpec
    from so101.domain.rgbd_perception import DepthFrame, build_scan_depth_geometry, measure_scan_target_3d

    # 1. 构造扫描深度图：在弯曲香蕉凹侧中心 (u=500, v=500) 为空桌面，偏移 60px 的 (u=500, v=625) 处有 25mm 高香蕉实体
    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.5, 420.0], [-0.5, 0.0, 160.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -80.0,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    geom = build_scan_depth_geometry(calib)
    assert geom is not None
    # 相机高度 z=120mm、桌面 z=-80mm -> 桌面深度 200mm (2000)，香蕉实体高 25mm -> 深度 175mm (1750)
    depth_u16 = np.full((480, 640), 2000, dtype=np.uint16)
    # 在 (u_px=290..350, v_px=285..315) 放一条 25mm 高的弯曲香蕉体，而中心 (320, 240) 为纯空桌面
    depth_u16[285:315, 290:350] = 1750
    df = DepthFrame(
        depth_u16=depth_u16,
        width=640,
        height=480,
        timestamp=1.0,
        seq=1,
        device="/dev/video0",
        rotate=0,
        depth_scale_mm=0.1,
        usb_speed_mbps=5000,
    )
    res_scan = measure_scan_target_3d(df, calib, 500.0, 500.0, span_u_norm=220.0, span_v_norm=220.0)
    assert res_scan["reliable"] is True
    assert res_scan.get("snapped_from_empty_hollow") is True
    snap_u, snap_v = res_scan["snapped_uv_norm"]
    assert 440.0 <= snap_u <= 560.0
    assert 580.0 <= snap_v <= 690.0  # 从 500 空心吸附到实体中心 (~635)

    # 2. 悬停 3D 偏差 27.4mm（复现 4d5975c05148）：绝不可标为 hover_edge_confirmed=True，也不可输出“无需微调”
    drifted = {
        "reliable": True,
        "height_mm": 10.0,
        "width_mm": 19.2,
        "delta_norm_mm": 27.4,
    }
    assert is_hover_3d_xy_aligned(drifted) is False
    note_warn = format_depth_context_note(hover_3d_refinement=drifted)
    assert "偏差预警" in note_warn
    assert "无需多余" not in note_warn

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把香蕉拿起来", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-80.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-60.0,
        hover_3d_refinement=drifted,
        hover_jaw_edges_xy_mm=((296.8, 131.0), (314.3, 138.9)),
    )
    assert _is_hover_edge_confirmed(ctx) is False

    # 3. 正常对齐（delta_norm_mm <= 16mm）：仍保持极速直下锁定
    aligned = {"reliable": True, "height_mm": 24.0, "width_mm": 32.0, "delta_norm_mm": 8.5}
    assert is_hover_3d_xy_aligned(aligned) is True
    assert "精对准已锁定" in format_depth_context_note(hover_3d_refinement=aligned)
    ctx.hover_3d_refinement = aligned
    assert _is_hover_edge_confirmed(ctx) is True


def test_auto_grasp_roll_flips_inward_when_outward_jaw_shift_exceeds_reach() -> None:
    """复现 0ee403e602d4 Step 1/4：外沿长条物默认垂直角往外退超臂展时，自动选用 180° 等效内退腕角。"""
    from so101.agent.context import SessionContext
    from so101.agent.handlers.helpers import _resolve_auto_grasp_roll
    from so101.domain.agent import AgentRunSpec

    # 简单线性手眼：u=0..1000 -> y=200..-200, v=0..1000 -> x=420..120
    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.625, 420.0], [-0.625, 0.0, 200.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -80.0,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把香蕉拿起来", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-80.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-79.5,
    )
    # 远端目标 (324.6, 143.4)，长轴沿 (-138.7, +57.5) 方向（u2 < u1 使 dy > 0）：
    # -45.9° 会向外推出去 (>360mm 超球形臂展)，而 +134.1° 向内退回 ~336mm 轻松可达
    roll_chosen, meta = _resolve_auto_grasp_roll(
        ctx,
        {"axis_u1": 310, "axis_v1": 150, "axis_u2": 160, "axis_v2": 580},
        target_x_mm=324.6,
        target_y_mm=143.4,
        target_z_mm=-10.0,
        center_height_mm=15.0,
        curr_ticks=dict(kinematics.SAFE_HOME_TICKS),
        object_width_mm=26.0,
        grasp_z_mm=-79.5,
    )
    assert meta is not None
    assert meta.get("inward_flipped") is True
    assert roll_chosen > 90.0
    cx, cy, _ = kinematics.compensate_single_jaw_xy(
        324.6, 143.4, -10.0, object_width_mm=26.0, pitch_deg=90.0, roll_deg=roll_chosen,
        seed_ticks=dict(kinematics.SAFE_HOME_TICKS), clearance_mm=12.5,
    )
    sol, err, _ = kinematics.solve_ik_flexible_pitch(
        cx, cy, -79.5, preferred_pitch_deg=84.0, roll_deg=roll_chosen, seed_ticks=dict(kinematics.SAFE_HOME_TICKS)
    )
    assert sol is not None and err <= 4.0


def test_vertical_j5_defaults_and_blocks_offcenter_blind_auto_descend() -> None:
    """验证：1) 默认 J5=0° 且中距下探优先严格 90° 垂直桌面；2) 悬停偏差 20mm 时禁止 scan_3d_verified 盲降。"""
    from unittest.mock import patch
    from so101.agent.context import SessionContext
    from so101.agent.handlers.helpers import resolve_default_grasp_roll
    from so101.agent.handlers.hover import handle_hover_pixel
    from so101.domain.agent import AgentRunSpec
    from so101.motion.pick_primitives import _select_descent_pitch

    calib = {
        "calibrated": True,
        "homography": [[0.0, -0.35, 310.0], [-0.35, 0.0, 110.0], [0.0, 0.0, 1.0]],
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": -90.0,
        "record_roll_deg": 14.8,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把圣女果拿起来", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=calib,
        surface_z_mm=-90.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=120.0,
        grasp_z=-86.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        primary_camera="/dev/video4",
        scan_depth_frame=object(),
    )
    # 1. 默认腕角不再沿用标定倾斜的 record_roll_deg=14.8°，而是保持 J5=0° 标准中位
    assert resolve_default_grasp_roll(ctx, {}, dict(kinematics.SAFE_HOME_TICKS)) == 0.0
    # 2. 即使悬停时略倾（78°），中距桌面下探仍自动拉回 90° 保持 J5 垂直桌面
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 40.0, -10.0, preferred_pitch_deg=78.0, roll_deg=0.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    assert _select_descent_pitch(210.0, 40.0, -86.0, 78.0, 0.0, hover_ticks) == 90.0

    # 3. 复现 3c49ef0ee9ca：悬停 3D 检出偏心 20mm 时，严禁走 scan_3d_verified 盲降，必须停在悬停位找准正上方
    tip_h = kinematics.fk_ticks(hover_ticks)
    with (
        patch("so101.agent.handlers.hover._dp") as dp_mock,
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=object()),
        patch.object(ctx, "read_ticks_now", return_value=hover_ticks),
    ):
        dp_inst = dp_mock.return_value
        dp_inst.measure_scan_target_3d.return_value = {
            "reliable": True, "height_mm": 28.0, "width_mm": 28.0, "length_mm": 30.0,
            "valid_ratio": 0.99, "fg_points": 1200, "center_xy_mm": [210.0, 40.0],
        }
        dp_inst.execute_hover_xy.return_value = {
            "ok": True, "aborted": False, "blocked": False,
            "target_xy_mm": [round(tip_h["x_mm"], 1), round(tip_h["y_mm"], 1)],
            "hover_z_mm": -10.0, "achieved": tip_h, "elapsed_s": 0.5,
        }
        dp_inst.analyze_hover_target_3d.return_value = {
            "reliable": False, "reason": "inside_min_stereo_range",
            "fg_points": 3500, "delta_norm_mm": 20.0, "width_mm": 32.0, "height_mm": 28.0,
        }
        out, _, _, _, _ = handle_hover_pixel(
            ctx,
            {"u": 300, "v": 300, "object_width_mm": 28, "object_height_mm": 25, "why": "找准正上方"},
            hover_ticks,
        )
    assert out["ok"] is True
    assert out.get("auto_descend") is not True
    dp_inst.dispatch_tool_call.assert_not_called()


def test_empty_grasp_returns_rapidly_to_scan_pose_and_clears_hover_state(monkeypatch) -> None:
    """空爪后应通过 safe_move_to_preset(enable_gravity_trim=True) 迅速回到初始扫描位并清空旧悬停态；回位受阻绝不误标 at_scan_pose。"""
    from unittest.mock import patch
    from so101.agent.context import SessionContext
    from so101.agent.handlers.pick import handle_descend_and_pick
    from so101.domain.agent import AgentRunSpec
    from so101.domain.pose import MotionResult
    from so101.motion import calibrated_pick as cp

    scan_ticks = dict(kinematics.SAFE_HOME_TICKS)
    start_sol, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 40.0, 20.0, preferred_pitch_deg=90.0, roll_deg=0.0)
    assert start_sol is not None
    start_ticks = {**start_sol, 6: kinematics.gripper_open_tick()}

    preset_calls: list[dict[str, object]] = []
    linear_calls: list[dict[str, object]] = []

    def fake_linear(bus, cur_t, *, tx, ty, tz, pitch_deg, roll_deg, keep_grip, abort, **kwargs):
        linear_calls.append({"tz": round(float(tz), 1), "trim": bool(kwargs.get("enable_gravity_trim", True))})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_t)
        assert sol is not None
        return {**cur_t, **sol}, 0.2, False, False, 0.0

    def fake_preset(bus, cur_t, tgt, **kwargs):
        preset_calls.append({"tgt": dict(tgt), **kwargs})
        blocked_flag = bool(getattr(fake_preset, "force_blocked", False))
        return False, MotionResult(
            achieved_ticks=dict(tgt),
            achieved_pose=kinematics.fk_ticks(tgt),
            elapsed_s=0.8,
            blocked=blocked_flag,
            aborted=False,
        )

    monkeypatch.setattr(cp, "_move_cartesian_linear", fake_linear)
    monkeypatch.setattr(cp.motion, "safe_move_to_preset", fake_preset)
    monkeypatch.setattr(cp.motion, "read_arm_ticks", lambda bus, fb: dict(fb))
    monkeypatch.setattr(cp.time, "sleep", lambda _: None)
    monkeypatch.setattr(
        cp.motion,
        "execute_gripper",
        lambda bus, open_gripper=False, **kw: {
            "ok": True, "elapsed_s": 0.1, "holding": False,
            "gripper_tick": kinematics.gripper_close_tick(), "load": 40,
        },
    )

    # 1. 空爪正常归位：直接走 safe_move_to_preset(enable_gravity_trim=True) 回扫描位，不浪费悬停抬升
    res = cp.execute_descend_and_pick(
        object(),
        start_ticks,
        surface_z_mm=-85.0,
        object_height_mm=24.0,
        object_width_mm=30.0,
        empty_return_scan_ticks=scan_ticks,
    )
    assert res["ok"] is False
    assert res["holding"] is False
    assert res.get("returned_to_scan") is True
    assert res.get("at_scan_pose") is True
    assert "扫描位" in res["reason"]
    assert len(linear_calls) == 1  # 仅下探 1 次，无多余悬停抬升
    assert len(preset_calls) == 1
    assert preset_calls[0]["enable_gravity_trim"] is True
    assert float(preset_calls[0]["max_speed_rad_s"]) >= 2.2

    # 2. 回扫描位遇阻：严禁误标 returned_to_scan / at_scan_pose
    fake_preset.force_blocked = True
    res_blk = cp.execute_descend_and_pick(
        object(),
        start_ticks,
        surface_z_mm=-85.0,
        object_height_mm=24.0,
        object_width_mm=30.0,
        empty_return_scan_ticks=scan_ticks,
    )
    assert res_blk.get("returned_to_scan") is None
    assert res_blk.get("at_scan_pose") is None
    assert res_blk["blocked"] is True
    fake_preset.force_blocked = False

    # 3. handle_descend_and_pick 上下文交接：设置 at_scan_pose=True 且彻底清空旧悬停态
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把山竹拿起来", dry_run=False),
        bus=object(),
        dry_arm=None,
        init_ticks=scan_ticks,
        handeye_calib={"calibrated": True},
        surface_z_mm=-85.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=-84.0,
        at_scan_pose=False,
        last_hover_target_xy=(220.0, 40.0),
        hover_obj_center_xy_mm=(235.0, 40.0),
        hover_jaw_edges_xy_mm=((225.0, 40.0), (255.0, 40.0)),
    )
    with patch("so101.agent.handlers.pick._dp") as dp_mock:
        dp_mock.return_value.execute_descend_and_pick.side_effect = cp.execute_descend_and_pick
        out, _, _, _, holding = handle_descend_and_pick(ctx, {"object_height_mm": 24}, start_ticks)
    assert holding is False
    assert out.get("returned_to_scan") is True
    assert ctx.at_scan_pose is True
    assert ctx.consecutive_empty_grasps == 1
    assert ctx.last_hover_target_xy is None
    assert ctx.hover_obj_center_xy_mm is None
    assert ctx.hover_jaw_edges_xy_mm is None


def test_far_desktop_reach_allows_physically_reachable_target_and_blocks_overstretch() -> None:
    """复现实机远端误报 (320.4, 159.0, -90.0)：354.3mm 球距可精准逆解(误差<1mm)须放行，真正超限(>93%)仍严格拦截。"""
    from so101.motion.cartesian_primitives import preflight_cartesian_waypoints
    from so101.motion.pick_primitives import _select_descent_pitch

    # 截图实测点 (320.4, 159.0, -90.0) 与更深贴桌 -98.0mm 均须通过球形包络与端点预检
    for z_val in (-90.0, -98.0):
        ok_env, msg_env = kinematics.check_spherical_reach(320.4, 159.0, z_val)
        assert ok_env is True, f"z={z_val} unexpectedly rejected: {msg_env}"
        p_sel = _select_descent_pitch(320.4, 159.0, z_val, 80.0, 0.0, dict(kinematics.SAFE_HOME_TICKS))
        ok_pre, err_pre, sols = preflight_cartesian_waypoints(
            [("抓取深度", 320.4, 159.0, z_val, p_sel, 0.0)],
            seed_ticks=dict(kinematics.SAFE_HOME_TICKS),
        )
        assert ok_pre is True, f"preflight failed at z={z_val}: {err_pre}"
        assert len(sols) == 1

    # 真正超过物理展长的远点 (430.0, 150.0, -90.0) 仍必须被球形包络拦截
    ok_far, _ = kinematics.check_spherical_reach(430.0, 150.0, -90.0)
    assert ok_far is False

