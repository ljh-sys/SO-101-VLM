"""阶段 1 RGB-D 深度双目感知与智能体集成单元测试（纯合成深度图，零硬件依赖）。"""
from __future__ import annotations

import time
from types import SimpleNamespace

import numpy as np

from so101 import kinematics
from so101.agent.dispatch import AgentRunSpec, SessionContext, dispatch_tool_call
from so101.domain.rgbd_perception import (
    build_scan_depth_geometry,
    measure_container_rim_3d,
    measure_scan_target_3d,
    probe_pixel_3d,
    render_depth_colormap_jpeg,
    verify_depth_scale_mm,
)
from so101.hardware.depth_cam import DepthFrame, rotate_depth_array, temporal_median_depth


def _make_vertical_scan_calib(zc_mm: float = 220.0, z_table_mm: float = -6.0) -> dict:
    """构造光轴竖直朝下的理想 640x480 扫描位手眼标定（fx=fy=400, cx=320, cy=240）。"""
    fx = fy = 400.0
    cx, cy = 320.0, 240.0
    xc_true, yc_true = 205.0, 0.0
    dz = zc_mm - z_table_mm
    h_w2p = np.array(
        [
            [0.0, -fx / dz, cx + fx * yc_true / dz],
            [-fy / dz, 0.0, cy + fy * xc_true / dz],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    h_p2w = np.linalg.inv(h_w2p)
    return {
        "calibrated": True,
        "homography": h_p2w.tolist(),
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": z_table_mm,
        "table_plane": [0.0, 0.0, z_table_mm],
    }


def _make_depth_frame(height_map_mm: np.ndarray, *, zc_mm: float = 220.0, z_table_mm: float = -6.0, scale_mm: float = 0.1) -> DepthFrame:
    """将相对桌面的高度图 (H, W) 转为竖直俯拍 D405 Z16 DepthFrame。"""
    dz_table = zc_mm - z_table_mm
    d_mm = np.where(np.isnan(height_map_mm), 0.0, np.maximum(70.0, dz_table - height_map_mm))
    u16 = np.round(d_mm / scale_mm).astype(np.uint16)
    h, w = u16.shape
    return DepthFrame(
        depth_u16=u16,
        width=w,
        height=h,
        depth_scale_mm=scale_mm,
        timestamp=time.monotonic(),
        seq=1,
        device="/dev/video0",
        rotate=180,
        usb_speed_mbps=480,
    )


def test_depth_rotation_and_temporal_median_ignore_holes():
    arr = np.array([[10, 20], [30, 40]], dtype=np.uint16)
    assert np.array_equal(rotate_depth_array(arr, 180), np.array([[40, 30], [20, 10]], dtype=np.uint16))
    assert np.array_equal(rotate_depth_array(arr, 90), np.array([[30, 10], [40, 20]], dtype=np.uint16))

    f1 = np.array([[0, 1000], [2000, 0]], dtype=np.uint16)
    f2 = np.array([[1500, 1020], [2040, 0]], dtype=np.uint16)
    f3 = np.array([[1520, 1900], [2020, 0]], dtype=np.uint16)
    med = temporal_median_depth([f1, f2, f3])
    assert int(med[0, 0]) == 1510  # 2 帧有效取均值
    assert int(med[0, 1]) == 1020  # 3 帧有效取中值，过滤 1900 噪点
    assert int(med[1, 0]) == 2020
    assert int(med[1, 1]) == 0


def test_depth_scale_self_verification_and_colormap():
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    # 桌面在 ~226mm：raw=2260 对应 0.1mm/count；即使名义传入 1.0 也应自纠回 0.1
    table_u16 = np.full((480, 640), 2260, dtype=np.uint16)
    assert verify_depth_scale_mm(table_u16, 0.1, calib) == 0.1
    assert verify_depth_scale_mm(table_u16, 1.0, calib) == 0.1

    frame = _make_depth_frame(np.zeros((480, 640), dtype=np.float64), scale_mm=0.1)
    jpg = render_depth_colormap_jpeg(frame)
    assert jpg.startswith(b"\xff\xd8") and len(jpg) > 1000


def test_measure_scan_target_3d_small_round_and_rotated_rod():
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    geom = build_scan_depth_geometry(calib)
    assert geom is not None

    # 1. 中心放置一个 24mm 直径、24mm 高的小圆物体（如圣女果/小积木）
    h_map = np.zeros((480, 640), dtype=np.float64)
    yy, xx = np.mgrid[0:480, 0:640]
    # 在 dz=226, fx=400 下 1px = 0.565mm，半径 12mm ≈ 21.2px
    r_px = np.hypot(xx - 320.0, yy - 240.0)
    h_map[r_px <= 21.5] = 24.0
    frame = _make_depth_frame(h_map)

    probe = probe_pixel_3d(frame, calib, 500.0, 500.0)
    assert probe["ok"] is True
    assert 20.0 <= float(probe["height_above_table_mm"]) <= 27.0

    meas = measure_scan_target_3d(frame, calib, 500.0, 500.0)
    assert meas["reliable"] is True
    assert 21.0 <= meas["height_mm"] <= 27.0
    assert 18.0 <= meas["width_mm"] <= 28.0

    # 2. 倾斜 45° 的细长杆（宽 ~14mm，高 ~12mm）
    h_rod = np.zeros((480, 640), dtype=np.float64)
    dx = xx - 320.0
    dy = yy - 240.0
    along = (dx + dy) / np.sqrt(2.0)
    across = (-dx + dy) / np.sqrt(2.0)
    h_rod[(np.abs(along) <= 75.0) & (np.abs(across) <= 12.0)] = 12.0
    meas_rod = measure_scan_target_3d(_make_depth_frame(h_rod), calib, 500.0, 500.0)
    assert meas_rod["reliable"] is True
    assert 9.0 <= meas_rod["height_mm"] <= 15.0
    assert 10.0 <= meas_rod["width_mm"] <= 19.0
    assert meas_rod["length_mm"] >= 55.0


def test_measure_container_rim_3d_elevated_flat_and_transparent_fallback():
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    yy, xx = np.mgrid[0:480, 0:640]

    # 1. 高 85mm 纸杯口沿环形结构
    h_cup = np.zeros((480, 640), dtype=np.float64)
    r_px = np.hypot(xx - 320.0, yy - 240.0)
    h_cup[(r_px >= 32.0) & (r_px <= 52.0)] = 85.0
    rim = measure_container_rim_3d(_make_depth_frame(h_cup), calib, 500.0, 500.0)
    assert rim["reliable"] is True
    assert rim["is_elevated"] is True
    assert 78.0 <= rim["rim_height_mm"] <= 92.0

    # 2. 空桌面平放
    flat = measure_container_rim_3d(_make_depth_frame(np.zeros((480, 640))), calib, 500.0, 500.0)
    assert flat["reliable"] is True
    assert flat["is_elevated"] is False
    assert flat["rim_height_mm"] == 0.0

    # 3. 透明玻璃杯大面积深度空洞 -> 必须 reliable=False 安全降级
    h_holes = np.full((480, 640), np.nan, dtype=np.float64)
    holes = measure_container_rim_3d(_make_depth_frame(h_holes), calib, 500.0, 500.0)
    assert holes["reliable"] is False


def test_dispatch_hover_and_place_use_3d_depth_and_fallback_cleanly(monkeypatch):
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    yy, xx = np.mgrid[0:480, 0:640]
    h_scene = np.zeros((480, 640), dtype=np.float64)
    # 物体在 (u=500, v=500) -> 实高 22mm，直径 ~24mm
    h_scene[np.hypot(xx - 320.0, yy - 240.0) <= 21.0] = 22.0
    # 高杯在 (u=700, v=500) -> px=(448, 240)，口沿实高 82mm
    r_cup = np.hypot(xx - 448.0, yy - 240.0)
    h_scene[(r_cup >= 26.0) & (r_cup <= 46.0)] = 82.0
    depth_frame = _make_depth_frame(h_scene)

    seen_hover: dict = {}
    seen_place: dict = {}

    def fake_hover(_bus, _ticks, **kw):
        seen_hover.update(kw)
        return {"ok": True, "aborted": False, "blocked": False, "achieved": kinematics.fk_ticks(_ticks), "elapsed_s": 0.4}

    def fake_place(_bus, _ticks, **kw):
        seen_place.update(kw)
        return {"ok": True, "aborted": False, "blocked": False, "placed": True, "holding": False, "achieved": kinematics.fk_ticks(_ticks), "elapsed_s": 0.6}

    monkeypatch.setattr("so101.agent.dispatch.execute_hover_xy", fake_hover)
    monkeypatch.setattr("so101.agent.dispatch.execute_place_xy", fake_place)

    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把小物体放到杯子里", dry_run=False),
        bus=SimpleNamespace(),
        dry_arm=None,
        init_ticks=init_ticks,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=[0.0, 0.0, -6.0],
        scan_ticks_map=dict(init_ticks),
        cruise_z=95.0,
        grasp_z=18.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=depth_frame,
    )

    # 1. VLM 故意高估成 65x65mm 且未传 span_u/span_v -> 深度 3D 实测应自动纠回 ~22mm
    out_h, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 500, "v": 500, "object_width_mm": 65, "object_height_mm": 65}, init_ticks
    )
    assert out_h["ok"] is True
    assert out_h.get("depth_measured") is True
    assert 18.0 <= seen_hover["object_width_mm"] <= 28.0
    assert ctx.held_object_height_mm is not None and 19.0 <= ctx.held_object_height_mm <= 26.0

    # 2. 持物放置时 VLM 故意漏传 place_target_height_mm 且给偏低的 place_height_mm=60 -> 深度实测口沿 ~82mm 并自动抬高安全释放高度
    ctx.last_holding = True
    ctx.close_commanded = True
    ctx.held_object_width_mm = 24.0
    out_pl, _, _, _, _ = dispatch_tool_call(
        ctx, "place_pixel", {"u": 700, "v": 500, "place_height_mm": 60}, init_ticks
    )
    assert out_pl["ok"] is True
    assert 75.0 <= out_pl["place_target_height_mm"] <= 90.0
    assert seen_place["place_height_mm"] >= 95.0


def test_phase2_6dof_cam_in_wrist_and_hover_3d_servo():
    """阶段 2：验证 6-DoF 外参推导与悬停近距 3D 质心纠偏、细长物自动主轴 roll_deg 与中空容器检测。"""
    from so101.domain.rgbd_perception import (
        analyze_hover_target_3d,
        camera_pose_at_ticks,
        compute_cam_in_wrist_tf,
    )

    scan_ticks = {1: 2048, 2: 1700, 3: 2150, 4: 3000, 5: 2048, 6: 3054}
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    calib["scan_ticks"] = {str(k): v for k, v in scan_ticks.items()}

    t_wc = compute_cam_in_wrist_tf(calib)
    assert t_wc is not None and t_wc.shape == (4, 4)
    # 回到同一扫描位刻度时，任意位姿反投影应精准复原扫描位光心与旋转矩阵
    base_geom = build_scan_depth_geometry(calib)
    assert base_geom is not None
    g_scan = camera_pose_at_ticks(calib, scan_ticks)
    assert g_scan is not None
    assert np.allclose(g_scan.c_base, base_geom.c_base, atol=1e-4)
    assert np.allclose(g_scan.r_c2b, base_geom.r_c2b, atol=1e-5)
    zc_eff = float(g_scan.c_base[2])

    # 悬停视角下目标偏离预期中心 ~10mm 且为 45° 倾斜细长物 -> 应自动输出纠偏中心与推荐 roll_deg
    yy, xx = np.mgrid[0:480, 0:640]
    h_rod = np.zeros((480, 640), dtype=np.float64)
    dx_p = xx - 306.0
    dy_p = yy - 222.0
    along = (dx_p + dy_p) / np.sqrt(2.0)
    across = (-dx_p + dy_p) / np.sqrt(2.0)
    h_rod[(np.abs(along) <= 70.0) & (np.abs(across) <= 13.0)] = 14.0
    h3d = analyze_hover_target_3d(
        _make_depth_frame(h_rod, zc_mm=zc_eff),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        preferred_roll_deg=-90.0,
    )
    assert h3d["reliable"] is True
    assert h3d["elongation"] >= 1.55
    assert h3d["delta_norm_mm"] >= 5.0
    assert h3d["is_hollow_container"] is False

    # 中空开口杯子识别
    h_cup = np.zeros((480, 640), dtype=np.float64)
    r_p = np.hypot(xx - 320.0, yy - 240.0)
    h_cup[(r_p >= 28.0) & (r_p <= 46.0)] = 75.0
    h3d_cup = analyze_hover_target_3d(
        _make_depth_frame(h_cup, zc_mm=zc_eff),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
    )
    assert h3d_cup["reliable"] is True
    assert h3d_cup["is_hollow_container"] is True


def test_phase3_elevation_map_corridor_avoidance_and_delta_verify():
    """阶段 3：验证 2.5D 高度图走廊避障查询、场景摘要提取与抓放前后深度差分验证。"""
    from so101.domain.rgbd_perception import build_elevation_map, verify_depth_region_delta

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    yy, xx = np.mgrid[0:480, 0:640]

    # 在工作区中心 (205, 0) 放置一个 95mm 高的障碍杯，从 (205, -80) 飞到 (205, 80) 必须探测到该障碍
    h_before = np.zeros((480, 640), dtype=np.float64)
    h_before[np.hypot(xx - 320.0, yy - 240.0) <= 32.0] = 95.0
    f_before = _make_depth_frame(h_before)
    f_after = _make_depth_frame(np.zeros((480, 640), dtype=np.float64))

    emap = build_elevation_map(f_before, calib)
    assert emap is not None
    obs_z = emap.query_corridor_max_z((205.0, -90.0), (205.0, 90.0), half_width_mm=36.0)
    assert 85.0 <= obs_z <= 105.0
    # 绕开走廊的一侧应无障碍
    clear_z = emap.query_corridor_max_z((140.0, -90.0), (140.0, 90.0), half_width_mm=25.0)
    assert clear_z == 0.0

    summary = emap.extract_scene_height_summary()
    assert len(summary) >= 1 and summary[0]["height_mm"] >= 85.0

    # 深度差分：移除确认 + 新增确认
    d_rem = verify_depth_region_delta(f_before, f_after, calib, (205.0, 0.0))
    assert d_rem["reliable"] is True and d_rem["confirmed_removed"] is True and d_rem["confirmed_added"] is False
    d_add = verify_depth_region_delta(f_after, f_before, calib, (205.0, 0.0))
    assert d_add["reliable"] is True and d_add["confirmed_added"] is True and d_add["confirmed_removed"] is False


def test_phase4_pointcloud_and_lerobot_depth_schema():
    """阶段 4：验证 3D 控制台点云导出格式与 LeRobot v2.1 可选深度图轨道 Schema。"""
    from so101.dataset.schema import DEPTH_CAMERA_KEY, build_lerobot_info
    from so101.domain.rgbd_perception import extract_pointcloud_for_viewer

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    h_map = np.zeros((480, 640), dtype=np.float64)
    yy, xx = np.mgrid[0:480, 0:640]
    h_map[np.hypot(xx - 320.0, yy - 240.0) <= 30.0] = 60.0
    pc = extract_pointcloud_for_viewer(_make_depth_frame(h_map), calib, max_points=1200)
    assert pc["ok"] is True
    assert 100 <= pc["count"] <= 1200
    assert len(pc["positions"]) == pc["count"] * 3
    assert len(pc["colors"]) == pc["count"] * 3

    info_rgb = build_lerobot_info(total_episodes=1, total_frames=30, include_depth=False)
    assert DEPTH_CAMERA_KEY not in info_rgb["features"]
    info_rgbd = build_lerobot_info(total_episodes=1, total_frames=30, include_depth=True)
    assert DEPTH_CAMERA_KEY in info_rgbd["features"]
    assert info_rgbd["features"][DEPTH_CAMERA_KEY]["info"]["video.is_depth_map"] is True


def test_self_filter_removes_gripper_points_and_gates_close_hover():
    """运动学自剔除必须过滤腕部/夹爪包络内的自身点云，且悬停盲区 (<72mm) 主动退回。"""
    from so101.domain.rgbd_perception import (
        analyze_hover_target_3d,
        build_elevation_map,
        filter_robot_self_points,
    )

    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    tip = kinematics.fk_ticks(scan_ticks)
    # 构造两个点：1 个位于指尖本体附近（应剔除），1 个位于桌面物体处（应保留）
    pts = np.array(
        [
            [tip["x_mm"], tip["y_mm"], tip["z_mm"] + 10.0],
            [tip["x_mm"], tip["y_mm"], -6.0 + 30.0],
        ],
        dtype=np.float64,
    )
    keep = filter_robot_self_points(pts, scan_ticks, is_hover=False)
    assert bool(keep[0]) is False
    assert bool(keep[1]) is True

    # 悬停过近（镜头距预期物体顶面 <72mm）应触发 inside_min_stereo_range 安全门控
    calib = _make_vertical_scan_calib(zc_mm=130.0, z_table_mm=-6.0)
    h_map = np.zeros((480, 640), dtype=np.float64)
    res_close = analyze_hover_target_3d(
        _make_depth_frame(h_map, zc_mm=130.0),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        expected_obj_height_mm=70.0,
    )
    assert res_close["reliable"] is False
    assert res_close.get("reason") == "inside_min_stereo_range"

    # 2.5D 高度图构建后无异常
    emap = build_elevation_map(_make_depth_frame(h_map), _make_vertical_scan_calib())
    assert emap is not None


def test_dataset_store_commits_rgbd_depth_video_track(tmp_path):
    """当录制帧携带 depth_jpeg_bytes 时，DatasetStore 应同步写出 wrist_depth MP4 并在 info.json 声明深度轨。"""
    import json
    from so101.dataset.schema import DEPTH_CAMERA_KEY, RecordedFrame
    from so101.dataset.store import DatasetStore

    store = DatasetStore(root=tmp_path)
    meta = store.create_dataset(name="rgbd_test", task="pick ball", slug="rgbd_test")
    slug = meta["slug"]

    rgb_jpg = render_depth_colormap_jpeg(_make_depth_frame(np.zeros((480, 640))), quality=70)
    depth_jpg = render_depth_colormap_jpeg(_make_depth_frame(np.full((480, 640), 40.0)), quality=70)
    frames = [
        RecordedFrame(
            timestamp_s=i / 30.0,
            state=[0.0, 0.0, 0.0, 80.0, -90.0, 50.0],
            gripper_goal_pct=50.0,
            jpeg_bytes=rgb_jpg,
            depth_jpeg_bytes=depth_jpg,
        )
        for i in range(6)
    ]
    ep = store.commit_episode(slug, frames, session_id="s_rgbd", steps=2, summary="ok")
    assert ep.get("depth_video_key") is not None
    assert store.episode_depth_video_path(slug, 0).is_file()
    info = json.loads((store.dataset_dir(slug) / "meta" / "info.json").read_text(encoding="utf-8"))
    assert DEPTH_CAMERA_KEY in info["features"]
    assert info["features"][DEPTH_CAMERA_KEY]["info"]["video.is_depth_map"] is True
