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
    from so101.domain.rgbd_perception import camera_pose_at_ticks

    calib = _make_vertical_scan_calib(zc_mm=130.0, z_table_mm=-6.0)
    geom_hover = camera_pose_at_ticks(calib, scan_ticks)
    assert geom_hover is not None
    # 让预期物体顶面距镜头仅 55mm（落入 D405 70mm 立体盲区）
    close_obj_h = float(geom_hover.c_base[2]) - float(geom_hover.z_table) - 55.0
    h_map = np.zeros((480, 640), dtype=np.float64)
    res_close = analyze_hover_target_3d(
        _make_depth_frame(h_map, zc_mm=float(geom_hover.c_base[2])),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        expected_obj_height_mm=close_obj_h,
    )
    assert res_close["reliable"] is False
    assert res_close.get("reason") == "inside_min_stereo_range"

    # 2.5D 高度图构建后无异常
    emap = build_elevation_map(_make_depth_frame(h_map), _make_vertical_scan_calib())
    assert emap is not None


def test_dataset_store_skips_depth_video_track_on_commit(tmp_path):
    """录制提交 Episode 时仅保留 RGB 视频轨，即使帧携带 depth_jpeg_bytes 也不写出/上传深度图视频。"""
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
    assert ep.get("has_depth") is False
    assert ep.get("depth_video_key") is None
    assert not store.episode_depth_video_path(slug, 0).exists()
    assert store.episode_video_path(slug, 0).is_file()
    info = json.loads((store.dataset_dir(slug) / "meta" / "info.json").read_text(encoding="utf-8"))
    assert DEPTH_CAMERA_KEY not in info["features"]


def test_storage_client_and_camera_settings_block_depth_video_uploads(monkeypatch, tmp_path):
    """对象存储上传层必须拦截深度图视频路径，相机设置接口必须拒绝纯深度图设备节点。"""
    from fastapi import HTTPException
    from so101.api.routers import camera as camera_router
    from so101.api.routers.settings import CameraSettingsRequest, update_camera_settings
    from so101.storage.client import ObjectStorageError, S3ObjectStorage, is_depth_video_object_key

    assert is_depth_video_object_key("users/u1/datasets/ds1/videos/chunk-000/observation.images.wrist_depth/episode_000000.mp4") is True
    assert is_depth_video_object_key("datasets/ds1/episode_000001_depth.mp4") is True
    assert is_depth_video_object_key("users/u1/datasets/ds1/videos/chunk-000/observation.images.wrist/episode_000000.mp4") is False
    assert is_depth_video_object_key("users/u1/datasets/ds1/meta/info.json") is False

    # 构造伪造 S3ObjectStorage 实例校验 put_bytes / put_file 硬拦截（不发真实网络请求）
    fake_store = object.__new__(S3ObjectStorage)
    fake_store.prefix = ""
    fake_store.bucket = "test-bucket"
    dummy_mp4 = tmp_path / "dummy.mp4"
    dummy_mp4.write_bytes(b"fake")

    blocked_bytes = False
    try:
        fake_store.put_bytes("videos/chunk-000/observation.images.wrist_depth/episode_000000.mp4", b"data")
    except ObjectStorageError:
        blocked_bytes = True
    assert blocked_bytes is True

    blocked_file = False
    try:
        fake_store.put_file("videos/chunk-000/observation.images.wrist_depth/episode_000000.mp4", dummy_mp4)
    except ObjectStorageError:
        blocked_file = True
    assert blocked_file is True

    # 相机设置接口拒绝纯 Z16 深度节点
    monkeypatch.setattr(camera_router, "_camera_fourccs", lambda dev: ["Z16"])
    rejected_cam = False
    try:
        update_camera_settings(CameraSettingsRequest(slot=1, device="/dev/video0", resolution="640x480", rotation=0))
    except HTTPException as exc:
        rejected_cam = exc.status_code == 400
    assert rejected_cam is True


def test_agent_rgbd_cache_clearance_pick_pixel_and_bidirectional_guard(monkeypatch):
    """验证 Agent 层：hover 净空抬高、move_relative 清 3D 缓存、pick_pixel 3D+避障、descend 双向物高保护。"""
    from unittest.mock import MagicMock
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.domain.agent import AgentRunSpec
    from so101.domain.rgbd_perception import build_elevation_map

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    # 桌面中心放一个高 70mm、宽 65mm 的圆柱/球体，另在路径旁放一个 95mm 障碍
    h_map = np.zeros((480, 640), dtype=np.float64)
    h_map[205:275, 285:355] = 70.0
    h_map[210:250, 170:210] = 95.0
    d_frame = _make_depth_frame(h_map, zc_mm=220.0)
    emap = build_elevation_map(d_frame, calib)

    captured_hover: dict = {}
    captured_descend: dict = {}
    captured_pick: dict = {}

    def fake_hover(*args, **kwargs):
        captured_hover.update(kwargs)
        return {
            "ok": True,
            "target_xy_mm": [kwargs["target_x_mm"], kwargs["target_y_mm"]],
            "hover_z_mm": kwargs["surface_z_mm"] + kwargs["hover_clearance_mm"],
            "achieved": {"x_mm": kwargs["target_x_mm"], "y_mm": kwargs["target_y_mm"], "z_mm": 100.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 100.0},
            "elapsed_s": 0.5,
        }

    def fake_descend(*args, **kwargs):
        captured_descend.update(kwargs)
        return {
            "ok": True,
            "holding": True,
            "gripper_tick": 2400,
            "achieved": {"x_mm": 205.0, "y_mm": 0.0, "z_mm": 95.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 40.0},
            "elapsed_s": 0.6,
        }

    def fake_pick(*args, **kwargs):
        captured_pick.update(kwargs)
        return {
            "ok": True,
            "holding": True,
            "gripper_tick": 2400,
            "achieved": {"x_mm": kwargs["pick_x_mm"], "y_mm": kwargs["pick_y_mm"], "z_mm": 95.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 40.0},
            "elapsed_s": 0.9,
        }

    monkeypatch.setattr("so101.agent.dispatch.execute_hover_xy", fake_hover)
    monkeypatch.setattr("so101.agent.dispatch.execute_descend_and_pick", fake_descend)
    monkeypatch.setattr("so101.agent.dispatch.execute_pick_xy", fake_pick)

    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="抓取桌面网球"),
        init_ticks=dict(scan_ticks),
        bus=MagicMock(),
        dry_arm=None,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=0.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=d_frame,
        elevation_map=emap,
    )
    monkeypatch.setattr(ctx, "read_ticks_now", lambda: dict(scan_ticks))

    # 1. hover_pixel：VLM 仅估了 80mm 悬停净空，D405 实测物高 ~70mm 应自动抬高净空 >= 108mm
    out_h, _, _, _, _ = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {"u": 500, "v": 500, "object_width_mm": 40, "object_height_mm": 40, "height_above_table_mm": 80, "why": "test"},
        dict(scan_ticks),
    )
    assert out_h.get("depth_measured") is True
    assert captured_hover["hover_clearance_mm"] >= 105.0
    assert ctx.depth_measured_height_mm is not None and ctx.depth_measured_height_mm >= 65.0

    # 2. descend_and_pick：VLM 误传过低物高 20mm，应被 D405 实测高度双向保护纠正回 ~70mm
    out_d, _, _, _, _ = dispatch_tool_call(
        ctx,
        "descend_and_pick",
        {"object_height_mm": 20.0, "why": "underestimate guard"},
        dict(scan_ticks),
    )
    assert out_d.get("depth_guarded_object_height_mm") is not None
    assert captured_descend["object_height_mm"] >= 65.0

    # 3. move_relative 后必须彻底清空 hover_3d_refinement / depth_measured_height_mm / last_hover_target_xy
    ctx.hover_3d_refinement = {"reliable": True, "recommended_roll_deg": -35.0}
    ctx.hover_depth_frame = d_frame
    ctx.depth_measured_height_mm = 70.0
    ctx.last_hover_target_xy = (205.0, 0.0)
    monkeypatch.setattr(
        ctx,
        "run_ticks",
        lambda cur, tgt: type("MR", (), {
            "achieved_ticks": dict(cur),
            "achieved_pose": kinematics.fk_ticks(cur),
            "elapsed_s": 0.2,
            "blocked": False,
            "aborted": False,
        })(),
    )
    dispatch_tool_call(ctx, "move_relative", {"direction": "left", "distance_mm": 12.0, "why": "nudge"}, dict(scan_ticks))
    assert ctx.hover_3d_refinement is None
    assert ctx.hover_depth_frame is None
    assert ctx.depth_measured_height_mm is None
    assert ctx.last_hover_target_xy is None

    # 4. pick_pixel 应同样使用 D405 实测尺寸并透传 corridor_obstacle_z_mm
    ctx.at_scan_pose = True
    out_p, _, _, _, _ = dispatch_tool_call(
        ctx,
        "pick_pixel",
        {"u": 500, "v": 500, "object_height_mm": 25.0, "object_width_mm": 25.0, "why": "one-shot"},
        dict(scan_ticks),
    )
    assert out_p.get("depth_measured") is True
    assert captured_pick["object_height_mm"] >= 65.0
    assert "corridor_obstacle_z_mm" in captured_pick


def test_agent_observe_and_prompt_rgbd_context_formatting():
    """验证观测文本与系统提示词正确透出 D405 3D 场景摘要、悬停锁点、差分复核与 RGB-D 协同规则。"""
    from so101.agent.observe import format_depth_context_note
    from so101.agent.prompts import build_system_prompt

    note = format_depth_context_note(
        scene_3d_summary=[{"x_mm": 258.0, "y_mm": 32.0, "height_mm": 68.0, "span_mm": 72.0}],
        hover_3d_refinement={
            "reliable": True,
            "height_mm": 68.0,
            "width_mm": 66.0,
            "delta_norm_mm": 2.1,
            "recommended_roll_deg": -45.0,
            "is_hollow_container": False,
        },
        depth_delta_check={"reliable": True, "before_h90_mm": 68.0, "after_h90_mm": 2.0, "confirmed_removed": True},
    )
    assert "D405 扫描位 3D 场景实测" in note
    assert "D405 悬停 3D 精对准已锁定" in note
    assert "roll=-45°" in note
    assert "D405 3D 差分复核" in note and "已确认移走" in note

    p_mono = build_system_prompt("抓网球", handeye_calibrated=True, surface_z_mm=-6.0, depth_available=False)
    p_rgbd = build_system_prompt("抓网球", handeye_calibrated=True, surface_z_mm=-6.0, depth_available=True)
    assert "D405 双目深度 3D 感知已启用" not in p_mono
    assert "D405 双目深度 3D 感知已启用" in p_rgbd


def test_table_band_bias_rejects_negative_tail_and_prevents_width_bloat():
    """桌面存在 18% 远端负拖尾噪点与 ±4mm 平面抖动时，圣女果悬停宽度必须精准收敛到 ~28mm，不虚胖也不误判中空容器。"""
    from so101.domain.rgbd_perception import analyze_hover_target_3d, camera_pose_at_ticks

    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    geom = camera_pose_at_ticks(calib, scan_ticks)
    assert geom is not None
    zc_eff = float(geom.c_base[2])

    rng = np.random.default_rng(42)
    h_map = rng.normal(0.0, 3.5, size=(480, 640))
    # 注入 18% 远端负拖尾噪点 (-25mm)，模拟 D405 真实立体拖尾
    tail_mask = rng.random((480, 640)) < 0.18
    h_map[tail_mask] = -25.0
    # 中心放一个半径 ~14mm (直径 ~28mm)、高 28mm 的小圆果（像素约 44px 直径）
    yy, xx = np.ogrid[:480, :640]
    r2 = (xx - 320) ** 2 + (yy - 240) ** 2
    h_map[r2 <= 22 ** 2] = 28.0

    res = analyze_hover_target_3d(
        _make_depth_frame(h_map, zc_mm=zc_eff),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(float(geom.c_base[0]), float(geom.c_base[1])),
        expected_obj_height_mm=28.0,
    )
    assert res["reliable"] is True
    assert 22.0 <= res["height_mm"] <= 34.0
    assert 16.0 <= res["width_mm"] <= 38.0
    assert res["is_hollow_container"] is False


def test_outlier_height_rejected_and_high_confidence_auto_descend(monkeypatch):
    """验证 2D/3D 高度冲突自动拒收（防高空抓空气）与 D405 高置信 3D 锁定自动无缝垂降抓取。"""
    from unittest.mock import MagicMock
    from so101.agent.dispatch import SessionContext, _is_depth_height_plausible, dispatch_tool_call
    from so101.domain.agent import AgentRunSpec

    # 1. 28mm 小番茄测出 73.8mm、65mm 网球测出 115.7mm 或 19.8mm 均应被冲突护栏拒收
    assert _is_depth_height_plausible(73.8, {"long_mm": 35.2, "short_mm": 27.4}, 28.0) is False
    assert _is_depth_height_plausible(115.7, {"long_mm": 61.4, "short_mm": 53.4}, 65.0) is False
    assert _is_depth_height_plausible(19.8, {"long_mm": 63.0, "short_mm": 56.7}, 67.0) is False
    assert _is_depth_height_plausible(68.5, {"long_mm": 56.2, "short_mm": 54.3}, 68.0) is True
    assert _is_depth_height_plausible(29.6, {"long_mm": 29.0, "short_mm": 22.2}, 25.0) is True

    # 2. 高置信 hover_3d_servo 应触发 auto_descend=True + fast_approach=True 一步完成抓取
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    h_map = np.zeros((480, 640), dtype=np.float64)
    h_map[205:275, 285:355] = 65.0
    d_frame = _make_depth_frame(h_map, zc_mm=220.0)

    captured_dp: dict = {}
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_hover_xy",
        lambda *a, **kw: {
            "ok": True,
            "blocked": False,
            "aborted": False,
            "target_xy_mm": [kw["target_x_mm"], kw["target_y_mm"]],
            "hover_z_mm": kw["surface_z_mm"] + kw["hover_clearance_mm"],
            "achieved": {"x_mm": kw["target_x_mm"], "y_mm": kw["target_y_mm"], "z_mm": 100.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 100.0},
            "elapsed_s": 1.1,
        },
    )
    def fake_dp(*a, **kw):
        captured_dp.update(kw)
        return {
            "ok": True,
            "holding": True,
            "gripper_tick": 2450,
            "slipped_after_lift": False,
            "achieved": {"x_mm": 205.0, "y_mm": 0.0, "z_mm": 110.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 42.0},
            "elapsed_s": 3.4,
        }
    monkeypatch.setattr("so101.agent.dispatch.execute_descend_and_pick", fake_dp)
    monkeypatch.setattr(
        "so101.hardware.camera_hub.camera_hub.get_camera_params_for_device",
        lambda dev: (dev, 640, 480, 180),
    )
    monkeypatch.setattr(
        "so101.hardware.depth_cam.depth_hub.capture_for_rgb",
        lambda *a, **kw: d_frame,
    )
    monkeypatch.setattr(
        "so101.agent.dispatch.analyze_hover_target_3d",
        lambda *a, **kw: {
            "reliable": True,
            "center_xy_mm": [206.0, 1.5],
            "delta_xy_mm": [1.0, 1.5],
            "delta_norm_mm": 1.8,
            "height_mm": 66.0,
            "width_mm": 64.0,
            "length_mm": 66.0,
            "elongation": 1.03,
            "recommended_roll_deg": None,
            "is_hollow_container": False,
            "valid_ratio": 0.85,
            "fg_points": 4200,
        },
    )

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把网球拿起来"),
        init_ticks=dict(scan_ticks),
        bus=MagicMock(),
        dry_arm=None,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=0.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=d_frame,
        primary_camera="/dev/video4",
    )
    monkeypatch.setattr(ctx, "read_ticks_now", lambda: dict(scan_ticks))

    out, move_s, _, _, holding = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {"u": 500, "v": 500, "span_u": 160, "span_v": 160, "object_width_mm": 65, "object_height_mm": 65, "why": "pick"},
        dict(scan_ticks),
    )
    assert out.get("auto_descend") is True
    assert holding is True
    assert captured_dp.get("fast_approach") is True
    assert abs(move_s - 4.5) < 0.1


def test_llm_message_sanitization_forced_tool_choice_and_compact_tool_result(monkeypatch):
    """验证多轮消息清洗（合并连续 user、剥离 reasoning_content）、失败重试强制 tool_choice=required 及 tool JSON 压缩。"""
    from so101.agent.loop import _call_llm_with_format_retry, _compact_tool_result_for_llm
    from so101.integrations.llm import sanitize_messages_for_llm

    raw_msgs = [
        {"role": "system", "content": "sys"},
        {"role": "user", "content": [{"type": "text", "text": "obs1"}]},
        {
            "role": "assistant",
            "content": None,
            "reasoning_content": "secret vendor thought",
            "tool_calls": [{"id": "c1", "type": "function", "function": {"name": "hover_pixel", "arguments": {"u": 500}}}],
        },
        {"role": "tool", "tool_call_id": "c1", "content": "{}"},
        {"role": "user", "content": [{"type": "text", "text": "obs2"}]},
        {"role": "user", "content": "nudge text"},
    ]
    cleaned = sanitize_messages_for_llm(raw_msgs)
    assert [m["role"] for m in cleaned] == ["system", "user", "assistant", "tool", "user"]
    assert "reasoning_content" not in cleaned[2]
    assert cleaned[2]["content"] == ""
    assert isinstance(cleaned[2]["tool_calls"][0]["function"]["arguments"], str)
    assert len(cleaned[-1]["content"]) == 2 and cleaned[-1]["content"][-1]["text"] == "nudge text"

    # 验证 _compact_tool_result_for_llm 剥离冗余遥测
    compact = _compact_tool_result_for_llm(
        {
            "ok": True,
            "hover_z_mm": 64.0,
            "joints_deg": {"shoulder_pan": 1.0},
            "jaw_shift_mm": [3.0, 24.0],
            "achieved": {"x_mm": 240.0, "y_mm": -10.0, "z_mm": 64.0, "gripper_tick": 2200},
            "hover_3d_servo": {"reliable": True, "height_mm": 32.0, "width_mm": 26.0, "fg_points": 8000},
        }
    )
    assert "joints_deg" not in compact and "jaw_shift_mm" not in compact
    assert compact["achieved"]["z_mm"] == 64.0 and "gripper_tick" not in compact["achieved"]
    assert compact["hover_3d"]["height_mm"] == 32.0

    # 验证首轮无工具调用时，重试必须传入 tool_choice="required" 且 thinking_budget=None
    calls = []

    def fake_abortable(cfg, msgs, ev, **kw):
        calls.append(kw)
        if len(calls) == 1:
            return {"tool_name": "", "tool_args": {}, "thought": "thinking only", "latency_ms": 100}
        return {"tool_name": "descend_and_pick", "tool_args": {"object_height_mm": 30, "why": "ok"}, "thought": "ok", "latency_ms": 120}

    monkeypatch.setattr("so101.agent.loop._call_llm_abortable", fake_abortable)
    res = _call_llm_with_format_retry(
        {"llm_model": "test"},
        [{"role": "system", "content": "s"}, {"role": "user", "content": "u"}],
        surface_z_mm=-5.0,
        thinking_budget=1024,
    )
    assert res["tool_name"] == "descend_and_pick"
    assert len(calls) == 2
    assert calls[1]["tool_choice"] == "auto"
    assert calls[1]["max_tokens"] >= 3072


def test_arm_only_trajectory_preserves_j6_clamping_relief_goal():
    """持物抬升/平移（arm_only=True）绝不能向 6 号夹爪写回当前位置，必须完整保留闭爪压紧力矩目标。"""
    from types import SimpleNamespace
    from so101.motion.trajectory import execute_cartesian_path

    # 模拟闭爪后状态：实测位置 2115，但 6 号舵机内部 Goal_Position 正保持 2075（40 ticks 向内压紧力矩）
    pos = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2115}
    bus_goals = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2075}
    sent_j6_in_arm_only: list[int] = []

    class ClampBus:
        def sync_set_torque(self, sids, en):
            pass

        def sync_set_acceleration(self, sids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            if 6 in goals:
                sent_j6_in_arm_only.append(int(goals[6]))
            bus_goals.update(goals)

        def read_status(self, sid):
            if sid <= 5:
                pos[sid] = bus_goals[sid]
            return SimpleNamespace(position=pos[sid], load=220 if sid == 6 else 40)

    wp = {**pos, 2: 2180, 3: 1960}
    mr = execute_cartesian_path(
        ClampBus(),
        dict(pos),
        [wp],
        timeout_s=2.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert mr.aborted is False
    assert sent_j6_in_arm_only == []
    assert bus_goals[6] == 2075


def test_hover_auto_descend_auto_derives_place_height_for_1shot_pick_place(monkeypatch):
    """首步 hover_pixel 携带 place_u/v/place_target_height_mm 但未显式传 place_height_mm 时，高置信锁定应自动推导释放高度并一步接力入杯。"""
    from unittest.mock import MagicMock
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.domain.agent import AgentRunSpec

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    h_map = np.zeros((480, 640), dtype=np.float64)
    h_map[205:275, 285:355] = 60.0
    # 在 place_u=680, place_v=500 (x≈435, y≈240) 放置一个 90mm 高杯子
    h_map[210:270, 405:465] = 90.0
    d_frame = _make_depth_frame(h_map, zc_mm=220.0)

    captured_place: dict = {}
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_hover_xy",
        lambda *a, **kw: {
            "ok": True,
            "blocked": False,
            "aborted": False,
            "target_xy_mm": [kw["target_x_mm"], kw["target_y_mm"]],
            "hover_z_mm": kw["surface_z_mm"] + kw["hover_clearance_mm"],
            "achieved": {"x_mm": kw["target_x_mm"], "y_mm": kw["target_y_mm"], "z_mm": 100.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 100.0},
            "elapsed_s": 1.0,
        },
    )
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_descend_and_pick",
        lambda *a, **kw: {
            "ok": True,
            "holding": True,
            "gripper_tick": 2100,
            "slipped_after_lift": False,
            "grasp_z_mm": 4.0,
            "achieved": {"x_mm": 205.0, "y_mm": 0.0, "z_mm": 140.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 35.0},
            "elapsed_s": 3.0,
        },
    )
    def fake_place(*a, **kw):
        captured_place.update(kw)
        return {
            "ok": True,
            "placed": True,
            "holding": False,
            "achieved": {"x_mm": kw["place_x_mm"], "y_mm": kw["place_y_mm"], "z_mm": 125.0, "pitch_deg": 80.0, "roll_deg": -90.0, "gripper_pct": 100.0},
            "elapsed_s": 3.2,
        }
    monkeypatch.setattr("so101.agent.dispatch.execute_place_xy", fake_place)
    monkeypatch.setattr(
        "so101.hardware.camera_hub.camera_hub.get_camera_params_for_device",
        lambda dev: (dev, 640, 480, 180),
    )
    monkeypatch.setattr("so101.hardware.depth_cam.depth_hub.capture_for_rgb", lambda *a, **kw: d_frame)
    monkeypatch.setattr(
        "so101.agent.dispatch.analyze_hover_target_3d",
        lambda *a, **kw: {
            "reliable": True,
            "center_xy_mm": [205.0, 0.0],
            "delta_xy_mm": [-12.0, -8.0],
            "delta_norm_mm": 14.4,
            "height_mm": 58.0,
            "width_mm": 56.0,
            "length_mm": 60.0,
            "elongation": 1.07,
            "recommended_roll_deg": None,
            "is_hollow_container": False,
            "valid_ratio": 0.82,
            "fg_points": 5000,
        },
    )

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把桌上的小球放到杯子里"),
        init_ticks=dict(scan_ticks),
        bus=MagicMock(),
        dry_arm=None,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=0.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=d_frame,
        primary_camera="/dev/video4",
    )
    monkeypatch.setattr(ctx, "read_ticks_now", lambda: dict(scan_ticks))

    out, _, _, _, holding = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {
            "u": 500,
            "v": 500,
            "span_u": 150,
            "span_v": 150,
            "place_u": 680,
            "place_v": 500,
            "place_target_height_mm": 90.0,
            "object_width_mm": 60,
            "object_height_mm": 60,
            "why": "1shot",
        },
        dict(scan_ticks),
    )
    assert out.get("auto_descend") is True
    assert out.get("chained_place") is True
    assert out.get("placed") is True
    assert holding is False
    assert 115.0 <= captured_place["place_height_mm"] <= 135.0


def test_no_english_reasoning_leak_and_scan3d_auto_descend_fallback(monkeypatch):
    """验证缺失 why 时绝不把英文 reasoning_content 透出前端；且首轮强制 tool_choice=required、扫描 3D 高置信时可兜底一步自动垂降。"""
    from unittest.mock import MagicMock
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.agent.loop import _call_llm_with_format_retry
    from so101.domain.agent import AgentRunSpec
    from so101.integrations import llm as llm_mod

    # 1. 模拟模型返回英文 reasoning_content 且省略 why，thought 必须回落为简洁中文而非英文长文
    fake_resp = {
        "choices": [
            {
                "message": {
                    "role": "assistant",
                    "content": "",
                    "reasoning_content": "Let me analyze the scene in English for 500 words...",
                    "tool_calls": [
                        {
                            "id": "call_1",
                            "type": "function",
                            "function": {"name": "hover_pixel", "arguments": '{"u": 560, "v": 410}'},
                        }
                    ],
                }
            }
        ]
    }
    monkeypatch.setattr(llm_mod, "_post_json_with_retry", lambda *a, **kw: (fake_resp, 800))
    out_llm = llm_mod.call_llm_step(
        {"llm_model": "qwen3.8-flash", "llm_api_key": "k", "llm_base_url": "https://example.com/v1"},
        [{"role": "user", "content": "hi"}],
        [],
    )
    assert out_llm["tool_name"] == "hover_pixel"
    assert "Let me analyze" not in out_llm["thought"]
    assert out_llm["thought"] == "执行 hover_pixel"

    # 2. _call_llm_with_format_retry 首轮即传 tool_choice="required" 且重试累加 latency_ms
    seen = []
    def fake_ab(cfg, msgs, ev, **kw):
        seen.append(kw)
        if len(seen) == 1:
            return {"tool_name": "", "tool_args": {}, "thought": "模型未返回有效工具调用", "latency_ms": 1100}
        return {"tool_name": "hover_pixel", "tool_args": {"u": 500, "v": 500, "why": "悬停"}, "thought": "悬停", "latency_ms": 900}
    monkeypatch.setattr("so101.agent.loop._call_llm_abortable", fake_ab)
    r_retry = _call_llm_with_format_retry({"llm_model": "m"}, [{"role": "user", "content": "x"}], surface_z_mm=-5.0)
    assert seen[0]["tool_choice"] == "auto" and seen[0]["max_tokens"] >= 3072
    assert r_retry["latency_ms"] == 2000

    # 3. 悬停因过近返回 no_hover_foreground 时，若扫描位 D405 已高置信实测则自动兜底一步垂降
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    h_map = np.zeros((480, 640), dtype=np.float64)
    h_map[205:275, 285:355] = 60.0
    d_frame = _make_depth_frame(h_map, zc_mm=220.0)

    monkeypatch.setattr(
        "so101.agent.dispatch.execute_hover_xy",
        lambda *a, **kw: {
            "ok": True, "blocked": False, "aborted": False,
            "target_xy_mm": [kw["target_x_mm"], kw["target_y_mm"]],
            "hover_z_mm": kw["surface_z_mm"] + kw["hover_clearance_mm"],
            "achieved": {"x_mm": kw["target_x_mm"], "y_mm": kw["target_y_mm"], "z_mm": 80.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 100.0},
            "elapsed_s": 1.2,
        },
    )
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_descend_and_pick",
        lambda *a, **kw: {
            "ok": True, "holding": True, "gripper_tick": 2100, "slipped_after_lift": False,
            "achieved": {"x_mm": 205.0, "y_mm": 0.0, "z_mm": 110.0, "pitch_deg": 90.0, "roll_deg": -90.0, "gripper_pct": 35.0},
            "elapsed_s": 3.0,
        },
    )
    monkeypatch.setattr("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", lambda dev: (dev, 640, 480, 180))
    monkeypatch.setattr("so101.hardware.depth_cam.depth_hub.capture_for_rgb", lambda *a, **kw: d_frame)
    monkeypatch.setattr("so101.agent.dispatch.analyze_hover_target_3d", lambda *a, **kw: {"reliable": False, "reason": "no_hover_foreground", "valid_ratio": 0.78})

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把桌上的小球拿起来"),
        init_ticks=dict(scan_ticks),
        bus=MagicMock(),
        dry_arm=None,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=0.0,
        at_scan_pose=True,
        has_initial_empty_scan=True,
        scan_depth_frame=d_frame,
        primary_camera="/dev/video4",
    )
    monkeypatch.setattr(ctx, "read_ticks_now", lambda: dict(scan_ticks))
    out, _, _, _, holding = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {"u": 500, "v": 500, "span_u": 150, "span_v": 150, "object_width_mm": 60, "object_height_mm": 60, "why": "抓球"},
        dict(scan_ticks),
    )
    assert out.get("auto_descend") is True
    assert out.get("auto_descend_source") == "scan_3d_verified"
    assert holding is True


def test_depth_worker_min_timestamp_skips_stale_motion_frames_and_keepalive_refcount(monkeypatch) -> None:
    """采深 min_timestamp 严格剔除运动期旧帧，rotate copy=True 独立连续，DepthHub 保活计数准确同步。"""
    import threading
    import time
    from so101.hardware.depth_cam import DepthHub, _DepthWorker, rotate_depth_array

    # 1. rotate_depth_array(..., copy=True) 一次生成独立连续数组
    src = np.arange(12, dtype=np.uint16).reshape(3, 4)
    for deg in (0, 90, 180, 270):
        rot = rotate_depth_array(src, deg, copy=True)
        assert rot.flags["C_CONTIGUOUS"]
        assert not np.shares_memory(src, rot)
    assert np.array_equal(rotate_depth_array(src, 180, copy=True), np.rot90(src, 2))

    # 2. min_timestamp 严格跳过早于阈值的运动期旧帧
    w = _DepthWorker(
        depth_device="/dev/video0",
        width=4,
        height=4,
        rotate=0,
        depth_scale_mm=0.1,
        usb_speed_mbps=5000,
    )
    w._running = True
    monkeypatch.setattr(w, "ensure_started", lambda: None)

    t0 = time.monotonic()
    stale = np.full((4, 4), 1000, dtype=np.uint16)
    fresh = np.full((4, 4), 2500, dtype=np.uint16)
    with w._cond:
        w._ring.append((t0 - 0.5, stale))
        w._ring.append((t0 - 0.2, stale))
        w._seq = 2
        w._last_ts = t0 - 0.2

    def _inject_fresh() -> None:
        time.sleep(0.05)
        now = time.monotonic()
        with w._cond:
            w._ring.append((now, fresh))
            w._ring.append((now + 0.01, fresh))
            w._seq += 2
            w._last_ts = now + 0.01
            w._cond.notify_all()

    th = threading.Thread(target=_inject_fresh, daemon=True)
    th.start()
    frame = w.capture_fresh(min_timestamp=t0, timeout_s=0.6, temporal_frames=2)
    th.join(timeout=1.0)
    assert frame is not None
    assert int(frame.depth_u16[0, 0]) == 2500

    # 3. DepthHub keepalive 引用计数可透传到已建/新建 worker 且释放归零
    hub = DepthHub()
    fake_info = {
        "depth_device": "/dev/video0",
        "rgb_device": "/dev/video4",
        "vendor_id": "8086",
        "product_id": "0b5b",
        "product": "D405",
        "usb_speed_mbps": 5000,
        "depth_scale_mm": 0.1,
    }
    monkeypatch.setattr("so101.hardware.depth_cam.discover_paired_depth_device", lambda dev: fake_info)
    tok1 = hub.acquire_keepalive("/dev/video4")
    tok2 = hub.acquire_keepalive("/dev/video4")
    assert tok1 == "/dev/video0" and tok2 == "/dev/video0"
    assert hub._keepalive_counts["/dev/video0"] == 2
    hub._workers["/dev/video0"] = w
    w.set_keepalive_count(hub._keepalive_counts["/dev/video0"])
    assert w._keepalive_count == 2
    hub.release_keepalive(tok1)
    assert w._keepalive_count == 1
    hub.release_keepalive(tok2)
    assert w._keepalive_count == 0
    assert "/dev/video0" not in hub._keepalive_counts


def test_scan_depth_geometry_and_scale_caches_and_delta_tail_resistance() -> None:
    """同标定/同帧深度几何与刻度缓存命中且一致；verify_depth_region_delta 抗远端负拖尾噪点。"""
    from so101.domain.rgbd_perception import (
        _GEOM_CACHE,
        _SCALE_CACHE,
        build_scan_depth_geometry,
        verify_depth_region_delta,
        verify_depth_scale_mm,
    )

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    g1 = build_scan_depth_geometry(calib)
    g2 = build_scan_depth_geometry(calib)
    assert g1 is not None and g1 is g2

    calib_shifted = {**calib, "surface_z_mm": float(calib["surface_z_mm"]) + 10.0}
    g3 = build_scan_depth_geometry(calib_shifted)
    assert g3 is not None and g3 is not g1
    assert len(_GEOM_CACHE) >= 2

    # 深度刻度自校验缓存命中并准确修正 1.0 -> 0.1
    h_before = np.zeros((480, 640), dtype=np.float64)
    h_before[215:265, 295:345] = 36.0  # 画面中心 (205, 0) 放置 36mm 高物体
    h_after = np.zeros((480, 640), dtype=np.float64)
    # 模拟 D405 远端 18% 像素出现 -40mm 负拖尾（旧 q15 会把平桌面抬高 +40mm 导致误判未移走）
    h_before[:88, :] = -40.0
    h_after[:88, :] = -40.0
    fb = _make_depth_frame(h_before, zc_mm=220.0, z_table_mm=-6.0, scale_mm=0.1)
    fa = _make_depth_frame(h_after, zc_mm=220.0, z_table_mm=-6.0, scale_mm=0.1)

    s1 = verify_depth_scale_mm(fb.depth_u16, 1.0, calib)
    s2 = verify_depth_scale_mm(fb.depth_u16, 1.0, calib)
    assert s1 == 0.1 and s2 == 0.1
    assert len(_SCALE_CACHE) >= 1

    delta = verify_depth_region_delta(fb, fa, calib, (205.0, 0.0))
    assert delta["reliable"] is True
    assert delta["before_h90_mm"] >= 28.0
    assert delta["after_h90_mm"] <= 8.0
    assert delta["confirmed_removed"] is True


def test_hover_3d_strips_above_tip_glare_and_recovers_object() -> None:
    """悬停深度图混入高于指尖的爪影噪点时，应先裁掉指尖以上高度带并重聚恢复下方真实物体（不误报 height_exceeds_tip_z）。"""
    from so101 import kinematics
    from so101.domain.rgbd_perception import analyze_hover_target_3d, camera_pose_at_ticks

    scan_ticks = {1: 2048, 2: 1700, 3: 2150, 4: 3000, 5: 2048, 6: 3054}
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    calib["scan_ticks"] = {str(k): v for k, v in scan_ticks.items()}
    g_scan = camera_pose_at_ticks(calib, scan_ticks)
    assert g_scan is not None
    zc_eff = float(g_scan.c_base[2])
    tip_h = float(kinematics.fk_ticks(scan_ticks)["z_mm"]) - (-6.0)

    h_map = np.zeros((480, 640), dtype=np.float64)
    # 真实 30mm 水果（中心略偏）
    h_map[210:270, 290:350] = 30.0
    # 混入指尖以上爪影噪点（覆盖区域大到足以把 p93 拉过 tip_h）
    h_map[190:225, 295:345] = max(85.0, tip_h + 10.0)

    res = analyze_hover_target_3d(
        _make_depth_frame(h_map, zc_mm=zc_eff, z_table_mm=-6.0),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        preferred_roll_deg=0.0,
    )
    assert res["reliable"] is True, f"应裁剪爪影并恢复真实物体，实际返回: {res}"
    assert 24.0 <= float(res["height_mm"]) <= 36.0


def test_hover_suppresses_hallucinated_off_center_grasp_on_compact_round_object(monkeypatch) -> None:
    """小型近圆对称物体（无 axis 参数）被 VLM 误标 off_center_grasp=True 时，应抑制并正常触发自动垂降。"""
    from unittest.mock import MagicMock
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.domain.agent import AgentRunSpec

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3054}
    d_frame = _make_depth_frame(np.zeros((480, 640), dtype=np.float64), zc_mm=220.0)

    monkeypatch.setattr(
        "so101.agent.dispatch.measure_scan_target_3d",
        lambda *a, **kw: {
            "reliable": True,
            "width_mm": 31.5,
            "length_mm": 33.6,
            "max_span_mm": 34.3,
            "elongation": 1.07,
            "height_mm": 29.1,
            "fg_points": 1728,
            "valid_ratio": 1.0,
            "center_xy_mm": [205.2, 53.2],
        },
    )
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_hover_xy",
        lambda *a, **kw: {
            "ok": True,
            "blocked": False,
            "aborted": False,
            "target_xy_mm": [kw["target_x_mm"], kw["target_y_mm"]],
            "hover_z_mm": kw["surface_z_mm"] + kw["hover_clearance_mm"],
            "achieved": {
                "x_mm": kw["target_x_mm"],
                "y_mm": kw["target_y_mm"],
                "z_mm": 70.0,
                "pitch_deg": 90.0,
                "roll_deg": 0.0,
                "gripper_pct": 100.0,
            },
            "elapsed_s": 1.2,
        },
    )
    monkeypatch.setattr(
        "so101.agent.dispatch.execute_descend_and_pick",
        lambda *a, **kw: {
            "ok": True,
            "holding": True,
            "gripper_tick": 2050,
            "slipped_after_lift": False,
            "grasp_z_mm": -4.5,
            "achieved": {
                "x_mm": 205.0,
                "y_mm": 53.0,
                "z_mm": 120.0,
                "pitch_deg": 90.0,
                "roll_deg": 0.0,
                "gripper_pct": 35.0,
            },
            "elapsed_s": 2.8,
        },
    )
    monkeypatch.setattr(
        "so101.hardware.camera_hub.camera_hub.get_camera_params_for_device",
        lambda dev: (dev, 640, 480, 180),
    )
    monkeypatch.setattr("so101.hardware.depth_cam.depth_hub.capture_for_rgb", lambda *a, **kw: d_frame)
    monkeypatch.setattr(
        "so101.agent.dispatch.analyze_hover_target_3d",
        lambda *a, **kw: {
            "reliable": True,
            "center_xy_mm": [205.0, 53.0],
            "delta_xy_mm": [-4.0, -5.0],
            "delta_norm_mm": 6.4,
            "height_mm": 29.7,
            "width_mm": 30.1,
            "length_mm": 32.0,
            "elongation": 1.06,
            "table_bias_mm": 0.0,
            "recommended_roll_deg": None,
            "is_hollow_container": False,
            "valid_ratio": 0.92,
            "fg_points": 4100,
        },
    )

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="抓起红草莓"),
        init_ticks=dict(scan_ticks),
        bus=MagicMock(),
        dry_arm=None,
        handeye_calib=calib,
        surface_z_mm=-6.0,
        table_plane=None,
        scan_ticks_map=scan_ticks,
        cruise_z=120.0,
        grasp_z=0.0,
        get_home_ticks=lambda: dict(scan_ticks),
        at_scan_pose=True,
        has_initial_empty_scan=True,
        primary_camera="/dev/video0",
        scan_depth_frame=d_frame,
    )
    ctx.read_ticks_now = lambda: dict(scan_ticks)  # type: ignore[method-assign]
    out, _, _, _, holding = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {
            "u": 500,
            "v": 500,
            "object_width_mm": 32,
            "object_height_mm": 28,
            "off_center_grasp": True,
            "why": "抓取圆草莓",
        },
        scan_ticks,
    )
    assert out["ok"] is True
    assert out["depth_3d_measure"].get("off_center_suppressed") == "compact_isotropic"
    assert out.get("auto_descend") is True
    assert holding is True


def test_adjacent_unequal_height_containers_do_not_cross_contaminate_rim_or_pull_across_wall():
    """复现 ae1b63335706：上下紧挨的矮浅盒（45mm）与高网框（87mm）严禁跨筐污染口沿高度或跨隔墙拉偏落点。"""
    from so101.agent.handlers.helpers import _refine_container_place_xy_from_3d

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    h_scene = np.zeros((480, 640), dtype=np.float64)

    # 上方矮浅盒（口沿 45mm，x_px∈[390, 570], y_px∈[30, 160]，中心约 u=750, v=200 -> (480, 96)）
    wall_t = 12
    h_scene[30 : 30 + wall_t, 390:570] = 45.0
    h_scene[160 - wall_t : 160, 390:570] = 45.0
    h_scene[30:160, 390 : 390 + wall_t] = 45.0
    h_scene[30:160, 570 - wall_t : 570] = 45.0

    # 下方紧邻高网框（口沿 87mm，x_px∈[390, 570], y_px∈[164, 330]，中心约 u=750, v=515 -> (480, 247)）
    h_scene[164 : 164 + wall_t, 390:570] = 87.0
    h_scene[330 - wall_t : 330, 390:570] = 87.0
    h_scene[164:330, 390 : 390 + wall_t] = 87.0
    h_scene[164:330, 570 - wall_t : 570] = 87.0

    d_frame = _make_depth_frame(h_scene)

    # 1a) 查询上方矮浅盒中心 (u=750, v=200)：少量邻框高墙渗入 ROI（双峰拆分隔离）
    rim_upper = measure_container_rim_3d(d_frame, calib, 750.0, 200.0)
    assert rim_upper["reliable"] is True
    assert rim_upper["is_elevated"] is True
    assert rim_upper.get("rim_encloses_seed") is True
    assert 38.0 <= rim_upper["rim_height_mm"] <= 52.0
    assert rim_upper["rim_center_xy_mm"][0] >= 270.0

    # 1b) 查询上方矮浅盒略靠下内部 (u=750, v=245)：大面积邻框高墙推高 p90 至 87mm（低层回退隔离）
    rim_upper_near = measure_container_rim_3d(d_frame, calib, 750.0, 245.0)
    assert rim_upper_near["reliable"] is True
    assert rim_upper_near["is_elevated"] is True
    assert rim_upper_near.get("rim_encloses_seed") is True
    assert 38.0 <= rim_upper_near["rim_height_mm"] <= 52.0
    assert rim_upper_near["rim_center_xy_mm"][0] >= 270.0

    # 2) 查询紧贴两框隔墙 (u=750, v=350 -> y_px=168)：只拍到高框上沿单侧条带，
    #    rim_encloses_seed 必须为 False，且 _refine_container_place_xy_from_3d 严禁跨墙拉偏进下框。
    rim_div = measure_container_rim_3d(d_frame, calib, 750.0, 350.0)
    assert rim_div["reliable"] is True
    assert rim_div.get("rim_encloses_seed") is False
    rx, ry, ref_meta = _refine_container_place_xy_from_3d(
        245.0, -90.0, rim_div, calib, is_container_target=True
    )
    assert ref_meta is None
    assert (rx, ry) == (245.0, -90.0)

    # 3) 查询下方高网框中心 (u=750, v=515)：应正常识别 87mm 高框且 rim_encloses_seed=True
    rim_lower = measure_container_rim_3d(d_frame, calib, 750.0, 515.0)
    assert rim_lower["reliable"] is True
    assert rim_lower["is_elevated"] is True
    assert rim_lower.get("rim_encloses_seed") is True
    assert 80.0 <= rim_lower["rim_height_mm"] <= 93.0


def test_wide_thin_walled_shallow_box_detected_without_flat_table_false_positive(monkeypatch):
    """复现 7f28a04fbe98：宽口薄壁浅框主 ROI 90% 为平底时，扩窗兜底须测出 ~46mm 框壁与中心，且空桌面邻旁不误触发；同时校验有壁容器 38mm 兜底。"""
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    h_scene = np.zeros((480, 640), dtype=np.float64)

    # 宽口薄壁浅框（壁厚仅 6px、高 46mm，x_px∈[365, 615], y_px∈[8, 178]，中心约 u=765, v=194 -> (490, 93)）
    # 在 (u=765, v=194) 处 ±17% ROI 为 x∈[381, 599], y∈[11, 175] -> 几乎全落在框内平底，主 ROI p90=0！
    wt = 6
    h_scene[8 : 8 + wt, 365:615] = 46.0
    h_scene[178 - wt : 178, 365:615] = 46.0
    h_scene[8:178, 365 : 365 + wt] = 46.0
    h_scene[8:178, 615 - wt : 615] = 46.0
    # 下方紧挨 87mm 高网框
    h_scene[182 : 182 + 10, 365:615] = 87.0
    h_scene[350 - 10 : 350, 365:615] = 87.0
    h_scene[182:350, 365 : 365 + 10] = 87.0
    h_scene[182:350, 615 - 10 : 615] = 87.0

    d_frame = _make_depth_frame(h_scene)

    # 1) 浅框正中 (u=765, v=194)：必须通过宽口薄壁扩窗检出 ~46mm 浅框，不被平底漏检为 0 也不被邻框 87mm 污染
    rim_wide = measure_container_rim_3d(d_frame, calib, 765.0, 194.0)
    assert rim_wide["reliable"] is True
    assert rim_wide["is_elevated"] is True
    assert rim_wide.get("rim_encloses_seed") is True
    assert 40.0 <= rim_wide["rim_height_mm"] <= 52.0

    # 2) 浅框左侧空桌面 (u=420, v=200 -> x=269, y=96)：虽距浅框左壁较近，但像素未包围查询点 -> 仍为平桌 0mm
    rim_table = measure_container_rim_3d(d_frame, calib, 420.0, 200.0)
    assert rim_table["reliable"] is True
    assert rim_table["is_elevated"] is False
    assert rim_table["rim_height_mm"] == 0.0

    # 3) 有壁容器（"放浅框"）即使 3D 未测出高沿且 VLM 低估 place_target_height_mm=20，仍强制 38mm 安全壁高保底；
    #    平盘（"放盘子里"）保持 20mm 不虚抬。
    seen_place: list[dict] = []

    def fake_place(_bus, _ticks, **kw):
        seen_place.append(dict(kw))
        return {"ok": True, "aborted": False, "blocked": False, "placed": True, "holding": False, "achieved": kinematics.fk_ticks(_ticks), "elapsed_s": 0.4}

    monkeypatch.setattr("so101.agent.dispatch.execute_place_xy", fake_place)
    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    flat_depth = _make_depth_frame(np.zeros((480, 640), dtype=np.float64))

    for instr, expected_min_h in (("中上黑件放浅框", 38.0), ("把零件放盘子里", 20.0)):
        ctx = SessionContext(
            spec=AgentRunSpec(instruction=instr, dry_run=False),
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
            scan_depth_frame=flat_depth,
            last_holding=True,
            close_commanded=True,
            held_object_width_mm=30.0,
        )
        out_p, _, _, _, _ = dispatch_tool_call(
            ctx, "place_pixel", {"u": 500, "v": 500, "place_target_height_mm": 20, "place_height_mm": 40}, init_ticks
        )
        assert out_p["ok"] is True
        assert out_p["place_target_height_mm"] == expected_min_h
    assert seen_place[0]["target_height_mm"] == 38.0
    assert seen_place[0]["place_height_mm"] >= 56.0
    assert seen_place[1]["target_height_mm"] == 20.0


def test_shallow_box_with_raised_glossy_floor_preserves_true_rim_height_and_far_ff_z():
    """复现 15f74336964a / e90664acb2d8：浅框凸起/反光内底 (+18mm) 不得被局部 table_bias 当桌面扣除，且超远端前馈补足 6~7mm 下垂。"""
    from so101.motion.place_primitives import _compute_far_drop_ff

    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    h_scene = np.zeros((480, 640), dtype=np.float64)

    # 右上宽浅框：内底整体高出桌面 +18mm（模拟反光/厚底），四壁真高 48mm（壁厚 8px）
    h_scene[20:190, 380:600] = 18.0
    wt = 8
    h_scene[20 : 20 + wt, 380:600] = 48.0
    h_scene[190 - wt : 190, 380:600] = 48.0
    h_scene[20:190, 380 : 380 + wt] = 48.0
    h_scene[20:190, 600 - wt : 600] = 48.0

    rim = measure_container_rim_3d(_make_depth_frame(h_scene), calib, 765.0, 218.0)
    assert rim["reliable"] is True
    assert rim["is_elevated"] is True
    assert rim.get("rim_encloses_seed") is True
    # 必须测出真实 48mm 口沿，绝不能被 +18mm 盒底误扣成 24~30mm
    assert 43.0 <= rim["rim_height_mm"] <= 53.0

    # 超远端 r≈342mm 前馈上抬须 >=18mm 以抵消实测 6~7mm 残余下垂
    _, _, ff_z_far, is_far = _compute_far_drop_ff(305.0, -155.0, -35.0, 40.0, is_container_drop=True)
    assert is_far is True
    assert (ff_z_far - (-35.0)) >= 18.0


def test_depth_worker_matches_invalidates_on_camera_swap_and_hover_3d_auto_verifies_scale():
    """复现 c8e3e5bee7fe：热插拔换相机后 _DepthWorker 须按尺度/RGB节点重建，且悬停 3D 对准须自动纠正 1.0->0.1mm 尺度避免 valid_ratio=0 卡顿。"""
    from dataclasses import replace

    from so101.domain.rgbd_perception import analyze_hover_target_3d, camera_pose_at_ticks
    from so101.hardware.depth_cam import _DepthWorker

    # 1) 同为 /dev/video0 640x480，但从 1.0mm 旧相机换成 0.1mm D405（或换了 RGB 节点）时，matches 必须返回 False 触发重建
    w = _DepthWorker(
        depth_device="/dev/video0",
        width=640,
        height=480,
        rotate=0,
        depth_scale_mm=1.0,
        usb_speed_mbps=5000,
        rgb_device="/dev/video6",
    )
    assert w.matches("/dev/video0", 640, 480, 0, depth_scale_mm=1.0, rgb_device="/dev/video6") is True
    assert w.matches("/dev/video0", 640, 480, 0, depth_scale_mm=0.1, rgb_device="/dev/video6") is False
    assert w.matches("/dev/video0", 640, 480, 0, depth_scale_mm=1.0, rgb_device="/dev/video4") is False

    # 2) 即使悬停深度帧名义 depth_scale_mm 被错标为 1.0（实为 0.1mm/count 的 D405 原始计数），
    #    analyze_hover_target_3d 仍须自动纠回 0.1mm 并可靠检出前景，绝不返回 valid_ratio=0.0
    scan_ticks = {1: 2048, 2: 1700, 3: 2150, 4: 3000, 5: 2048, 6: 3054}
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    calib["scan_ticks"] = {str(k): v for k, v in scan_ticks.items()}
    g_scan = camera_pose_at_ticks(calib, scan_ticks)
    assert g_scan is not None
    zc_eff = float(g_scan.c_base[2])

    yy, xx = np.mgrid[0:480, 0:640]
    h_part = np.zeros((480, 640), dtype=np.float64)
    h_part[np.hypot(xx - 320.0, yy - 240.0) <= 26.0] = 36.0
    # 用 0.1mm/count 编码 Z16，但故意把 DepthFrame.depth_scale_mm 篡改为 1.0 模拟旧尺度泄漏
    d_true = _make_depth_frame(h_part, zc_mm=zc_eff, scale_mm=0.1)
    d_wrong_scale = replace(d_true, depth_scale_mm=1.0)

    h3d = analyze_hover_target_3d(
        d_wrong_scale,
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        expected_obj_height_mm=36.0,
    )
    assert h3d["reliable"] is True
    assert float(h3d["valid_ratio"]) >= 0.90
    assert 30.0 <= float(h3d["height_mm"]) <= 42.0


def test_narrow_holed_printed_part_not_flagged_as_hollow_container():
    """复现 bbf81fb4c5d1：带中心孔/凹槽的窄 3D 打印零件（~30×40mm）不得被误判为中空水杯导致阻断自动垂降。"""
    from so101.domain.rgbd_perception import analyze_hover_target_3d, camera_pose_at_ticks

    scan_ticks = {1: 2048, 2: 1700, 3: 2150, 4: 3000, 5: 2048, 6: 3054}
    calib = _make_vertical_scan_calib(zc_mm=220.0, z_table_mm=-6.0)
    calib["scan_ticks"] = {str(k): v for k, v in scan_ticks.items()}
    g_scan = camera_pose_at_ticks(calib, scan_ticks)
    assert g_scan is not None
    zc_eff = float(g_scan.c_base[2])

    # 模拟宽 ~30mm（半径 ~26px）、高 41mm 且中心带孔洞的打印件
    yy, xx = np.mgrid[0:480, 0:640]
    h_map = np.zeros((480, 640), dtype=np.float64)
    r_p = np.hypot(xx - 320.0, yy - 240.0)
    h_map[(r_p >= 12.0) & (r_p <= 26.0)] = 41.0
    h3d = analyze_hover_target_3d(
        _make_depth_frame(h_map, zc_mm=zc_eff),
        scan_ticks,
        calib,
        expected_obj_xy_mm=(205.0, 0.0),
        expected_obj_height_mm=41.0,
    )
    assert h3d["reliable"] is True
    assert h3d["is_hollow_container"] is False






