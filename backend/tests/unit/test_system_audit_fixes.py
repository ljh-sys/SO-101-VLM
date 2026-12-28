"""系统全面巡检修复项单元测试：几何闭环、远端投放、COS 重试与备份、精读容错与空串口跳过。"""
from __future__ import annotations

import json
import math
import pickle
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from botocore.exceptions import EndpointConnectionError

from so101 import kinematics
from so101.agent.crop_refiner import _extract_refine_uv
from so101.agent.handlers.helpers import _resolve_auto_grasp_roll
from so101.dataset.recorder import DatasetCollector
from so101.dataset.schema import RecordedFrame
from so101.dataset.store import DatasetStore
from so101.domain.pose import MotionResult
from so101.hardware.runtime import ArmRuntime
from so101.motion import calibrated_pick as cp
from so101.storage.client import S3ObjectStorage


def test_near_square_part_does_not_auto_rotate_but_elongated_does() -> None:
    ctx = SimpleNamespace(handeye_calib={"calibrated": True, "record_roll_deg": 0.0})
    curr_ticks = {1: 2048, 2: 1569, 3: 2268, 4: 3121, 5: 2048, 6: 1147}

    # 近方形 3D 打印件（el=1.06），即使对角线差 > 8mm 也不得乱转腕 ±89°
    scan_square = {
        "reliable": True,
        "width_mm": 43.5,
        "length_mm": 46.2,
        "max_span_mm": 61.5,
        "span_saving_mm": 18.0,
        "elongation": 1.06,
        "major_axis_xy": [0.05, 0.999],
        "fg_points": 4500,
    }
    roll_sq, meta_sq = _resolve_auto_grasp_roll(
        ctx,
        {"u": 410, "v": 270},
        target_x_mm=240.0,
        target_y_mm=10.0,
        target_z_mm=-30.0,
        center_height_mm=15.0,
        curr_ticks=curr_ticks,
        object_width_mm=43.5,
        grasp_z_mm=-95.0,
        scan_3d_meta=scan_square,
    )
    assert roll_sq == 0.0
    assert meta_sq is None

    # 真正长条/异形物（el=1.24, sl-sw=10.8mm）仍正常转腕对准短边
    scan_rect = {
        "reliable": True,
        "width_mm": 44.7,
        "length_mm": 55.5,
        "max_span_mm": 65.5,
        "span_saving_mm": 20.8,
        "elongation": 1.24,
        "major_axis_xy": [0.1, 0.995],
        "fg_points": 4165,
    }
    roll_rc, meta_rc = _resolve_auto_grasp_roll(
        ctx,
        {"u": 270, "v": 450},
        target_x_mm=204.0,
        target_y_mm=83.5,
        target_z_mm=-30.0,
        center_height_mm=15.0,
        curr_ticks=curr_ticks,
        object_width_mm=44.7,
        grasp_z_mm=-95.0,
        scan_3d_meta=scan_rect,
    )
    assert meta_rc is not None and meta_rc["source"] == "scan_3d_obb"
    assert meta_rc["rotated"] is True
    assert abs(roll_rc) > 12.0


def test_descend_and_pick_pulls_far_fixed_gap_inward_and_far_droop_z() -> None:
    obj_center = (255.0, -18.0)
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(255.0, 26.0, -10.0, preferred_pitch_deg=90.0, roll_deg=0.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    # roll=0 时张合轴 +e_x ≈ -Y；把固定爪外缘放在距指尖 y=26 约 26mm 的 y=0 处，验证主动拉近闭环
    jaw_edges = ((255.0, 0.0), (255.0, -36.0))
    linear_calls: list[dict[str, float]] = []

    def _fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        linear_calls.append({"tx": round(float(tx), 1), "ty": round(float(ty), 1), "tz": round(float(tz), 1)})
        sol, _, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
        )
        nxt = dict(ticks)
        if sol:
            nxt.update(sol)
        return nxt, 0.2, False, False, 0.0

    def _fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.2, blocked=False, aborted=False)

    with (
        patch.object(cp.motion, "execute_cartesian_path", side_effect=_fake_path),
        patch.object(cp, "_move_cartesian_linear", side_effect=_fake_linear),
        patch.object(cp.motion, "read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
        patch.object(
            cp.motion,
            "execute_gripper",
            return_value={"elapsed_s": 0.1, "aborted": False, "holding": False, "gripper_tick": 1450, "load": 40},
        ),
        patch.object(cp.time, "sleep", return_value=None),
    ):
        res = cp.execute_descend_and_pick(
            object(),  # type: ignore[arg-type]
            hover_ticks,
            surface_z_mm=-100.0,
            object_height_mm=30.0,
            object_width_mm=36.0,
            roll_deg=0.0,
            target_xy_mm=(255.0, 26.0),
            object_center_xy_mm=obj_center,
            object_jaw_edges_xy_mm=jaw_edges,
            fast_approach=True,
        )

    assert float(res.get("fixed_gap_pull_mm", 0.0)) > 0.0
    # 远端非扁矮物（r≈256.3mm）应叠加 reach_droop_z≈0.66mm 预抬补偿（> -100 + 2.25 = -97.75）
    assert float(res["grasp_z_mm"]) > -97.5


def test_place_xy_enables_gravity_trim_only_for_far_containers() -> None:
    """容器投放（近端与远端）均融合越障+垂降并关闭重力积分防到位后二次蹭动；远端（r>255mm）改由前馈补偿直接落位。"""
    sol_s, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 20.0, 120.0, preferred_pitch_deg=82.0, roll_deg=0.0)
    assert sol_s is not None
    start_ticks = {**sol_s, 6: 1650}

    def _run_place(px: float, py: float) -> tuple[dict[str, object], list[dict[str, object]], list[dict[str, object]]]:
        path_calls: list[dict[str, object]] = []
        linear_calls: list[dict[str, object]] = []

        def _fake_path(bus, ticks, wps, **kw):
            last = dict(wps[-1])
            pose = kinematics.fk_ticks(last)
            path_calls.append({
                "n_wps": len(wps),
                "trim": bool(kw.get("enable_gravity_trim", True)),
                "settle": float(kw.get("settle_after_s", 0.14)),
                "blend": kw.get("blend_ticks"),
                "end_pose": pose,
            })
            return MotionResult(achieved_ticks=last, achieved_pose=pose, elapsed_s=0.3, blocked=False, aborted=False)

        def _fake_linear(bus, ticks, *, tx, ty, tz, **kw):
            linear_calls.append({"trim": bool(kw.get("enable_gravity_trim", True)), "settle": float(kw.get("settle_after_s", 0.14))})
            sol, _, _ = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
            )
            nxt = dict(ticks)
            if sol:
                nxt.update(sol)
            return nxt, 0.2, False, False, 0.0

        with (
            patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=_fake_linear),
            patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path),
            patch(
                "so101.motion.calibrated_pick.motion.execute_gripper",
                return_value={"elapsed_s": 0.1, "aborted": False, "holding": False},
            ),
            patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
        ):
            res = cp.execute_place_xy(
                object(),  # type: ignore[arg-type]
                start_ticks,
                place_x_mm=px,
                place_y_mm=py,
                surface_z_mm=-80.0,
                place_height_mm=85.0,
                held_width_mm=25.0,
                held_height_mm=25.0,
                target_height_mm=50.0,
            )
        return res, path_calls, linear_calls

    near_res, near_paths, near_linears = _run_place(220.0, -10.0)
    assert math.hypot(220.0, -10.0) < 255.0
    assert len(near_paths) == 1 and int(near_paths[0]["n_wps"]) >= 2
    assert near_paths[0]["trim"] is False
    assert near_paths[0]["settle"] == 0.0
    assert near_linears[0]["trim"] is False
    assert near_linears[0]["settle"] == 0.0

    far_res, far_paths, far_linears = _run_place(260.0, -145.0)
    assert math.hypot(260.0, -145.0) > 255.0
    assert len(far_paths) == 1 and int(far_paths[0]["n_wps"]) >= 2
    assert far_paths[0]["trim"] is False
    assert far_paths[0]["settle"] == 0.0
    assert far_paths[0]["blend"] == 40
    if far_linears:
        assert far_linears[0]["trim"] is False
        assert far_linears[0]["settle"] == 0.0
    # 校验远端前馈偏移：drop_wp 相对标称 (dx, dy, drop_z) 径向适度外延且 Z 适度上抬
    nom_dx, nom_dy, _ = kinematics.compensate_single_jaw_xy(
        260.0, -145.0, float(far_res["drop_z_mm"]),
        object_width_mm=25.0, pitch_deg=90.0, roll_deg=0.0, seed_ticks=start_ticks,
        clearance_mm=0.0, grip_center_up_mm=min(18.0, 25.0 * 0.25),
    )
    far_end = far_paths[0]["end_pose"]
    assert isinstance(far_end, dict)
    assert math.hypot(float(far_end["x_mm"]), float(far_end["y_mm"])) > math.hypot(nom_dx, nom_dy) + 2.0
    assert float(far_end["z_mm"]) > float(far_res["drop_z_mm"]) + 1.0


def test_storage_retry_orphan_cleanup_and_recorder_local_backup(tmp_path: Path) -> None:
    # 1. S3ObjectStorage 瞬时 EndpointConnectionError 自动重试成功
    s3 = S3ObjectStorage.__new__(S3ObjectStorage)
    s3.bucket = "b"
    s3.prefix = ""
    attempts = {"n": 0}

    def _put_obj(**kwargs):
        attempts["n"] += 1
        if attempts["n"] < 3:
            raise EndpointConnectionError(endpoint_url="https://example.cos.test")
        return {}

    s3._client = SimpleNamespace(put_object=_put_obj)
    with patch("so101.storage.client.time.sleep", return_value=None):
        key = s3.put_bytes("users/u/test.parquet", b"abc")
    assert key == "users/u/test.parquet"
    assert attempts["n"] == 3

    # 2. commit_episode 上传 mp4 失败时自动清理已上传的孤儿 parquet
    deleted: list[str] = []

    class _FailMp4Storage:
        def put_bytes(self, rel_path, data, content_type=None):
            return rel_path

        def put_file(self, rel_path, local_path, content_type=None):
            raise RuntimeError("cos network drop")

        def copy_object(self, src, dst):
            return dst

        def delete(self, rel_path):
            deleted.append(rel_path)

    class _FakeRepo:
        def get(self, slug, include_episodes=True, include_stats=True):
            return {
                "slug": slug,
                "name": "t",
                "task": "t",
                "fps": 30,
                "episodes": [],
                "total_episodes": 0,
                "total_frames": 0,
                "scene_tag": "工业",
                "stats": {},
            }

        def get_by_slug(self, slug):
            return self.get(slug)

        def get_next_episode_index(self, slug):
            return 0

    store = DatasetStore(root=tmp_path, repo=_FakeRepo(), storage=_FailMp4Storage())
    frame_img = np.zeros((48, 64, 3), dtype=np.uint8)
    import cv2

    ok_enc, enc_buf = cv2.imencode(".jpg", frame_img)
    assert ok_enc
    rec_frames = [
        RecordedFrame(timestamp_s=i / 30.0, state=[0.0] * 6, gripper_goal_pct=0.0, jpeg_bytes=bytes(enc_buf))
        for i in range(4)
    ]
    with (
        patch.object(store, "_use_db", return_value=True),
        patch("so101.dataset.store._encode_mp4_from_jpegs", return_value={"mean": [0.0] * 3, "std": [1.0] * 3, "min": [0.0] * 3, "max": [0.0] * 3}),
    ):
        failed = False
        try:
            store.commit_episode("ds_test", rec_frames, raw_jpegs=[bytes(enc_buf)], session_id="s1", steps=1, summary="ok")
        except RuntimeError:
            failed = True
        assert failed is True
    assert any(k.endswith(".parquet") for k in deleted)

    # 3. recorder 连续重试全部失败后落盘本地 _failed_episodes 备份防丢
    mgr = DatasetCollector()
    fail_calls = {"n": 0}

    class _AlwaysFailStore:
        root = tmp_path

        def commit_episode(self, *a, **kw):
            fail_calls["n"] += 1
            raise RuntimeError("cos unreachable")

    fake_store = _AlwaysFailStore()
    with patch("so101.dataset.recorder.time.sleep", return_value=None):
        mgr._save_queue.put(
            {
                "store": fake_store,
                "slug": "ds_bk",
                "session_id": "sess_bk",
                "user_id": "u_test",
                "username": "tester",
                "frames": rec_frames,
                "raw_jpegs": [bytes(enc_buf)],
                "steps": 2,
                "summary": "done",
            }
        )
        mgr._pending_jobs = 1
        mgr._pending_by_slug["ds_bk"] = 1
        mgr._ensure_save_worker_locked()
        assert mgr.wait_pending_saves("ds_bk", timeout_s=5.0) is True
    assert fail_calls["n"] == 3  # 初次 + 2 次整任务重试
    backups = list((tmp_path / "_failed_episodes").glob("ds_bk_sess_bk_*"))
    assert len(backups) == 1
    meta = json.loads((backups[0] / "meta.json").read_text(encoding="utf-8"))
    assert meta["frame_count"] == 4
    with (backups[0] / "frames.pkl").open("rb") as fh:
        payload = pickle.load(fh)
    assert len(payload["frames"]) == 4


def test_crop_refiner_fallback_parses_pairs_and_keep_center() -> None:
    bounds = {"u_min": 685.0, "u_max": 955.0, "v_min": 115.0, "v_max": 385.0}

    r_str = _extract_refine_uv({"tool_args": {"u": "820", "v": "250"}}, u0=800.0, v0=240.0, bounds=bounds)
    assert r_str is not None and r_str["u"] == 820.0 and r_str["v"] == 250.0

    r_pair = _extract_refine_uv({"tool_args": {}, "content": "目标中心位于（825，260）"}, u0=800.0, v0=240.0, bounds=bounds)
    assert r_pair is not None and r_pair["u"] == 825.0 and r_pair["v"] == 260.0

    r_sq = _extract_refine_uv({"tool_args": {}, "thought": "修正坐标 [812, 248]"}, u0=800.0, v0=240.0, bounds=bounds)
    assert r_sq is not None and r_sq["u"] == 812.0 and r_sq["v"] == 248.0

    r_keep = _extract_refine_uv({"tool_args": {}, "content": "红十字已在正中心，保持不变即可"}, u0=820.0, v0=250.0, bounds=bounds)
    assert r_keep is not None and r_keep["u"] == 820.0 and r_keep["v"] == 250.0
    assert r_keep["why"] == "text_keep_center_fallback"


def test_startup_autoconnect_skips_empty_port() -> None:
    rt = ArmRuntime()
    with rt.lock:
        rt.state["serial_port"] = "   "
    called = {"open": 0}

    def _fake_open(port, baud):
        called["open"] += 1
        return []

    with patch.object(rt, "open_serial", side_effect=_fake_open):
        rt.startup_autoconnect()
    assert called["open"] == 0


def _make_hover_test_ctx():
    from so101.agent.context import SessionContext
    from so101.domain.agent import AgentRunSpec
    from so101.hardware.depth_cam import DepthFrame

    calib = {
        "calibrated": True,
        "record_roll_deg": 0.0,
        "homography": [[0.2, 0.0, 140.0], [0.0, 0.2, -100.0], [0.0, 0.0, 1.0]],
        "surface_z_mm": 0.0,
        "table_plane": [0.0, 0.0, 0.0],
        "camera_pos_mm": [100.0, 0.0, 260.0],
        "image_width": 640,
        "image_height": 480,
    }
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
        spec=AgentRunSpec(instruction="把桌上的零件放到盘子里", dry_run=False),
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
    return ctx, scan_ticks, dummy_df


def test_73f3ad73b2_scan_rotates_el119_and_hover_width_clipped_uses_max_span() -> None:
    """复现 73f3ad73b2 #3：el=1.19/saving=13.3 扫描位即应转腕；即使扫描未转且 obj_w=62.1，悬停短边也不得被 hover_width_clipped 误杀。"""
    from so101.agent import dispatch as dp

    ctx_roll = SimpleNamespace(handeye_calib={"calibrated": True, "record_roll_deg": 0.0})
    curr_ticks = {1: 2048, 2: 1569, 3: 2268, 4: 3121, 5: 2048, 6: 1147}

    # 1. 扫描位 3D 41.4x49.4 (el=1.19, max_span=54.7, saving=13.3mm) 应触发短边自动转腕
    scan_part = {
        "reliable": True,
        "width_mm": 41.4,
        "length_mm": 49.4,
        "max_span_mm": 54.7,
        "span_saving_mm": 13.3,
        "elongation": 1.19,
        "major_axis_xy": [0.1, 0.995],
        "fg_points": 3200,
    }
    roll_part, meta_part = _resolve_auto_grasp_roll(
        ctx_roll,
        {"u": 410, "v": 270},
        target_x_mm=240.0,
        target_y_mm=10.0,
        target_z_mm=-30.0,
        center_height_mm=15.0,
        curr_ticks=curr_ticks,
        object_width_mm=41.4,
        grasp_z_mm=-95.0,
        scan_3d_meta=scan_part,
    )
    assert meta_part is not None and meta_part["source"] == "scan_3d_obb"
    assert meta_part["rotated"] is True
    assert abs(roll_part) > 12.0

    # 2. 即使扫描位未转腕且 scan_jaw_edge_3d 将 obj_w 扩到 62.1mm，悬停 raw_h3_w=41.0, max_span=57.5 不得触发 hover_width_clipped
    ctx, scan_ticks, dummy_df = _make_hover_test_ctx()
    fake_scan_3d = {
        "reliable": True,
        "height_mm": 30.0,
        "width_mm": 41.4,
        "length_mm": 49.4,
        "max_span_mm": 54.7,
        "span_saving_mm": 13.3,
        "elongation": 1.19,
        "fg_points": 3200,
        "valid_ratio": 0.92,
    }
    fake_scan_jaw_edge = {
        "s_fixed_mm": -31.0,
        "s_moving_mm": 31.1,
        "span_mm": 62.1,
        "fixed_edge_xy_mm": [240.0, 31.0],
        "moving_edge_xy_mm": [240.0, -31.1],
    }
    fake_hover_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 30.5,
        "width_mm": 41.0,
        "length_mm": 55.0,
        "max_span_mm": 57.5,
        "span_saving_mm": 24.4,
        "elongation": 1.72,
        "delta_xy_mm": [2.0, -1.0],
        "delta_norm_mm": 2.2,
        "recommended_roll_deg": 58.0,
        "valid_ratio": 0.85,
        "fg_points": 6200,
        "is_hollow_container": False,
        "table_bias_mm": 0.5,
        "jaw_edge_3d": {"span_mm": 64.3, "s_fixed_mm": 4.0, "s_moving_mm": 68.3, "jaw_dir_xy": [0.0, -1.0]},
    }
    fake_hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [240.0, 0.0],
        "target_xy_mm": [240.0, 35.0],
        "hover_z_mm": 100.0,
        "achieved": kinematics.fk_ticks(scan_ticks),
        "elapsed_s": 0.8,
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(fake_scan_3d)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_3d)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=dict(fake_scan_jaw_edge)),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df),
        patch.object(ctx, "read_ticks_now", return_value=dict(scan_ticks)),
    ):
        out, _, _, _, _ = dp.dispatch_tool_call(
            ctx,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 50, "object_height_mm": 30, "auto_descend": False},
            scan_ticks,
        )

    assert out["ok"] is True
    h3 = out["hover_3d_servo"]
    assert h3["recommended_roll_deg"] == 58.0
    assert h3.get("roll_suppressed_reason") is None
    assert float(h3["width_mm"]) == 41.0
    assert ctx.hover_3d_refinement is not None
    assert ctx.hover_3d_refinement["refined_roll_deg"] == 58.0

    # 3. 真正严重裁切的悬停月牙（ref_max=34.0 < scan_max*0.72=39.4）仍应被 hover_width_clipped 抑制
    ctx_clip, scan_ticks_clip, dummy_df_clip = _make_hover_test_ctx()
    fake_hover_clipped = {
        **fake_hover_3d,
        "width_mm": 18.0,
        "length_mm": 32.0,
        "max_span_mm": 34.0,
        "recommended_roll_deg": 62.0,
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(fake_scan_3d)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_clipped)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=dict(fake_scan_jaw_edge)),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_clip),
        patch.object(ctx_clip, "read_ticks_now", return_value=dict(scan_ticks_clip)),
    ):
        out_clip, _, _, _, _ = dp.dispatch_tool_call(
            ctx_clip,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 50, "object_height_mm": 30, "auto_descend": False},
            scan_ticks_clip,
        )
    assert out_clip["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out_clip["hover_3d_servo"]["roll_suppressed_reason"] == "isotropic_or_clipped_hover"


def test_fd04866b52_high_conf_hover_overrides_scan_isotropic_but_true_isotropic_stays_suppressed() -> None:
    """复现 fd04866b52 #5：远景扫描看似各向同性，高置信近距悬停强细长应放行转腕；真正近圆物悬停 el=1.08 仍抑制。"""
    from so101.agent import dispatch as dp

    fake_scan_iso = {
        "reliable": True,
        "height_mm": 28.0,
        "width_mm": 36.9,
        "length_mm": 37.3,
        "max_span_mm": 38.6,
        "span_saving_mm": 1.7,
        "elongation": 1.01,
        "fg_points": 900,
        "valid_ratio": 0.80,
    }
    fake_hover_elong = {
        "reliable": True,
        "reason": None,
        "height_mm": 29.0,
        "width_mm": 40.2,
        "length_mm": 48.8,
        "max_span_mm": 60.4,
        "span_saving_mm": 20.2,
        "elongation": 1.51,
        "delta_xy_mm": [3.0, -2.0],
        "delta_norm_mm": 3.6,
        "recommended_roll_deg": 48.5,
        "valid_ratio": 0.784,
        "fg_points": 9901,
        "is_hollow_container": False,
        "table_bias_mm": 0.3,
        "jaw_edge_3d": {"span_mm": 58.5, "s_fixed_mm": 2.0, "s_moving_mm": 60.5, "jaw_dir_xy": [0.0, -1.0]},
    }
    ctx, scan_ticks, dummy_df = _make_hover_test_ctx()
    fake_hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [240.0, 0.0],
        "target_xy_mm": [240.0, 30.0],
        "hover_z_mm": 100.0,
        "achieved": kinematics.fk_ticks(scan_ticks),
        "elapsed_s": 0.8,
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(fake_scan_iso)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_elong)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df),
        patch.object(ctx, "read_ticks_now", return_value=dict(scan_ticks)),
    ):
        out, _, _, _, _ = dp.dispatch_tool_call(
            ctx,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 40, "object_height_mm": 28, "auto_descend": False},
            scan_ticks,
        )

    h3 = out["hover_3d_servo"]
    assert h3["recommended_roll_deg"] == 48.5
    assert h3.get("roll_suppressed_reason") is None
    assert float(h3["width_mm"]) == 40.2
    assert ctx.hover_3d_refinement is not None
    assert ctx.hover_3d_refinement["refined_roll_deg"] == 48.5

    # 真正各向同性的近圆物（悬停 el=1.08, saving=4.0）仍被 scan_is_isotropic 抑制不转腕
    ctx_iso, scan_ticks_iso, dummy_df_iso = _make_hover_test_ctx()
    fake_hover_true_iso = {
        **fake_hover_elong,
        "width_mm": 38.0,
        "length_mm": 41.0,
        "max_span_mm": 42.0,
        "span_saving_mm": 4.0,
        "elongation": 1.08,
        "recommended_roll_deg": 42.0,
        "jaw_edge_3d": {"span_mm": 40.5, "s_fixed_mm": 5.0, "s_moving_mm": 45.5, "jaw_dir_xy": [0.0, -1.0]},
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(fake_scan_iso)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_true_iso)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_iso),
        patch.object(ctx_iso, "read_ticks_now", return_value=dict(scan_ticks_iso)),
    ):
        out_iso, _, _, _, _ = dp.dispatch_tool_call(
            ctx_iso,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 40, "object_height_mm": 28, "auto_descend": False},
            scan_ticks_iso,
        )

    assert out_iso["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out_iso["hover_3d_servo"]["roll_suppressed_reason"] == "isotropic_or_clipped_hover"


def test_4a2dcd12adb4_scan_rotates_early_and_hover_suppresses_small_roll_delta() -> None:
    """复现 4a2dcd12adb4 #2：扫描位 40.0x45.3 (max_span=49.8, saving=9.9, el=1.13) 起飞前即转腕，
    近方形 43.5x46.2 仍保持 0°，且悬停阶段过滤 <15° 噪点微调、保留 >=15° 真实短边纠偏兜底。"""
    from so101.agent import dispatch as dp

    ctx_roll = SimpleNamespace(handeye_calib={"calibrated": True, "record_roll_deg": 0.0})
    curr_ticks = {1: 2048, 2: 1569, 3: 2268, 4: 3121, 5: 2048, 6: 1147}

    # 1. 复现 4a2dcd12adb4 #2：扫描位 3D 40.0x45.3 (max_span=49.8, saving=9.9, el=1.13) 应在扫描位即转腕
    scan_4a2 = {
        "reliable": True,
        "height_mm": 30.0,
        "width_mm": 40.0,
        "length_mm": 45.3,
        "max_span_mm": 49.8,
        "span_saving_mm": 9.9,
        "elongation": 1.13,
        "major_axis_xy": [0.22, 0.975],
        "fg_points": 2800,
        "valid_ratio": 0.91,
    }
    roll_4a2, meta_4a2 = _resolve_auto_grasp_roll(
        ctx_roll,
        {"u": 410, "v": 270},
        target_x_mm=240.0,
        target_y_mm=10.0,
        target_z_mm=-30.0,
        center_height_mm=15.0,
        curr_ticks=curr_ticks,
        object_width_mm=40.0,
        grasp_z_mm=-95.0,
        scan_3d_meta=scan_4a2,
    )
    assert meta_4a2 is not None and meta_4a2["source"] == "scan_3d_obb"
    assert meta_4a2["rotated"] is True
    assert abs(roll_4a2) > 12.0

    # 2. 近方形 43.5x46.2 (el=1.06, sl-sw=2.7) 仍干净保持不转腕 (roll=0.0)
    scan_square = {
        "reliable": True,
        "width_mm": 43.5,
        "length_mm": 46.2,
        "max_span_mm": 61.5,
        "span_saving_mm": 18.0,
        "elongation": 1.06,
        "major_axis_xy": [0.05, 0.999],
        "fg_points": 4500,
    }
    roll_sq, meta_sq = _resolve_auto_grasp_roll(
        ctx_roll,
        {"u": 410, "v": 270},
        target_x_mm=240.0,
        target_y_mm=10.0,
        target_z_mm=-30.0,
        center_height_mm=15.0,
        curr_ticks=curr_ticks,
        object_width_mm=43.5,
        grasp_z_mm=-95.0,
        scan_3d_meta=scan_square,
    )
    assert roll_sq == 0.0
    assert meta_sq is None

    # 3. 完整 hover_pixel：扫描位完成转腕后，到达悬停不再二次调整 J5
    ctx, scan_ticks, dummy_df = _make_hover_test_ctx()
    fake_hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [240.0, 0.0],
        "target_xy_mm": [240.0, 30.0],
        "hover_z_mm": 100.0,
        "achieved": kinematics.fk_ticks(scan_ticks),
        "elapsed_s": 0.8,
    }
    fake_hover_4a2 = {
        "reliable": True,
        "reason": None,
        "height_mm": 30.2,
        "width_mm": 33.9,
        "length_mm": 54.2,
        "max_span_mm": 54.8,
        "span_saving_mm": 20.9,
        "elongation": 1.60,
        "delta_xy_mm": [1.5, -1.0],
        "delta_norm_mm": 1.8,
        "recommended_roll_deg": 76.8,
        "valid_ratio": 0.88,
        "fg_points": 5800,
        "is_hollow_container": False,
        "table_bias_mm": 0.4,
        "jaw_edge_3d": {"span_mm": 40.2, "s_fixed_mm": 4.0, "s_moving_mm": 44.2, "jaw_dir_xy": [0.0, -1.0]},
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_4a2)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(fake_hover_4a2)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df),
        patch.object(ctx, "read_ticks_now", return_value=dict(scan_ticks)),
    ):
        out_early, _, _, _, _ = dp.dispatch_tool_call(
            ctx,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 45, "object_height_mm": 30, "auto_descend": False},
            scan_ticks,
        )
    assert out_early["ok"] is True
    assert abs(float(out_early["roll_deg"])) > 12.0
    assert out_early["auto_roll"]["source"] == "scan_3d_obb"
    assert out_early["auto_roll"]["rotated"] is True
    assert out_early["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out_early["hover_3d_servo"]["roll_suppressed_reason"] == "axis_or_off_center_locked"

    # 4. 扫描位未转腕 (roll=0.0) 时，悬停小角度噪点 (<15°) 被抑制不微调 J5
    ctx_small, scan_ticks_small, dummy_df_small = _make_hover_test_ctx()
    scan_no_axis = {k: v for k, v in scan_4a2.items() if k != "major_axis_xy"}
    hover_small_delta = {**fake_hover_4a2, "recommended_roll_deg": 12.5}
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_no_axis)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(hover_small_delta)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_small),
        patch.object(ctx_small, "read_ticks_now", return_value=dict(scan_ticks_small)),
    ):
        out_small, _, _, _, _ = dp.dispatch_tool_call(
            ctx_small,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 45, "object_height_mm": 30, "auto_descend": False},
            scan_ticks_small,
        )
    assert out_small["roll_deg"] == 0.0
    assert out_small["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out_small["hover_3d_servo"]["roll_suppressed_reason"] == "small_hover_roll_delta"
    assert ctx_small.hover_3d_refinement is not None
    assert ctx_small.hover_3d_refinement["refined_roll_deg"] == 0.0


def test_07261a06f17f_mild_hover_roll_delta_suppressed() -> None:
    """复现 07261a06f17f #3：el=1.16, span=50.2, recommended_roll=-15.4° 应被抑制，不触发无意义半空 J5 扭腕。"""
    from so101.agent import dispatch as dp

    ctx_mild, scan_ticks_mild, dummy_df_mild = _make_hover_test_ctx()
    scan_mild = {
        "reliable": True,
        "height_mm": 28.0,
        "width_mm": 40.0,
        "length_mm": 42.0,
        "max_span_mm": 50.0,
        "span_saving_mm": 9.0,
        "elongation": 1.05,
        "fg_points": 2200,
        "valid_ratio": 0.88,
    }
    hover_mild = {
        "reliable": True,
        "reason": None,
        "height_mm": 28.0,
        "width_mm": 40.0,
        "length_mm": 46.4,
        "max_span_mm": 50.2,
        "span_saving_mm": 10.2,
        "elongation": 1.16,
        "delta_xy_mm": [1.0, -1.0],
        "delta_norm_mm": 1.4,
        "recommended_roll_deg": -15.4,
        "valid_ratio": 0.86,
        "fg_points": 4200,
        "is_hollow_container": False,
        "table_bias_mm": 0.3,
        "jaw_edge_3d": {"span_mm": 50.2, "s_fixed_mm": 3.0, "s_moving_mm": 53.2, "jaw_dir_xy": [0.0, -1.0]},
    }
    fake_hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [240.0, 0.0],
        "target_xy_mm": [240.0, 30.0],
        "hover_z_mm": 100.0,
        "achieved": kinematics.fk_ticks(scan_ticks_mild),
        "elapsed_s": 0.8,
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_mild)),
        patch.object(dp, "execute_hover_xy", return_value=dict(fake_hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(hover_mild)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_mild),
        patch.object(ctx_mild, "read_ticks_now", return_value=dict(scan_ticks_mild)),
    ):
        out_mild, _, _, _, _ = dp.dispatch_tool_call(
            ctx_mild,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 40, "object_height_mm": 28, "auto_descend": False},
            scan_ticks_mild,
        )

    assert out_mild["roll_deg"] == 0.0
    assert out_mild["hover_3d_servo"]["recommended_roll_deg"] is None
    assert out_mild["hover_3d_servo"]["roll_suppressed_reason"] == "small_hover_roll_delta"
    assert ctx_mild.hover_3d_refinement is not None
    assert ctx_mild.hover_3d_refinement["refined_roll_deg"] == 0.0


def test_crop_refiner_raw_args_reasoning_xy_alias_and_auto_retry() -> None:
    """验证 crop_refiner 从残缺 tool_calls arguments、reasoning、tool_args x/y 别名提取，以及重试切换 tool_choice='auto'。"""
    from so101.agent.crop_refiner import _call_refine_with_uv
    from so101.integrations import llm as llm_mod

    bounds = {"u_min": 685.0, "u_max": 955.0, "v_min": 115.0, "v_max": 385.0}

    # 1. call_llm_step 保留非空 reasoning 与 content，同时不破坏简洁中文 thought
    fake_llm_resp = {
        "choices": [
            {
                "message": {
                    "role": "assistant",
                    "content": "参考中心 (822, 254)",
                    "reasoning_content": "先看初估 (800, 240)，实际中心在 (822, 254)",
                    "tool_calls": [
                        {
                            "id": "call_r1",
                            "type": "function",
                            "function": {"name": "confirm_place_pixel", "arguments": '{"u": 822, "v": 254'},
                        }
                    ],
                }
            }
        ]
    }
    with patch.object(llm_mod, "_post_json_with_retry", return_value=(fake_llm_resp, 420)):
        step_out = llm_mod.call_llm_step(
            {"llm_model": "qwen3.6-plus", "llm_api_key": "k", "llm_base_url": "https://example.com/v1"},
            [{"role": "user", "content": "hi"}],
            [],
        )
    assert step_out["reasoning"] == "先看初估 (800, 240)，实际中心在 (822, 254)"
    assert step_out["content"] == "参考中心 (822, 254)"
    assert step_out["thought"] == "执行 confirm_place_pixel"

    # 2. 残缺/截断的 tool_calls[0].function.arguments 直接提取 (u, v)
    r_raw = _extract_refine_uv(
        {
            "tool_name": "confirm_place_pixel",
            "tool_args": {},
            "thought": "执行 confirm_place_pixel",
            "assistant_message": {
                "role": "assistant",
                "content": "",
                "tool_calls": [
                    {
                        "id": "call_1",
                        "type": "function",
                        "function": {"name": "confirm_place_pixel", "arguments": '{"u": 823.5, "v": 256, "why": "trun'},
                    }
                ],
            },
        },
        u0=800.0,
        v0=240.0,
        bounds=bounds,
    )
    assert r_raw is not None and r_raw["u"] == 823.5 and r_raw["v"] == 256.0

    # 3. 从 res["reasoning"] 提取最终落入 bounds 的坐标
    r_reason = _extract_refine_uv(
        {
            "tool_name": "confirm_place_pixel",
            "tool_args": {},
            "thought": "执行 confirm_place_pixel",
            "reasoning": "初估在 (800, 240)，盒口左右 790~860、上下 220~284，中点应为 (825, 252)。",
        },
        u0=800.0,
        v0=240.0,
        bounds=bounds,
    )
    assert r_reason is not None and r_reason["u"] == 825.0 and r_reason["v"] == 252.0

    # 4. tool_args 中 x/y 别名仅在落入 bounds 时接受，越界则拒绝
    r_xy_ok = _extract_refine_uv({"tool_args": {"x": 820, "y": 250}}, u0=800.0, v0=240.0, bounds=bounds)
    assert r_xy_ok is not None and r_xy_ok["u"] == 820.0 and r_xy_ok["v"] == 250.0
    r_xy_oob = _extract_refine_uv({"tool_args": {"x": 120, "y": 50}}, u0=800.0, v0=240.0, bounds=bounds)
    assert r_xy_oob is None

    # 5. _call_refine_with_uv 重试：无论首轮是空参 tool_call 还是空 tool_name，均以 tool_choice="auto" 重试并支持纯 JSON 回复
    seen_calls: list[dict[str, object]] = []

    def _fake_abortable_empty_args(cfg, messages, abort_event, **kwargs):
        seen_calls.append(kwargs)
        if len(seen_calls) == 1:
            return {"tool_name": "confirm_place_pixel", "tool_args": {}, "latency_ms": 1200}
        return {
            "tool_name": "",
            "tool_args": {},
            "content": '{"u": 818, "v": 246, "why": "杯口正中心"}',
            "assistant_message": {"role": "assistant", "content": '{"u": 818, "v": 246, "why": "杯口正中心"}'},
            "latency_ms": 900,
        }

    ev = threading.Event()
    with patch("so101.agent.loop._call_llm_abortable", side_effect=_fake_abortable_empty_args):
        res_retry, uv_retry = _call_refine_with_uv(
            {},
            [{"role": "user", "content": "locate"}],
            ev,
            timeout_s=10.0,
            max_tokens=512,
            u0=800.0,
            v0=240.0,
            bounds=bounds,
        )
    assert len(seen_calls) == 2
    assert seen_calls[0]["tool_choice"] == {"type": "function", "function": {"name": "confirm_place_pixel"}}
    assert seen_calls[1]["tool_choice"] == "auto"
    assert uv_retry is not None and uv_retry["u"] == 818.0 and uv_retry["v"] == 246.0
    assert res_retry["latency_ms"] == 2100

    # 6. 首轮返回无坐标纯文本且 tool_name="" 时同样触发 tool_choice="auto" 重试
    seen_calls_2: list[dict[str, object]] = []

    def _fake_abortable_prose(cfg, messages, abort_event, **kwargs):
        seen_calls_2.append(kwargs)
        if len(seen_calls_2) == 1:
            return {"tool_name": "", "tool_args": {}, "content": "我正在观察图片", "latency_ms": 500}
        return {"tool_name": "confirm_place_pixel", "tool_args": {"u": 830, "v": 260, "why": "ok"}, "latency_ms": 600}

    with patch("so101.agent.loop._call_llm_abortable", side_effect=_fake_abortable_prose):
        res_retry2, uv_retry2 = _call_refine_with_uv(
            {},
            [{"role": "user", "content": "locate"}],
            ev,
            timeout_s=10.0,
            max_tokens=512,
            u0=800.0,
            v0=240.0,
            bounds=bounds,
        )
    assert len(seen_calls_2) == 2
    assert seen_calls_2[1]["tool_choice"] == "auto"
    assert uv_retry2 is not None and uv_retry2["u"] == 830.0 and uv_retry2["v"] == 260.0
    assert res_retry2["latency_ms"] == 1100


def test_hover_clamps_cross_axis_roll_centroid_bias_and_suppresses_compact_off_center() -> None:
    """复现 ba721faa288c #1 / cf00fb42376a #2 大腕角侧偏质心限幅，以及 65f2d0818c2c #1 紧凑件误标 off_center_grasp 抑制。"""
    from so101.agent import dispatch as dp
    from so101.domain.vision import correct_ray_height_parallax, norm_pixel_to_robot_xyz

    # 1. roll≈+107.6°, delta_xy=[10.0, 22.5]：垂直于张合轴的侧偏 (~19mm) 须被限幅至 ±5mm，不再打断 auto_descend
    ctx_b, scan_ticks_b, dummy_df_b = _make_hover_test_ctx()
    raw_bx, raw_by, lz_b = norm_pixel_to_robot_xyz(ctx_b.handeye_calib, 500.0, 500.0)
    tx_b, ty_b, _ = correct_ray_height_parallax(ctx_b.handeye_calib, raw_bx, raw_by, lz_b, object_center_height_mm=11.4)
    scan_b = {
        "reliable": True,
        "height_mm": 22.8,
        "width_mm": 38.3,
        "length_mm": 52.4,
        "max_span_mm": 56.6,
        "span_saving_mm": 18.3,
        "elongation": 1.37,
        "major_axis_xy": [-0.2588, 0.9659],
        "fg_points": 3094,
        "valid_ratio": 1.0,
    }
    hover_b_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [tx_b, ty_b],
        "target_xy_mm": [tx_b - 25.0, ty_b - 5.0],
        "hover_z_mm": 100.0,
        "achieved": kinematics.fk_ticks(scan_ticks_b),
        "elapsed_s": 0.8,
    }
    hover_b_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 32.6,
        "width_mm": 45.6,
        "length_mm": 47.6,
        "max_span_mm": 52.4,
        "span_saving_mm": 15.4,
        "elongation": 1.29,
        "center_xy_mm": [round(tx_b + 10.0, 1), round(ty_b + 22.5, 1)],
        "delta_xy_mm": [10.0, 22.5],
        "delta_norm_mm": 24.6,
        "recommended_roll_deg": None,
        "valid_ratio": 0.922,
        "fg_points": 11463,
        "is_hollow_container": False,
        "table_bias_mm": 10.6,
        "jaw_edge_3d": {"span_mm": 45.6, "s_fixed_mm": 20.0, "s_moving_mm": 65.6, "jaw_dir_xy": [0.9675, 0.253]},
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_b)),
        patch.object(dp, "execute_hover_xy", return_value=dict(hover_b_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(hover_b_3d)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_b),
        patch.object(ctx_b, "read_ticks_now", return_value=dict(scan_ticks_b)),
    ):
        out_b, _, _, _, _ = dp.dispatch_tool_call(
            ctx_b,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 35, "object_height_mm": 25, "auto_descend": False},
            scan_ticks_b,
        )
    assert abs(float(out_b["roll_deg"])) >= 45.0
    assert float(out_b["hover_3d_servo"]["roll_cross_bias_clamped_mm"]) > 10.0
    assert out_b["hover_3d_servo"]["xy_shift_applied"] is True

    # 2. 复现 65f2d0818c2c #1：50.2x36.9mm (max=54.7, el=1.36) 无轴线误标 off_center_grasp=True，须抑制为 compact_part
    ctx_c, scan_ticks_c, dummy_df_c = _make_hover_test_ctx()
    scan_c = {
        "reliable": True,
        "height_mm": 23.6,
        "width_mm": 36.9,
        "length_mm": 50.2,
        "max_span_mm": 54.7,
        "span_saving_mm": 17.7,
        "elongation": 1.36,
        "major_axis_xy": [0.1045, 0.9945],
        "fg_points": 2775,
        "valid_ratio": 1.0,
    }
    hover_c_3d = {
        **hover_b_3d,
        "delta_xy_mm": [2.0, 2.0],
        "delta_norm_mm": 2.8,
        "center_xy_mm": [round(tx_b + 2.0, 1), round(ty_b + 2.0, 1)],
        "height_mm": 25.0,
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_c)),
        patch.object(dp, "execute_hover_xy", return_value=dict(hover_b_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(hover_c_3d)),
        patch.object(dp, "execute_descend_and_pick", return_value={"ok": True, "holding": True, "elapsed_s": 1.0, "achieved": kinematics.fk_ticks(scan_ticks_c)}) as mock_dp,
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df_c),
        patch.object(ctx_c, "read_ticks_now", return_value=dict(scan_ticks_c)),
    ):
        out_c, _, _, _, holding_c = dp.dispatch_tool_call(
            ctx_c,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 45, "object_height_mm": 25, "off_center_grasp": True},
            scan_ticks_c,
        )
    assert out_c["depth_3d_measure"]["off_center_suppressed"] == "compact_part"
    assert out_c.get("auto_descend") is True
    assert holding_c is True
    mock_dp.assert_called_once()


def test_pick_chain_depth_rim_does_not_slash_explicit_container_height() -> None:
    """复现 cf00fb42376a #1：镂空筐误测 35.6mm 不得把 VLM 给出的 80mm 口沿高度腰斩；上调与高容器精修仍正常生效。"""
    from unittest.mock import MagicMock

    from so101.agent import dispatch as dp

    def _run_case(vlm_rim_h: float, measured_rim_h: float) -> float:
        ctx, scan_ticks, dummy_df = _make_hover_test_ctx()
        ctx.bus = MagicMock()
        ctx.saved_place_uv = (850.0, 200.0)
        ctx.saved_place_target_height_mm = vlm_rim_h
        ctx.scan_depth_frame = dummy_df
        seen_target_h: list[float] = []

        def _fake_place(bus, ticks, **kw):
            seen_target_h.append(float(kw["target_height_mm"]))
            return {"ok": True, "placed": True, "holding": False, "elapsed_s": 0.5, "achieved": kinematics.fk_ticks(ticks)}

        with (
            patch.object(dp, "measure_container_rim_3d", return_value={"reliable": True, "is_elevated": True, "valid_ratio": 0.92, "rim_height_mm": measured_rim_h}),
            patch.object(dp, "execute_descend_and_pick", return_value={"ok": True, "holding": True, "gripper_tick": 1500, "elapsed_s": 0.5, "achieved": kinematics.fk_ticks(scan_ticks)}),
            patch.object(dp, "execute_place_xy", side_effect=_fake_place),
            patch.object(ctx, "read_ticks_now", return_value=dict(scan_ticks)),
        ):
            out, _, _, _, _ = dp.dispatch_tool_call(
                ctx,
                "descend_and_pick",
                {"object_height_mm": 30.0, "place_height_mm": 100.0, "place_target_height_mm": vlm_rim_h},
                scan_ticks,
            )
        assert out["ok"] is True and seen_target_h
        return seen_target_h[0]

    # 误测 35.6mm 不得腰斩 80mm 筐口
    assert _run_case(80.0, 35.6) == 80.0
    # 上调（50 -> 83.1）始终采纳
    assert _run_case(50.0, 83.1) == 83.1
    # 高容器合理精修（140 -> 86.5，>=55mm 且 >=0.55*140=77mm）正常采纳
    assert _run_case(140.0, 86.5) == 86.5


def test_hover_blocks_inward_edge_pull_when_far_hover_drifts_past_scan_edge() -> None:
    """复现 1e7a66cf17f7 #1：远端悬停外缘相对扫描真外缘内漂 >20mm 时，禁止正向拉近把固定爪拉进物体内部。"""
    from so101.agent import dispatch as dp
    from so101.domain.vision import correct_ray_height_parallax, norm_pixel_to_robot_xyz

    ctx, scan_ticks, dummy_df = _make_hover_test_ctx()
    raw_x, raw_y, lz = norm_pixel_to_robot_xyz(ctx.handeye_calib, 500.0, 500.0)
    tx, ty, _ = correct_ray_height_parallax(ctx.handeye_calib, raw_x, raw_y, lz, object_center_height_mm=13.8)
    scan_meta = {
        "reliable": True,
        "height_mm": 27.7,
        "width_mm": 43.4,
        "length_mm": 50.8,
        "max_span_mm": 56.0,
        "span_saving_mm": 12.6,
        "elongation": 1.17,
        "major_axis_xy": [-0.4, 0.916],
        "fg_points": 3208,
        "valid_ratio": 1.0,
    }
    plan_roll, _, _ = kinematics.solve_perpendicular_roll_deg(
        tx, ty, 50.0, -0.4 * 50.8, 0.916 * 50.8, pitch_deg=90.0, preferred_roll_deg=0.0, seed_ticks=scan_ticks
    )
    tip_px, tip_py, _ = kinematics.compensate_single_jaw_xy(
        tx, ty, 75.0, object_width_mm=43.0, pitch_deg=90.0, roll_deg=plan_roll, seed_ticks=scan_ticks, clearance_mm=7.0
    )
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(tip_px, tip_py, 75.0, preferred_pitch_deg=90.0, roll_deg=plan_roll, seed_ticks=scan_ticks)
    assert sol_h is not None
    hover_ticks = {**scan_ticks, **sol_h, 6: kinematics.gripper_open_tick()}
    ux, uy, _ = kinematics.jaw_opening_dir_world(hover_ticks)
    # 扫描真外缘沿真实张合轴位于中心 ±22mm，悬停规划爪尖在 -29mm（净隙 ~7mm）
    scan_fe = [round(tx - 22.0 * ux, 1), round(ty - 22.0 * uy, 1)]
    scan_me = [round(tx + 22.0 * ux, 1), round(ty + 22.0 * uy, 1)]
    scan_edge = {
        "span_mm": 44.0,
        "jaw_dir_xy": [round(ux, 4), round(uy, 4)],
        "s_fixed_mm": -22.0,
        "s_moving_mm": 22.0,
        "band_points": 3208,
        "fixed_edge_xy_mm": scan_fe,
        "moving_edge_xy_mm": scan_me,
    }
    # 模拟远端悬停下垂导致点云外缘沿张合轴内漂 +24mm
    hover_fe = [round(tx + 2.0 * ux, 1), round(ty + 2.0 * uy, 1)]
    hover_me = [round(tx + 44.0 * ux, 1), round(ty + 44.0 * uy, 1)]
    hover_res = {
        "ok": True,
        "aborted": False,
        "blocked": False,
        "object_center_xy_mm": [tx, ty],
        "target_xy_mm": [round(tx - 29.0 * ux, 1), round(ty - 29.0 * uy, 1)],
        "hover_z_mm": 75.0,
        "achieved": kinematics.fk_ticks(hover_ticks),
        "elapsed_s": 0.6,
    }
    hover_3d = {
        "reliable": True,
        "reason": None,
        "height_mm": 33.8,
        "width_mm": 42.0,
        "length_mm": 45.3,
        "max_span_mm": 49.4,
        "span_saving_mm": 12.0,
        "elongation": 1.21,
        "center_xy_mm": [round(tx + 23.0 * ux, 1), round(ty + 23.0 * uy, 1)],
        "delta_xy_mm": [round(23.0 * ux, 1), round(23.0 * uy, 1)],
        "delta_norm_mm": 23.0,
        "recommended_roll_deg": None,
        "valid_ratio": 0.924,
        "fg_points": 8648,
        "is_hollow_container": False,
        "table_bias_mm": 12.1,
        "jaw_edge_3d": {
            "span_mm": 42.0,
            "s_fixed_mm": 31.0,
            "s_moving_mm": 73.0,
            "band_points": 7176,
            "fixed_edge_xy_mm": hover_fe,
            "moving_edge_xy_mm": hover_me,
            "jaw_dir_xy": [round(ux, 4), round(uy, 4)],
        },
    }
    with (
        patch.object(dp, "measure_scan_target_3d", return_value=dict(scan_meta)),
        patch.object(dp, "execute_hover_xy", return_value=dict(hover_res)),
        patch.object(dp, "analyze_hover_target_3d", return_value=dict(hover_3d)),
        patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=dict(scan_edge)),
        patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=("/dev/video2", 640, 480, 0)),
        patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=dummy_df),
        patch.object(ctx, "read_ticks_now", return_value=dict(hover_ticks)),
    ):
        out, _, _, _, _ = dp.dispatch_tool_call(
            ctx,
            "hover_pixel",
            {"u": 500, "v": 500, "object_width_mm": 43, "object_height_mm": 28, "auto_descend": False},
            scan_ticks,
        )
    h3 = out["hover_3d_servo"]
    assert float(h3["hover_edge_inward_drift_mm"]) > 15.0
    # 必须保留扫描位真实外缘（不被内漂后的悬停外缘覆写）
    assert ctx.hover_jaw_edges_xy_mm == ((scan_fe[0], scan_fe[1]), (scan_me[0], scan_me[1]))
    # 绝不允许把固定爪目标拉进扫描真外缘内侧（保持 >= 6.0mm 安全净隙）
    assert ctx.last_hover_target_xy is not None
    final_gap = (scan_fe[0] - ctx.last_hover_target_xy[0]) * ux + (scan_fe[1] - ctx.last_hover_target_xy[1]) * uy
    assert final_gap >= 6.0
