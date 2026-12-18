"""6-DoF ChArUco 手眼标定、下垂解耦、D405 RANSAC 桌面拟合与相机偏移自检单测。"""
from __future__ import annotations

import math
import time
import unittest

import numpy as np

from so101 import kinematics
from so101.domain.handeye import eval_table_z, pixel_to_robot_xy
from so101.domain.handeye_6dof import (
    CharucoBoardSpec,
    _project_points_pinhole_dist,
    _se3_inv,
    _so3_exp,
    capture_jaw_watchdog_template,
    check_jaw_watchdog_drift,
    combine_physical_plane_with_sag,
    detect_charuco_corners,
    eval_sag_dz_mm,
    fit_live_table_plane_ransac,
    fit_sag_model_from_touches,
    generate_charuco_capture_poses,
    refresh_6dof_calib_for_pose,
    solve_handeye_6dof,
    synthesize_homography_from_6dof,
)


def _make_true_t_wc() -> np.ndarray:
    """构造贴近 SO-101 D405 腕部支架的真实 6-DoF 外参 T_wrist_cam（mm）。"""
    # 相机光轴 (+Z_c) 朝向腕部 -Z_w（爪尖方向）略前倾，+X_c 沿 +X_w，+Y_c 沿 -Y_w
    r0 = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    r = r0 @ _so3_exp(np.radians([4.5, -2.0, 1.8]))
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    t[:3, 3] = np.array([-3.2, 54.0, -52.5], dtype=np.float64)
    return t


def _make_true_board_tf(tilt_x_deg: float = 1.5, tilt_y_deg: float = -1.0, z_mm: float = -92.0) -> np.ndarray:
    r = _so3_exp(np.radians([tilt_y_deg, tilt_x_deg, 90.0]))
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    # rot_z(+90°): x_local(0..270) -> +y_base(-135..+135), y_local(0..180) -> -x_base(325..145)
    t[:3, 3] = np.array([325.0, -135.0, z_mm], dtype=np.float64)
    return t


class TestHandeye6DoF(unittest.TestCase):
    def test_generate_capture_poses_and_solve_6dof_with_noise_and_depth_bias(self) -> None:
        seed = dict(kinematics.SAFE_HOME_TICKS)
        poses = generate_charuco_capture_poses(seed)
        self.assertGreaterEqual(len(poses), 12)

        spec = CharucoBoardSpec()
        # 生成 40 个标准内角点 3D 坐标 (mm)
        xs = np.arange(1, spec.cols, dtype=np.float64) * spec.square_mm
        ys = np.arange(1, spec.rows, dtype=np.float64) * spec.square_mm
        gx, gy = np.meshgrid(xs, ys)
        all_obj = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=np.float64)])

        img_w, img_h = 640, 480
        K_true = np.array([[425.0, 0.0, 324.0], [0.0, 426.0, 236.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.08, 0.03, 0.001, -0.001, 0.0], dtype=np.float64)
        t_wc_true = _make_true_t_wc()
        t_bb_true = _make_true_board_tf(tilt_x_deg=1.5, tilt_y_deg=-1.0, z_mm=-92.0)
        true_depth_bias_mm = 2.0

        rng = np.random.default_rng(42)
        observations: list[dict] = []
        for p in poses:
            wtf = np.asarray(kinematics.fk_wrist_tf_ticks(p["ticks"]), dtype=np.float64).reshape(4, 4)
            wtf[:3, 3] *= 1000.0
            t_cb = _se3_inv(t_wc_true) @ _se3_inv(wtf) @ t_bb_true
            p_cam = (all_obj @ t_cb[:3, :3].T) + t_cb[:3, 3]
            uv = _project_points_pinhole_dist(p_cam, K_true, dist_true)
            in_view = (
                (p_cam[:, 2] > 70.0)
                & (uv[:, 0] >= 10.0)
                & (uv[:, 0] <= img_w - 10.0)
                & (uv[:, 1] >= 10.0)
                & (uv[:, 1] <= img_h - 10.0)
            )
            idx = np.nonzero(in_view)[0]
            if idx.size < 10:
                continue
            noisy_uv = uv[idx] + rng.normal(0.0, 0.25, size=(idx.size, 2))

            # 合成带 +6.5mm 系统偏置和 ±0.8mm 噪声的 D405 Z16 深度图（0.1 mm/count）
            depth_u16 = np.zeros((img_h, img_w), dtype=np.uint16)
            for (u_i, v_i), z_i in zip(noisy_uv, p_cam[idx, 2]):
                iu, iv = int(round(u_i)), int(round(v_i))
                z_meas = z_i - true_depth_bias_mm + float(rng.normal(0.0, 0.6))
                if 2 <= iu < img_w - 2 and 2 <= iv < img_h - 2 and z_meas > 60.0:
                    depth_u16[iv - 2 : iv + 3, iu - 2 : iu + 3] = int(round(z_meas / 0.1))

            observations.append(
                {
                    "corners": noisy_uv,
                    "corner_ids": idx.astype(np.int32),
                    "obj_points": all_obj[idx],
                    "wrist_tf_mm": wtf,
                    "depth_u16": depth_u16,
                    "depth_scale_mm": 0.1,
                }
            )

        self.assertGreaterEqual(len(observations), 8)
        res = solve_handeye_6dof(observations, image_size=(img_w, img_h), spec=spec)
        self.assertTrue(res["ok"], f"Gate failed: {res['gate_reasons']}")
        self.assertLess(res["metrics"]["reproj_mean_px"], 0.6)
        self.assertLess(res["metrics"]["board_pos_std_mm"], 1.2)

        t_wc_est = np.asarray(res["cam_in_ee_tf"], dtype=np.float64)
        trans_err = float(np.linalg.norm(t_wc_est[:3, 3] - t_wc_true[:3, 3]))
        self.assertLess(trans_err, 3.0, f"T_wrist_cam translation error too large: {trans_err:.2f} mm")
        self.assertLessEqual(abs(res["depth_z_bias_mm"] - true_depth_bias_mm), 3.0)
        self.assertLessEqual(abs(res["depth_z_bias_mm"]), 4.0)

        # 验证动态单应合成在任意扫描位下精度 < 1.5mm
        scan_ticks = poses[3]["ticks"]
        t_bw_scan = np.asarray(kinematics.fk_wrist_tf_ticks(scan_ticks), dtype=np.float64).reshape(4, 4)
        t_bw_scan[:3, 3] *= 1000.0
        t_bc_scan = t_bw_scan @ t_wc_est
        h_mat, rf = synthesize_homography_from_6dof(
            res["camera_matrix"],
            res["dist_coeffs"],
            t_bc_scan,
            res["board_plane_base"],
            (img_w, img_h),
        )
        # 在板面上随机取真值点投影到图像，再经单应反算，校验误差 < 1.5mm
        t_cb_scan = _se3_inv(t_wc_true) @ _se3_inv(t_bw_scan) @ t_bb_true
        p_cam_test = (all_obj @ t_cb_scan[:3, :3].T) + t_cb_scan[:3, 3]
        p_base_test = (all_obj @ t_bb_true[:3, :3].T) + t_bb_true[:3, 3]
        uv_test = _project_points_pinhole_dist(p_cam_test, K_true, dist_true)
        xy_errs = []
        for (u_i, v_i), (x_t, y_t, _z_t) in zip(uv_test, p_base_test):
            if 20 <= u_i <= img_w - 20 and 20 <= v_i <= img_h - 20:
                x_p, y_p = pixel_to_robot_xy(h_mat, u_i, v_i, residual_field=rf)
                xy_errs.append(math.hypot(x_p - x_t, y_p - y_t))
        self.assertGreater(len(xy_errs), 10)
        self.assertLess(float(np.mean(xy_errs)), 1.5)

    def test_sag_decoupling_and_tilted_desk_ransac(self) -> None:
        # 1. 在水平桌面上用 2 点（近 180mm / 远 291mm）模拟用户实测 +11.2mm 径向下垂
        flat_phys_plane = [0.0, 0.0, -94.0]
        sag = fit_sag_model_from_touches(
            [
                {"slot": "near", "x_mm": 180.0, "y_mm": 0.0, "z_mm": -93.8},
                {"slot": "far", "x_mm": 291.0, "y_mm": 0.0, "z_mm": -82.6},
            ],
            physical_table_plane=flat_phys_plane,
        )
        self.assertTrue(sag["calibrated"])
        self.assertAlmostEqual(sag["k_sag"], 0.1009, delta=0.005)
        self.assertAlmostEqual(eval_sag_dz_mm(sag, 180.0, 0.0), 0.2, delta=0.2)
        self.assertAlmostEqual(eval_sag_dz_mm(sag, 291.0, 0.0), 11.4, delta=0.2)

        # 2. 换到一张抬高 +20mm 且前倾 4° 的新桌面，模拟 D405 深度图（含 25% 高大障碍物）
        tilt_a = -math.tan(math.radians(4.0))
        tilt_b = math.tan(math.radians(1.5))
        tilt_c = -62.0  # 比旧桌整体更高且明显倾斜
        true_new_plane = [tilt_a, tilt_b, tilt_c]

        img_w, img_h = 640, 480
        K = np.array([[425.0, 0.0, 320.0], [0.0, 425.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.zeros(5, dtype=np.float64)
        poses = generate_charuco_capture_poses(dict(kinematics.SAFE_HOME_TICKS))
        scan_ticks = poses[0]["ticks"]
        t_bw = np.asarray(kinematics.fk_wrist_tf_ticks(scan_ticks), dtype=np.float64).reshape(4, 4)
        t_bw[:3, 3] *= 1000.0
        t_bc = t_bw @ _make_true_t_wc()
        r_c2b = t_bc[:3, :3]
        c_base = t_bc[:3, 3]

        # 射线求交生成全图深度，并在中央 22% 区域放置一个 +70mm 高的箱子
        us = np.arange(img_w, dtype=np.float64)
        vs = np.arange(img_h, dtype=np.float64)
        gu, gv = np.meshgrid(us, vs)
        xn = (gu - 320.0) / 425.0
        yn = (gv - 240.0) / 425.0
        rays_c = np.stack([xn, yn, np.ones_like(xn)], axis=-1)
        rays_b = rays_c @ r_c2b.T
        num = tilt_a * c_base[0] + tilt_b * c_base[1] + tilt_c - c_base[2]
        denom = rays_b[:, :, 2] - tilt_a * rays_b[:, :, 0] - tilt_b * rays_b[:, :, 1]
        t_hit = num / np.where(np.abs(denom) < 1e-6, 1e-6, denom)
        z_cam = np.where((t_hit > 80.0) & (t_hit < 620.0), t_hit, 0.0)
        # 在图像中部放一个高度 +70mm 的箱子（减小相机深度约 70mm）
        z_cam[140:320, 200:440] = np.maximum(80.0, z_cam[140:320, 200:440] - 70.0)
        rng = np.random.default_rng(7)
        noise = rng.normal(0.0, 0.8, size=z_cam.shape)
        depth_u16 = np.clip(np.round((z_cam + noise) / 0.1), 0, 65535).astype(np.uint16)
        depth_u16[z_cam <= 0.0] = 0

        t0 = time.perf_counter()
        ransac_res = fit_live_table_plane_ransac(
            depth_u16,
            0.1,
            K,
            dist,
            t_bc,
            calib_image_size=(img_w, img_h),
            curr_ticks=scan_ticks,
        )
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        self.assertTrue(ransac_res["ok"], f"RANSAC failed: {ransac_res}")
        self.assertLess(elapsed_ms, 150.0)
        est_plane = ransac_res["physical_table_plane"]
        # 校验拟合的物理平面在工作区中心和远端误差 < 1.5mm
        for tx, ty in ((180.0, 0.0), (240.0, 50.0), (290.0, -40.0)):
            z_true = tilt_a * tx + tilt_b * ty + tilt_c
            z_est = eval_table_z(est_plane, tx, ty)
            self.assertLess(abs(z_est - z_true), 1.5)

        # 3. 叠加原有 2 点下垂曲线到新倾斜桌面，验证新桌面近/远端下探指令 Z 同时吸收倾角与下垂
        eff_plane, _ = combine_physical_plane_with_sag(est_plane, sag)
        z_eff_far = eval_table_z(eff_plane, 291.0, 0.0)
        z_expected_far = (tilt_a * 291.0 + tilt_c) + eval_sag_dz_mm(sag, 291.0, 0.0)
        self.assertLess(abs(z_eff_far - z_expected_far), 1.0)

        # 4. 验证 refresh_6dof_calib_for_pose 修改 scan_ticks 后无需重标即可合成新单应
        calib_v2 = {
            "version": "v2_6dof",
            "calibrated": True,
            "image_width": img_w,
            "image_height": img_h,
            "camera_matrix": K.tolist(),
            "dist_coeffs": dist.tolist(),
            "cam_in_ee_tf": _make_true_t_wc().tolist(),
            "physical_table_plane": est_plane,
            "sag_model": sag,
        }
        refreshed = refresh_6dof_calib_for_pose(calib_v2, scan_ticks=poses[1]["ticks"])
        self.assertIsNotNone(refreshed.get("homography"))
        self.assertIsNotNone(refreshed.get("table_plane"))

    def test_charuco_detect_synthetic_board_and_watchdog_drift(self) -> None:
        import cv2  # type: ignore[import-not-found]

        spec = CharucoBoardSpec()
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        board = cv2.aruco.CharucoBoard((spec.cols, spec.rows), spec.square_mm, spec.marker_mm, d)
        img = board.generateImage((640, 480), marginSize=25, borderBits=1)
        det = detect_charuco_corners(img, spec=spec)
        self.assertTrue(det["found"])
        self.assertEqual(det["corner_count"], 40)

        # 测试固定爪漂移 Watchdog：构造底部明显几何轮廓，零平移无告警，平移 14px 触发告警
        base_img = np.full((480, 640, 3), 180, dtype=np.uint8)
        cv2.fillPoly(base_img, [np.array([[220, 480], [275, 360], [320, 365], [305, 480]])], (25, 25, 28))
        cv2.fillPoly(base_img, [np.array([[370, 480], [395, 370], [435, 375], [445, 480]])], (30, 30, 34))
        _, jpg_base = cv2.imencode(".jpg", base_img)
        wd = capture_jaw_watchdog_template(jpg_base.tobytes())
        self.assertIsNotNone(wd)

        chk_same = check_jaw_watchdog_drift(jpg_base.tobytes(), wd)
        self.assertTrue(chk_same["checked"])
        self.assertFalse(chk_same["drifted"])
        self.assertLess(chk_same["shift_px"], 2.0)

        # 模拟支架被碰导致整个画面向右偏移 14px、向下偏移 6px
        M = np.float32([[1, 0, 14], [0, 1, 6]])
        bumped = cv2.warpAffine(base_img, M, (640, 480), borderValue=(180, 180, 180))
        _, jpg_bump = cv2.imencode(".jpg", bumped)
        chk_bump = check_jaw_watchdog_drift(jpg_bump.tobytes(), wd)
        self.assertTrue(chk_bump["checked"])
        self.assertTrue(chk_bump["drifted"])
        self.assertGreater(chk_bump["shift_px"], 10.0)

    def test_v2_6dof_vision_rgbd_and_router_endpoints(self) -> None:
        from unittest.mock import patch

        from so101.api.routers.calibration import (
            SagRecordRequest,
            api_rollback_calibration,
            download_charuco_board_pdf,
            record_sag_touch_point,
            reset_sag_model,
        )
        from so101.domain.rgbd_perception import build_scan_depth_geometry
        from so101.domain.vision import check_handeye_reprojection, estimate_scan_camera_pos_mm
        from so101.services.calibration_service import (
            CALIB_BACKUP_SETTING_KEY,
            CALIB_SETTING_KEY,
            _default_calib,
        )

        # 1. 验证 A4 标定板 PDF 下载接口直接可读且为有效 PDF
        pdf_resp = download_charuco_board_pdf()
        self.assertEqual(pdf_resp.media_type, "application/pdf")
        self.assertTrue(pdf_resp.body.startswith(b"%PDF"))

        # 2. 构造内存 settings 替身，测试 6-DoF 标定 -> 2 点下垂拟合 -> 回滚旧标定全链路
        mem_settings: dict[str, str] = {}

        def _fake_get(key: str, default: str | None = None) -> str | None:
            return mem_settings.get(key, default)

        def _fake_set(key: str, val: str) -> None:
            mem_settings[key] = val

        poses = generate_charuco_capture_poses(dict(kinematics.SAFE_HOME_TICKS))
        scan_ticks = {str(k): int(v) for k, v in poses[3]["ticks"].items()}
        K = [[425.0, 0.0, 320.0], [0.0, 425.0, 240.0], [0.0, 0.0, 1.0]]
        t_wc = _make_true_t_wc().tolist()
        cal_v2 = _default_calib()
        cal_v2.update(
            {
                "version": "v2_6dof",
                "calibrated": True,
                "finalized": True,
                "scan_ticks": scan_ticks,
                "camera_matrix": K,
                "dist_coeffs": [-0.08, 0.02, 0.0, 0.0, 0.0],
                "cam_in_ee_tf": t_wc,
                "board_plane_base": [0.0, 0.0, -94.0],
                "physical_table_plane": [0.0, 0.0, -94.0],
                "board_center_base_mm": [235.0, 0.0, -94.0],
                "depth_z_bias_mm": 4.2,
                "metrics": {"reproj_mean_px": 0.42, "board_pos_std_mm": 0.78},
            }
        )
        cal_v2 = refresh_6dof_calib_for_pose(cal_v2, scan_ticks=poses[3]["ticks"])

        # 验证 vision 与 rgbd_perception 直读 6-DoF 参数
        chk = check_handeye_reprojection(cal_v2)
        self.assertTrue(chk["ok"])
        geom = build_scan_depth_geometry(cal_v2)
        self.assertIsNotNone(geom)
        self.assertAlmostEqual(geom.fx, 425.0, places=2)
        self.assertAlmostEqual(geom.depth_z_bias_mm, 4.2, places=2)
        cam_pos = estimate_scan_camera_pos_mm(cal_v2, (0.0, 0.0, 0.0))
        self.assertGreater(cam_pos[2], 50.0)

        import json

        mem_settings[CALIB_SETTING_KEY] = json.dumps(cal_v2)
        legacy_backup = _default_calib()
        legacy_backup.update({"version": "v1_homography", "calibrated": True, "finalized": True, "surface_z_mm": -90.0})
        mem_settings[CALIB_BACKUP_SETTING_KEY] = json.dumps(legacy_backup)

        near_pose = {"x_mm": 180.0, "y_mm": 0.0, "z_mm": -93.8, "pitch_deg": 86.0, "roll_deg": 0.0}
        far_pose = {"x_mm": 291.0, "y_mm": 0.0, "z_mm": -82.6, "pitch_deg": 85.0, "roll_deg": 0.0}
        fake_ticks = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: kinematics.gripper_close_tick()}

        with (
            patch("so101.services.calibration_service.settings_repo.get", side_effect=_fake_get),
            patch("so101.services.calibration_service.settings_repo.set", side_effect=_fake_set),
            patch("so101.api.routers.calibration.runtime.get_servo_ticks", return_value=fake_ticks),
            patch("so101.api.routers.calibration.runtime.teach_mode", return_value=True),
            patch("so101.api.routers.calibration.kinematics.fk_ticks", side_effect=[near_pose, far_pose, near_pose]),
        ):
            r1 = record_sag_touch_point(SagRecordRequest(slot="near"))
            self.assertTrue(r1["ok"])
            self.assertFalse(r1["fitted"])
            r2 = record_sag_touch_point(SagRecordRequest(slot="far"))
            self.assertTrue(r2["ok"])
            self.assertTrue(r2["fitted"])
            self.assertTrue(r2["sag_model"]["calibrated"])
            self.assertAlmostEqual(r2["sag_model"]["k_sag"], 0.1009, delta=0.005)

            r_reset = reset_sag_model()
            self.assertFalse(r_reset["calibration"]["sag_model"]["calibrated"])

            rb = api_rollback_calibration()
            self.assertTrue(rb["ok"])
            self.assertEqual(rb["calibration"]["version"], "v1_homography")

    def test_auto_6dof_background_thread_starts_and_aborts_cleanly(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        from so101.services.calibration_service import (
            abort_auto_6dof_calib,
            get_auto_6dof_status,
            start_auto_6dof_calib,
        )

        fake_ticks = dict(kinematics.SAFE_HOME_TICKS)
        fake_mr = SimpleNamespace(aborted=False, achieved_ticks=fake_ticks, elapsed_s=0.05)

        with (
            patch("so101.services.calibration_service.runtime.teach_mode", return_value=False),
            patch("so101.services.calibration_service.runtime.get_servo_ticks", return_value=fake_ticks),
            patch("so101.services.calibration_service.runtime.bus", return_value=object()),
            patch("so101.services.calibration_service.runtime.health_snapshot", return_value={"level": "ok"}),
            patch("so101.services.calibration_service.settings_repo.get", return_value="/dev/video4"),
            patch("so101.services.calibration_service.depth_hub.acquire_keepalive", return_value="tok-1"),
            patch("so101.services.calibration_service.depth_hub.release_keepalive") as mock_rel,
            patch("so101.services.calibration_service.depth_hub.status_for_rgb", return_value={"available": False}),
            patch("so101.services.calibration_service.camera_hub.get_camera_params_for_device", return_value=("/dev/video4", 640, 480, 0)),
            patch("so101.services.calibration_service.camera_hub.current_seq", return_value=1),
            patch("so101.services.calibration_service.camera_hub.capture_fresh_jpeg", side_effect=RuntimeError("mock_cam")),
            patch("so101.services.calibration_service.motion.execute_cartesian_path", return_value=fake_mr),
            patch("so101.services.calibration_service._wait_servo_settled", return_value=fake_ticks),
        ):
            st = start_auto_6dof_calib("u_test_auto6dof")
            self.assertIn(st["status"], ("running", "failed"))
            # 等待后台线程推进至少 1 个视角或结束（证明 run_in_user_context 正确启动不报错）
            deadline = time.time() + 4.0
            final = st
            while time.time() < deadline:
                final = get_auto_6dof_status("u_test_auto6dof")
                if final["status"] in ("failed", "done", "aborted"):
                    break
                if final["current_idx"] >= 2:
                    abort_auto_6dof_calib("u_test_auto6dof")
                time.sleep(0.05)
            self.assertIn(final["status"], ("aborted", "failed"))
            self.assertGreaterEqual(final["current_idx"], 1)
            mock_rel.assert_called_once_with("tok-1")

    def test_auto_recovers_printed_board_scale_and_prunes_outlier_poses(self) -> None:
        poses = generate_charuco_capture_poses(dict(kinematics.SAFE_HOME_TICKS))
        spec = CharucoBoardSpec()
        true_print_scale = 0.93  # 模拟打印机"适应页面"缩小至 93%（27.9mm 方格）
        xs = np.arange(1, spec.cols, dtype=np.float64) * spec.square_mm
        ys = np.arange(1, spec.rows, dtype=np.float64) * spec.square_mm
        gx, gy = np.meshgrid(xs, ys)
        nominal_obj = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=np.float64)])
        actual_obj = nominal_obj * true_print_scale

        img_w, img_h = 640, 480
        K_true = np.array([[425.0, 0.0, 322.0], [0.0, 425.0, 238.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.06, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)
        t_wc_true = _make_true_t_wc()
        t_bb_true = _make_true_board_tf(tilt_x_deg=1.0, tilt_y_deg=-0.5, z_mm=-92.0)

        rng = np.random.default_rng(123)
        observations: list[dict] = []
        for idx_p, p in enumerate(poses):
            wtf = np.asarray(kinematics.fk_wrist_tf_ticks(p["ticks"]), dtype=np.float64).reshape(4, 4)
            wtf[:3, 3] *= 1000.0
            # 对第 2 个视角注入 14mm 底座晃动离群扰动
            wtf_phys = wtf.copy()
            if idx_p == 2:
                wtf_phys[0, 3] += 14.0
                wtf_phys[2, 3] -= 8.0
            t_cb = _se3_inv(t_wc_true) @ _se3_inv(wtf_phys) @ t_bb_true
            p_cam = (actual_obj @ t_cb[:3, :3].T) + t_cb[:3, 3]
            uv = _project_points_pinhole_dist(p_cam, K_true, dist_true)
            in_view = (
                (p_cam[:, 2] > 70.0)
                & (uv[:, 0] >= 10.0)
                & (uv[:, 0] <= img_w - 10.0)
                & (uv[:, 1] >= 10.0)
                & (uv[:, 1] <= img_h - 10.0)
            )
            idx = np.nonzero(in_view)[0]
            if idx.size < 10:
                continue
            observations.append(
                {
                    "corners": uv[idx] + rng.normal(0.0, 0.25, size=(idx.size, 2)),
                    "corner_ids": idx.astype(np.int32),
                    "obj_points": nominal_obj[idx],  # 故意传入标称 30mm，检验自动反算 0.93 缩放比
                    "wrist_tf_mm": wtf,
                }
            )

        res = solve_handeye_6dof(observations, image_size=(img_w, img_h), spec=spec)
        self.assertTrue(res["ok"], f"Gate failed: {res['gate_reasons']}")
        self.assertAlmostEqual(res["board_scale"], true_print_scale, delta=0.025)
        self.assertLess(res["metrics"]["reproj_mean_px"], 0.9)
        self.assertLess(res["metrics"]["board_pos_std_mm"], 1.8)
        t_wc_est = np.asarray(res["cam_in_ee_tf"], dtype=np.float64)
        self.assertLess(float(np.linalg.norm(t_wc_est[:3, 3] - t_wc_true[:3, 3])), 3.0)

    def test_3point_plane_offset_and_live_pixel_projection(self) -> None:
        from so101.domain.handeye_6dof import project_pixel_at_ticks

        # 物理平面存在 8° X 侧倾 + 3.6° Y 侧倾，真实桌面近水平（z=-97mm）
        phys_0 = [0.145, 0.063, -114.0]
        samples = [
            {"slot": "near_left", "x_mm": 182.0, "y_mm": 55.0, "z_mm": -97.5},
            {"slot": "near_right", "x_mm": 182.0, "y_mm": -55.0, "z_mm": -97.8},
            {"slot": "far", "x_mm": 266.0, "y_mm": 0.0, "z_mm": -96.2},
        ]
        sag = fit_sag_model_from_touches(samples, physical_table_plane=phys_0)
        self.assertIsNotNone(sag.get("plane_offset"))

        # 1. 原桌面左右两端均应与真实触板平面误差 < 0.2mm（彻底消除左右高度落差）
        eff_same, _ = combine_physical_plane_with_sag(phys_0, sag)
        self.assertAlmostEqual(eval_table_z(eff_same, 182.0, -110.0), -97.95, delta=0.3)
        self.assertAlmostEqual(eval_table_z(eff_same, 182.0, 110.0), -97.35, delta=0.3)

        # 2. 换到升高 +18mm 且倾斜 +0.04*x 的新桌面，实时增量应 100% 保留
        phys_new = [phys_0[0] + 0.04, phys_0[1], phys_0[2] + 18.0]
        eff_new, _ = combine_physical_plane_with_sag(phys_new, sag)
        self.assertAlmostEqual(
            eval_table_z(eff_new, 240.0, -60.0) - eval_table_z(eff_same, 240.0, -60.0),
            0.04 * 240.0 + 18.0,
            delta=0.2,
        )

        # 3. 验证 project_pixel_at_ticks 在任意上方位姿下都能准确反投影到物理桌面点
        seed = {sid: kinematics.POSITION_CENTER for sid in range(1, 7)}
        poses = generate_charuco_capture_poses(seed)
        pose_live = poses[5]["ticks"]
        K = np.array([[410.0, 0.0, 320.0], [0.0, 410.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        t_wc = _make_true_t_wc()
        t_bw = np.asarray(kinematics.fk_wrist_tf_ticks(pose_live), dtype=np.float64).reshape(4, 4)
        t_bw[:3, 3] *= 1000.0
        t_bc = t_bw @ t_wc
        p_world = np.array([225.0, -30.0, eval_table_z(phys_0, 225.0, -30.0)], dtype=np.float64)
        p_cam = (_se3_inv(t_bc)[:3, :3] @ p_world) + _se3_inv(t_bc)[:3, 3]
        uv = _project_points_pinhole_dist(p_cam.reshape(1, 3), K, np.zeros(5))[0]
        cal = {
            "version": "v2_6dof",
            "calibrated": True,
            "camera_matrix": K.tolist(),
            "dist_coeffs": [0.0] * 5,
            "cam_in_ee_tf": t_wc.tolist(),
            "physical_table_plane": phys_0,
            "table_plane": eff_same,
            "sag_model": sag,
        }
        px, py, pz = project_pixel_at_ticks(cal, float(uv[0]), float(uv[1]), pose_live)
        self.assertAlmostEqual(px, 225.0, delta=0.5)
        self.assertAlmostEqual(py, -30.0, delta=0.5)
        self.assertAlmostEqual(pz, eval_table_z(eff_same, 225.0, -30.0), delta=0.5)

    def test_16dof_joint_offset_self_calibration_on_tilted_desk(self) -> None:
        from so101.domain.handeye_6dof import _so3_exp

        spec = CharucoBoardSpec()
        seed = {sid: kinematics.POSITION_CENTER for sid in range(1, 7)}
        poses = generate_charuco_capture_poses(seed)
        self.assertGreaterEqual(len(poses), 12)

        true_scale = 0.97
        xs = np.arange(1, spec.cols, dtype=np.float64) * spec.square_mm
        ys = np.arange(1, spec.rows, dtype=np.float64) * spec.square_mm
        gx, gy = np.meshgrid(xs, ys)
        obj_nom = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=np.float64)])
        obj_real = obj_nom * true_scale

        img_w, img_h = 640, 480
        K_true = np.array([[415.0, 0.0, 320.0], [0.0, 415.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.04, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)
        t_wc_true = _make_true_t_wc()
        t_bb_true = _make_true_board_tf(tilt_x_deg=3.2, tilt_y_deg=-1.5, z_mm=-96.0)
        dj_true = np.array([0.0, -2.0, 5.0, 3.0, 0.0], dtype=np.float64)

        rng = np.random.default_rng(2026)
        observations: list[dict] = []
        for p in poses:
            tk = p["ticks"]
            q_fk = np.array([kinematics.joint_tick_to_deg(s, tk[s]) for s in range(1, 6)], dtype=np.float64)
            q_tr = q_fk + dj_true
            w_fk = np.asarray(kinematics.fk_wrist_tf_deg(q_fk.tolist()), dtype=np.float64).reshape(4, 4)
            w_fk[:3, 3] *= 1000.0
            w_tr = np.asarray(kinematics.fk_wrist_tf_deg(q_tr.tolist()), dtype=np.float64).reshape(4, 4)
            w_tr[:3, 3] *= 1000.0
            t_cb = _se3_inv(t_wc_true) @ _se3_inv(w_tr) @ t_bb_true
            p_cam = (obj_real @ t_cb[:3, :3].T) + t_cb[:3, 3]
            uv = _project_points_pinhole_dist(p_cam, K_true, dist_true)
            in_view = (
                (p_cam[:, 2] > 70.0)
                & (uv[:, 0] >= 8.0)
                & (uv[:, 0] <= img_w - 8.0)
                & (uv[:, 1] >= 8.0)
                & (uv[:, 1] <= img_h - 8.0)
            )
            idx = np.nonzero(in_view)[0]
            if idx.size < 10:
                continue
            # 合成配对 D405 角点深度图
            d_u16 = np.zeros((img_h, img_w), dtype=np.uint16)
            for (u_i, v_i), z_i in zip(uv[idx], p_cam[idx, 2]):
                iu, iv = int(round(float(u_i))), int(round(float(v_i)))
                if 2 <= iu < img_w - 2 and 2 <= iv < img_h - 2:
                    d_u16[iv - 2 : iv + 3, iu - 2 : iu + 3] = int(round((float(z_i) + float(rng.normal(0.0, 1.0))) * 10.0))
            observations.append(
                {
                    "corners": uv[idx] + rng.normal(0.0, 0.25, size=(idx.size, 2)),
                    "corner_ids": idx.astype(np.int32),
                    "obj_points": obj_nom[idx],
                    "wrist_tf_mm": w_fk,
                    "q_deg": q_fk.tolist(),
                    "depth_u16": d_u16,
                    "depth_scale_mm": 0.1,
                }
            )

        res = solve_handeye_6dof(observations, image_size=(img_w, img_h), spec=spec)
        self.assertTrue(res["ok"], f"Gate failed: {res['gate_reasons']}")
        dq = res["joint_offset_delta_deg"]
        self.assertAlmostEqual(dq["2"], -2.0, delta=0.8)
        self.assertAlmostEqual(dq["3"], 5.0, delta=0.8)
        self.assertAlmostEqual(dq["4"], 3.0, delta=0.8)
        self.assertLess(res["metrics"]["reproj_mean_px"], 0.8)
        t_wc_est = np.asarray(res["cam_in_ee_tf"], dtype=np.float64)
        self.assertLess(float(np.linalg.norm(t_wc_est[:3, 3] - t_wc_true[:3, 3])), 6.0)
        true_center_local = np.array(
            [0.5 * (spec.cols - 2) * spec.square_mm * true_scale, 0.5 * (spec.rows - 2) * spec.square_mm * true_scale, 0.0],
            dtype=np.float64,
        )
        true_center_world = (t_bb_true[:3, :3] @ true_center_local) + t_bb_true[:3, 3]
        self.assertAlmostEqual(res["board_center_base_mm"][2], float(true_center_world[2]), delta=3.5)

    def test_16dof_rejects_nullspace_drift_under_realistic_servo_backlash(self) -> None:
        from unittest.mock import patch

        spec = CharucoBoardSpec()
        xs = np.arange(1, spec.cols, dtype=np.float64) * spec.square_mm
        ys = np.arange(1, spec.rows, dtype=np.float64) * spec.square_mm
        gx, gy = np.meshgrid(xs, ys)
        obj_nom = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=np.float64)])
        obj_real = obj_nom * 0.97

        img_w, img_h = 640, 480
        K_true = np.array([[415.0, 0.0, 320.0], [0.0, 415.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.04, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)
        t_wc_true = _make_true_t_wc()
        t_bb_true = _make_true_board_tf(tilt_x_deg=0.5, tilt_y_deg=-0.3, z_mm=-115.0)

        with patch.object(kinematics.fk, "get_arm_joint_calib", return_value={s: (1, 0.0) for s in range(1, 6)}):
            seed = {sid: kinematics.POSITION_CENTER for sid in range(1, 7)}
            poses = generate_charuco_capture_poses(seed)
            for dj_true in ([0.0, 0.0, 0.0, 0.0, 0.0], [0.0, -2.0, 10.5, -1.3, 0.0]):
                rng = np.random.default_rng(42)
                observations: list[dict] = []
                for p in poses:
                    tk = p["ticks"]
                    q_fk = np.array([kinematics.joint_tick_to_deg(s, tk[s]) for s in range(1, 6)], dtype=np.float64)
                    q_tr = q_fk + np.asarray(dj_true, dtype=np.float64) + rng.normal(0.0, 0.30, size=5)
                    w_fk = np.asarray(kinematics.fk_wrist_tf_deg(q_fk.tolist()), dtype=np.float64).reshape(4, 4)
                    w_fk[:3, 3] *= 1000.0
                    w_tr = np.asarray(kinematics.fk_wrist_tf_deg(q_tr.tolist()), dtype=np.float64).reshape(4, 4)
                    w_tr[:3, 3] *= 1000.0
                    t_cb = _se3_inv(t_wc_true) @ _se3_inv(w_tr) @ t_bb_true
                    p_cam = (obj_real @ t_cb[:3, :3].T) + t_cb[:3, 3]
                    uv = _project_points_pinhole_dist(p_cam, K_true, dist_true)
                    idx = np.nonzero(
                        (p_cam[:, 2] > 70.0)
                        & (uv[:, 0] >= 8.0)
                        & (uv[:, 0] <= img_w - 8.0)
                        & (uv[:, 1] >= 8.0)
                        & (uv[:, 1] <= img_h - 8.0)
                    )[0]
                    if idx.size < 10:
                        continue
                    observations.append(
                        {
                            "corners": uv[idx] + rng.normal(0.0, 0.35, size=(idx.size, 2)),
                            "corner_ids": idx.astype(np.int32),
                            "obj_points": obj_nom[idx],
                            "wrist_tf_mm": w_fk,
                            "q_deg": q_fk.tolist(),
                        }
                    )
                res = solve_handeye_6dof(observations, image_size=(img_w, img_h), spec=spec)
                self.assertEqual(res["joint_offset_delta_deg"], {"2": 0.0, "3": 0.0, "4": 0.0})

    def test_fit_sag_model_flags_large_near_reach_posture_offset(self) -> None:
        phys_plane = [0.0, 0.0, -102.0]
        bad_sag = fit_sag_model_from_touches(
            [
                {"slot": "near_left", "x_mm": 182.0, "y_mm": 20.0, "z_mm": -115.7},
                {"slot": "near_right", "x_mm": 182.0, "y_mm": -90.0, "z_mm": -115.6},
                {"slot": "far", "x_mm": 290.0, "y_mm": -35.0, "z_mm": -116.2},
            ],
            physical_table_plane=phys_plane,
        )
        self.assertIn("姿态校准", bad_sag["posture_warning"])

        good_sag = fit_sag_model_from_touches(
            [
                {"slot": "near_left", "x_mm": 182.0, "y_mm": 20.0, "z_mm": -103.5},
                {"slot": "near_right", "x_mm": 182.0, "y_mm": -90.0, "z_mm": -103.8},
                {"slot": "far", "x_mm": 290.0, "y_mm": -35.0, "z_mm": -100.5},
            ],
            physical_table_plane=phys_plane,
        )
        self.assertEqual(good_sag["posture_warning"], "")



    def test_14dof_closed_loop_j4_touch_refinement(self) -> None:
        from unittest.mock import patch
        from so101.domain.handeye_6dof import refine_handeye_j4_with_near_touches

        spec = CharucoBoardSpec()
        xs = np.arange(1, spec.cols, dtype=np.float64) * spec.square_mm
        ys = np.arange(1, spec.rows, dtype=np.float64) * spec.square_mm
        gx, gy = np.meshgrid(xs, ys)
        obj_nom = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=np.float64)])
        true_scale = 0.96
        obj_real = obj_nom * true_scale

        img_w, img_h = 640, 480
        K_true = np.array([[395.8, 0.0, 313.5], [0.0, 395.1, 239.8], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.045, 0.037, 0.0, 0.0, 0.0], dtype=np.float64)
        t_wc_true = _make_true_t_wc()
        t_bb_true = _make_true_board_tf(tilt_x_deg=0.0, tilt_y_deg=0.0, z_mm=-97.0)
        tip_tf = np.asarray(kinematics.get_tcp_tip_tf(), dtype=np.float64).reshape(4, 4)
        tip_tf[:3, 3] *= 1000.0

        with patch.object(kinematics.fk, "get_arm_joint_calib", return_value={s: (1, 0.0) for s in range(1, 6)}):
            poses = generate_charuco_capture_poses({1: 2106, 2: 1569, 3: 2268, 4: 3121, 5: 2029, 6: 1426})
            dq4_true = -2.8
            rng = np.random.default_rng(19)
            obs = []
            for p in poses:
                q_sw = [kinematics.joint_tick_to_deg(s, p["ticks"][s]) for s in range(1, 6)]
                q_rl = [q_sw[0], q_sw[1], q_sw[2], q_sw[3] + dq4_true, q_sw[4]]
                w_sw = np.asarray(kinematics.fk_wrist_tf_deg(q_sw), dtype=np.float64).reshape(4, 4)
                w_sw[:3, 3] *= 1000.0
                w_rl = np.asarray(kinematics.fk_wrist_tf_deg(q_rl), dtype=np.float64).reshape(4, 4)
                w_rl[:3, 3] *= 1000.0
                t_cb = _se3_inv(t_wc_true) @ _se3_inv(w_rl) @ t_bb_true
                p_cam = (obj_real @ t_cb[:3, :3].T) + t_cb[:3, 3]
                uv = _project_points_pinhole_dist(p_cam, K_true, dist_true) + rng.normal(0.0, 0.25, (len(obj_nom), 2))
                obs.append({
                    "corners": uv,
                    "corner_ids": np.arange(len(obj_nom), dtype=np.int32),
                    "obj_points": obj_nom,
                    "wrist_tf_mm": w_sw,
                    "q_deg": q_sw,
                    "corner_depths_mm": p_cam[:, 2].copy(),
                })
            near_qs = []
            for tx, ty in ((182.0, 60.0), (182.0, -40.0)):
                lo, hi = -130.0, -70.0
                q_best = None
                for _ in range(18):
                    mid = 0.5 * (lo + hi)
                    sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, mid, preferred_pitch_deg=90.0, roll_deg=0.0)
                    if sol is None:
                        lo = mid
                        continue
                    q_sw = [kinematics.joint_tick_to_deg(s, sol[s]) for s in range(1, 6)]
                    q_rl = [q_sw[0], q_sw[1], q_sw[2], q_sw[3] + dq4_true, q_sw[4]]
                    w_rl = np.asarray(kinematics.fk_wrist_tf_deg(q_rl), dtype=np.float64).reshape(4, 4)
                    w_rl[:3, 3] *= 1000.0
                    z_rl = float((w_rl @ tip_tf)[2, 3])
                    q_best = q_sw
                    if z_rl < -96.0:
                        lo = mid
                    else:
                        hi = mid
                assert q_best is not None
                near_qs.append(q_best)

            sol_13 = solve_handeye_6dof(obs, image_size=(img_w, img_h), spec=spec, return_views=True)
            ref = refine_handeye_j4_with_near_touches(
                sol_13["_kept_views"],
                near_qs,
                sol_13["camera_matrix"],
                sol_13["dist_coeffs"],
                sol_13["cam_in_ee_tf"],
                sol_13["board_in_base_tf"],
                s_board_init=float(sol_13["board_scale"]),
                spec=spec,
            )
            self.assertTrue(ref["ok"])
            self.assertAlmostEqual(ref["dq4_deg"], dq4_true, delta=0.8)
            self.assertLess(ref["board_tilt_deg"], 2.0)
            self.assertLess(ref["reproj_mean_px"], 1.0)


if __name__ == "__main__":
    unittest.main()
