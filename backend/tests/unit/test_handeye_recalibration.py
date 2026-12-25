from __future__ import annotations

import json
import unittest
from unittest.mock import patch

from so101.api.routers import calibration as calib_router
from so101.services import calibration_service as calib_svc


class HandeyeRecalibrationTests(unittest.TestCase):
    def test_capture_clears_stale_points_but_keeps_scan_ticks(self) -> None:
        store: dict[str, str] = {}
        old = calib_svc._default_calib()
        old["scan_ticks"] = {"1": 2048, "2": 1680, "3": 2100, "4": 3100, "5": 2048, "6": 1500}
        old["calibrated"] = True
        old["mean_error_mm"] = 1.68
        old["check_error_mm"] = 5.61
        old["homography"] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        for pid in calib_svc.POINT_IDS:
            old["points"][pid] = {"u": 100.0, "v": 200.0, "x_mm": 250.0, "y_mm": 0.0, "z_mm": -95.0}
        store[calib_svc.CALIB_SETTING_KEY] = json.dumps(old)
        store["camera_device"] = "/dev/video0"

        with (
            patch.object(calib_router, "CAMERA_GST", "/usr/bin/gst-launch-1.0"),
            patch.object(calib_router.camera_hub, "capture_fresh_jpeg", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(calib_router.runtime, "get_servo_ticks", return_value={1: 2048, 2: 1680, 3: 2100, 4: 3100, 5: 2048, 6: 1500}),
            patch.object(calib_router.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(calib_svc.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(calib_svc.settings_repo, "set", side_effect=lambda k, v: store.__setitem__(k, v)),
        ):
            res = calib_router.capture_calibration_image()

        self.assertTrue(res["ok"])
        saved = res["calibration"]
        self.assertEqual(saved["scan_ticks"], old["scan_ticks"])
        self.assertFalse(saved["calibrated"])
        self.assertIsNone(saved["homography"])
        self.assertIsNone(saved["mean_error_mm"])
        self.assertIsNone(saved["check_error_mm"])
        for pid in calib_svc.POINT_IDS:
            pt = saved["points"][pid]
            self.assertIsNone(pt["u"])
            self.assertIsNone(pt["v"])
            self.assertIsNone(pt["x_mm"])
            self.assertIsNone(pt["y_mm"])
            self.assertIsNone(pt["z_mm"])

    def test_diagnostics_reports_p0_delta_and_backlash_advice(self) -> None:
        calib = calib_svc._default_calib()
        calib["points"] = {
            "P1": {"u": 221.47, "v": 263.63, "x_mm": 223.3, "y_mm": 62.9, "z_mm": -96.3},
            "P2": {"u": 411.30, "v": 260.92, "x_mm": 217.8, "y_mm": -115.4, "z_mm": -97.3},
            "P3": {"u": 220.56, "v": 147.02, "x_mm": 326.7, "y_mm": 59.1, "z_mm": -94.7},
            "P4": {"u": 408.59, "v": 147.02, "x_mm": 319.8, "y_mm": -119.1, "z_mm": -93.0},
            "P0": {"u": 316.38, "v": 203.97, "x_mm": 273.5, "y_mm": -23.1, "z_mm": -93.6},
        }
        calib["check_error_mm"] = 5.61
        diag = calib_svc._compute_handeye_diagnostics(calib)
        self.assertIsNotNone(diag["p0_delta_mm"])
        self.assertAlmostEqual(diag["p0_delta_mm"]["dx_mm"], 1.26, places=1)
        self.assertAlmostEqual(diag["p0_delta_mm"]["dy_mm"], 5.46, places=1)
        joined = "\n".join(diag["warnings"])
        self.assertIn("ΔX=+1.3mm, ΔY=+5.5mm", joined)
        self.assertIn("回差", joined)

    def test_verify_goto_disables_gravity_trim_on_tabletop_and_caps_hover_floor(self) -> None:
        from types import SimpleNamespace

        calib = calib_svc._default_calib()
        calib["calibrated"] = True
        calib["surface_z_mm"] = -94.0
        calib["table_plane"] = [0.0, 0.0, -94.0]
        calib["record_roll_deg"] = 0.0
        # 构造身份映射：u -> x_mm, v -> y_mm
        calib["homography"] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        # 单个远端歪点 -84.0 比拟合桌面高 10 mm，悬停安全地板应受限不得把全局拉高 10 mm
        calib["points"]["P3"] = {"u": 250.0, "v": 0.0, "x_mm": 250.0, "y_mm": 0.0, "z_mm": -84.0}
        calib["points"]["P0"] = {"u": 220.0, "v": 0.0, "x_mm": 220.0, "y_mm": 0.0, "z_mm": -94.0}

        calls: list[dict] = []

        def fake_exec(bus, start_ticks, wps, **kwargs):
            calls.append(kwargs)
            return SimpleNamespace(
                achieved_ticks=wps[-1],
                achieved_pose={"x_mm": 220.0, "y_mm": 0.0, "z_mm": -94.0},
                elapsed_s=0.3,
                blocked=False,
                aborted=False,
            )

        fake_ticks = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 1500}
        with (
            patch.object(calib_router, "_load_calib", return_value=calib),
            patch.object(calib_router.runtime, "teach_mode", return_value=False),
            patch.object(calib_router.runtime, "bus", return_value=object()),
            patch.object(calib_router.runtime, "get_servo_ticks", return_value=fake_ticks),
            patch.object(calib_router.motion, "execute_cartesian_path", side_effect=fake_exec),
        ):
            # 1. 贴桌 +0mm：末段下降必须关闭 enable_gravity_trim 防顶死桌面
            calls.clear()
            res0 = calib_router.verify_goto_pixel(calib_router.VerifyGotoRequest(u=220.0, v=0.0, hover_mm=0.0))
            self.assertTrue(res0["ok"])
            self.assertFalse(calls[-1]["enable_gravity_trim"])

            # 2. 悬停 +15mm：末段开启 enable_gravity_trim，且预测 Z 受控在 -94 + 3 + 15 = -76 mm（不被 -84 拉到 -69 mm）
            calls.clear()
            res15 = calib_router.verify_goto_pixel(calib_router.VerifyGotoRequest(u=220.0, v=0.0, hover_mm=15.0))
            self.assertTrue(res15["ok"])
            self.assertTrue(calls[-1]["enable_gravity_trim"])
            self.assertLessEqual(res15["predicted"]["z_mm"], -75.5)

    def test_rbf_residual_field_eliminates_p0_error_and_decays_outside(self) -> None:
        from so101.domain.handeye import (
            compute_homography,
            evaluate_reprojection,
            fit_residual_field,
            pixel_to_robot_xy,
            shift_homography_xy,
            shift_residual_field_xy,
        )
        from so101.domain.vision import norm_pixel_to_robot_xyz

        # 真实 5 点非线性弯曲数据（ljh123 10:31 实测）
        uvs = [
            [205.2, 231.99],
            [437.51, 241.93],
            [209.72, 90.07],
            [443.84, 100.01],
            [324.52, 166.9],
        ]
        xys = [
            [218.4, 88.6],
            [200.5, -90.4],
            [323.3, 75.4],
            [306.6, -96.6],
            [260.5, -10.1],
        ]
        h5 = compute_homography(uvs, xys)
        raw_eval = evaluate_reprojection(h5, uvs, xys)
        self.assertGreater(raw_eval["mean_error_mm"], 1.0)

        rf = fit_residual_field(h5, uvs, xys)
        self.assertIsNotNone(rf)
        comp_eval = evaluate_reprojection(h5, uvs, xys, residual_field=rf)
        self.assertLess(comp_eval["mean_error_mm"], 0.15)
        self.assertLess(comp_eval["max_error_mm"], 0.25)

        # 远端外推点（距离标定板很远）应平滑衰减，不得发散
        xb_far, yb_far = pixel_to_robot_xy(h5, 50.0, 460.0)
        xc_far, yc_far = pixel_to_robot_xy(h5, 50.0, 460.0, residual_field=rf)
        self.assertLess(abs(xc_far - xb_far), 5.0)
        self.assertLess(abs(yc_far - yb_far), 5.0)

        # 平移残差场与单应矩阵后结果严格等于原预测 + (dx, dy)
        dx, dy = 3.5, -2.5
        h_s = shift_homography_xy(h5, dx, dy)
        rf_s = shift_residual_field_xy(rf, dx, dy)
        x0, y0 = pixel_to_robot_xy(h5, 324.52, 166.9, residual_field=rf)
        x1, y1 = pixel_to_robot_xy(h_s, 324.52, 166.9, residual_field=rf_s)
        self.assertAlmostEqual(x1, x0 + dx, places=2)
        self.assertAlmostEqual(y1, y0 + dy, places=2)

        # vision.norm_pixel_to_robot_xyz 自动生效残差场
        calib = {
            "image_width": 640,
            "image_height": 480,
            "homography": h5.tolist(),
            "residual_field": rf,
            "surface_z_mm": -96.0,
            "table_plane": [0.0, 0.0, -96.0],
        }
        nx, ny, _ = norm_pixel_to_robot_xyz(calib, 324.52 / 640.0 * 1000.0, 166.9 / 480.0 * 1000.0)
        self.assertAlmostEqual(nx, 260.5, delta=0.3)
        self.assertAlmostEqual(ny, -10.1, delta=0.3)

    def test_servo_jog_and_commanded_record_with_hover_offset(self) -> None:
        from types import SimpleNamespace

        store: dict[str, str] = {calib_svc.CALIB_SETTING_KEY: json.dumps(calib_svc._default_calib())}
        fake_ticks = {1: 2048, 2: 2400, 3: 1800, 4: 2600, 5: 2048, 6: 1500}
        # 模拟通电重力下垂导致实测 FK 比指令坐标滞后 (x-3mm, y+2mm, z-4mm)
        def fake_fk(t):
            return {"x_mm": 247.0, "y_mm": 2.0, "z_mm": -96.0, "pitch_deg": 88.0, "roll_deg": 0.0, "gripper_pct": 0.0, "gripper_tick": 1500}

        def fake_exec(bus, start_ticks, wps, **kwargs):
            return SimpleNamespace(achieved_ticks=wps[-1], achieved_pose=fake_fk(wps[-1]), elapsed_s=0.2, blocked=False, aborted=False)

        calib_svc._last_servo_cmd_by_user.clear()
        with (
            patch.object(calib_router.runtime, "teach_mode", return_value=False),
            patch.object(calib_router.runtime, "bus", return_value=object()),
            patch.object(calib_router.runtime, "get_servo_ticks", return_value=fake_ticks),
            patch.object(calib_router.kinematics, "fk_ticks", side_effect=fake_fk),
            patch.object(calib_svc.kinematics, "fk_ticks", side_effect=fake_fk),
            patch.object(calib_router.kinematics, "solve_ik_flexible_pitch", return_value=(dict(fake_ticks), 0.1, "ok")),
            patch.object(calib_router.motion, "execute_cartesian_path", side_effect=fake_exec),
            patch.object(calib_svc.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(calib_svc.settings_repo, "set", side_effect=lambda k, v: store.__setitem__(k, v)),
        ):
            jres = calib_router.jog_calibration_cartesian(calib_router.CalibrationJogRequest(dx_mm=5.0, dy_mm=-2.0, dz_mm=2.0))
            self.assertTrue(jres["ok"])
            self.assertEqual(jres["commanded"]["x_mm"], 252.0)
            self.assertEqual(jres["commanded"]["y_mm"], 0.0)
            self.assertEqual(jres["commanded"]["z_mm"], -94.0)

            # 通电态悬空 2mm 录入 P0：应记录指令坐标并从 Z 扣减 2mm -> z=-96.0，且 mode='servo'
            rres = calib_router.record_point_robot(
                calib_router.PointRobotRequest(point_id="P0", hover_offset_mm=2.0, use_commanded=True)
            )
            self.assertEqual(rres["mode"], "servo")
            self.assertEqual(rres["point"]["x_mm"], 252.0)
            self.assertEqual(rres["point"]["y_mm"], 0.0)
            self.assertEqual(rres["point"]["z_mm"], -96.0)
            self.assertIn("ticks", rres["point"])

    def test_default_j5_is_zero_and_posture_j5_change_preserves_fk(self) -> None:
        from types import SimpleNamespace
        from so101 import kinematics
        from so101.agent.handlers.helpers import DEFAULT_GRASP_ROLL_DEG, resolve_default_grasp_roll

        self.assertEqual(DEFAULT_GRASP_ROLL_DEG, 0.0)

        # 1. 未标定默认腕角应为 0.0（不再硬编码 -90）
        ctx_empty = SimpleNamespace(handeye_calib=None)
        curr_ticks = {1: 2048, 2: 2400, 3: 1800, 4: 2600, 5: 2048, 6: 1500}
        with patch.object(kinematics.fk, "get_arm_joint_calib", return_value={s: (1, 0.0) for s in range(1, 6)}):
            self.assertEqual(resolve_default_grasp_roll(ctx_empty, {}, curr_ticks), 0.0)

        # 2. 修改姿态校准 J5 (+90° -> 0°) 后自动旋转末端 TCP 与平移手眼 record_roll_deg，FK (x,y,z) 保持 0 误差
        store: dict[str, str] = {}
        ee_init = kinematics.default_end_effector_calib()
        ee_init["calibrated"] = True
        ee_init["tcp_calibrated"] = True
        ee_init["tip_x_mm"] = 5.62
        ee_init["tip_y_mm"] = -0.37
        ee_init["tip_z_mm"] = -98.11
        ee_init["updated_at"] = "2026-12-11 09:46:21"
        store[kinematics.gripper.END_EFFECTOR_CALIB_KEY] = json.dumps(ee_init)

        he_init = calib_svc._default_calib()
        he_init["calibrated"] = True
        he_init["record_roll_deg"] = 95.0
        he_init["updated_at"] = "2026-12-11 10:20:00"
        he_init["points"]["P1"]["roll_deg"] = 95.0
        store[calib_svc.CALIB_SETTING_KEY] = json.dumps(he_init)

        prev_j = {str(s): {"sign": 1, "offset_deg": 90.0 if s == 5 else 0.0} for s in range(1, 6)}
        next_j = {str(s): {"sign": 1, "offset_deg": 0.0} for s in range(1, 6)}

        # 计算修改前 FK（J5 offset=+90）
        store["arm_view_calibration"] = json.dumps({"joints": prev_j})
        with (
            patch.object(kinematics.fk.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(kinematics.gripper.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(kinematics.gripper.settings_repo, "set", side_effect=lambda k, v: store.__setitem__(k, v)),
            patch.object(calib_svc.settings_repo, "get", side_effect=lambda k, default=None: store.get(k, default)),
            patch.object(calib_svc.settings_repo, "set", side_effect=lambda k, v: store.__setitem__(k, v)),
        ):
            kinematics.refresh_arm_calib()
            kinematics.refresh_end_effector_calib()
            pose_before = kinematics.fk_ticks(curr_ticks)

            # 切换姿态校准 J5: +90° -> 0° 并触发自动同步
            store["arm_view_calibration"] = json.dumps({"joints": next_j})
            kinematics.refresh_arm_calib()
            synced = calib_svc.sync_calibrations_after_posture_change(prev_j, next_j)
            self.assertTrue(synced["end_effector"])
            self.assertTrue(synced["handeye"])

            pose_after = kinematics.fk_ticks(curr_ticks)
            self.assertAlmostEqual(pose_after["x_mm"], pose_before["x_mm"], delta=0.15)
            self.assertAlmostEqual(pose_after["y_mm"], pose_before["y_mm"], delta=0.15)
            self.assertAlmostEqual(pose_after["z_mm"], pose_before["z_mm"], delta=0.15)

            he_after = json.loads(store[calib_svc.CALIB_SETTING_KEY])
            ee_after = json.loads(store[kinematics.gripper.END_EFFECTOR_CALIB_KEY])
            self.assertEqual(he_after["record_roll_deg"], 5.0)
            self.assertEqual(he_after["updated_at"], "2026-12-11 10:20:00")
            self.assertEqual(ee_after["updated_at"], "2026-12-11 09:46:21")
        kinematics.refresh_arm_calib()
        kinematics.refresh_end_effector_calib()

    def test_j5_zero_is_left_fixed_right_moving_and_reachable_roll_rejects_clamped_overflow(self) -> None:
        from so101 import kinematics
        from so101.motion.trajectory import reachable_grasp_roll

        # 默认姿态校准 (offset=0) 下，J5=0° 向下俯仰时：定爪在左 (+Y)、动爪向右 (-Y) 张开、相机朝前 (+X)
        store_zero = {"arm_view_calibration": json.dumps({"joints": {str(s): {"sign": 1, "offset_deg": 0.0} for s in range(1, 6)}})}
        with patch.object(kinematics.fk.settings_repo, "get", side_effect=lambda k, default=None: store_zero.get(k, default)):
            kinematics.refresh_arm_calib()
            ticks_zero = {1: 2048, 2: 2048, 3: 2048, 4: 3072, 5: 2048, 6: 2850}
            ex, ey, _ = kinematics.jaw_opening_dir_world(ticks_zero)
            self.assertLess(ey, -0.95)
            self.assertLess(abs(ex), 0.15)
            dirs = kinematics.hover_image_directions(ticks_zero)
            self.assertEqual(dirs["up"], "forward")
            self.assertEqual(dirs["right"], "right")

        # 若 J5 offset=-90° 且传入超量程角 104.8°（未裁剪刻度 4264 > 4095），
        # reachable_grasp_roll 必须拒收溢出角并切到等价近距角 -75.2°（禁止把 4095 误判可达导致猛拧 180°）
        store_m90 = {"arm_view_calibration": json.dumps({"joints": {str(s): {"sign": 1, "offset_deg": -90.0 if s == 5 else 0.0} for s in range(1, 6)}})}
        with patch.object(kinematics.fk.settings_repo, "get", side_effect=lambda k, default=None: store_m90.get(k, default)):
            kinematics.refresh_arm_calib()
            safe = reachable_grasp_roll(2103, 104.8)
            self.assertIsNotNone(safe)
            self.assertAlmostEqual(float(safe), -75.2, places=1)
        kinematics.refresh_arm_calib()

    def test_depth_height_plausibility_rejects_flat_pen_spike_even_with_diagonal_footprint(self) -> None:
        from so101.agent.handlers.helpers import _is_depth_height_plausible
        from so101.motion.cartesian_primitives import compute_fixed_jaw_clearance_mm

        # 复现 3b49e52caccf：斜放笔的单应外接框 long=115.2mm，VLM 估高 10mm，悬停深度误检 51.5mm 尖刺必须拒收
        fp_diag_pen = {"long_mm": 115.2, "short_mm": 78.5}
        self.assertFalse(_is_depth_height_plausible(51.5, fp_diag_pen, 10.0))
        # 正常 10~15mm 笔高或 48mm 圆球（VLM 估 68mm）应正常放行
        self.assertTrue(_is_depth_height_plausible(11.0, fp_diag_pen, 10.0))
        self.assertTrue(_is_depth_height_plausible(47.7, {"long_mm": 63.7, "short_mm": 44.0}, 68.0))

        # 64mm 圆球在 108mm 全张口下，定爪退让应紧贴球体外缘（>=6mm 且 shift >= 38mm）不撞边不过远
        clr = compute_fixed_jaw_clearance_mm(64.2, 108.0)
        self.assertGreaterEqual(clr, 6.0)
        self.assertGreaterEqual(64.2 * 0.5 + clr, 38.0)

        # 复现 359e1d5f6544：68mm 网球（fp_short=51.2）被悬停截矮至 25.7mm 必须被拒收，防压低抓深顶桌
        self.assertFalse(_is_depth_height_plausible(25.7, {"long_mm": 86.6, "short_mm": 51.2}, 68.0))

    def test_hover_self_filter_preserves_object_below_tip_and_descent_disables_gravity_trim(self) -> None:
        import numpy as np
        from so101 import kinematics
        from so101.domain.rgbd_perception import filter_robot_self_points
        from so101.motion import calibrated_pick, pick_primitives

        # 1. 悬停位指尖下方 20mm 处的物体顶面点不得被夹爪自身过滤盒切掉，指尖自身点仍应被剔除
        ticks_hover = {1: 2048, 2: 2048, 3: 2048, 4: 3072, 5: 2048, 6: 2850}
        tip = kinematics.fk_ticks(ticks_hover)
        pts = np.array(
            [
                [tip["x_mm"], tip["y_mm"], tip["z_mm"] - 20.0],  # 物体顶面（指尖下方 20mm）-> 必须保留
                [tip["x_mm"], tip["y_mm"], tip["z_mm"] + 15.0],  # 夹爪本体（指尖上方 15mm）-> 必须剔除
            ],
            dtype=np.float64,
        )
        keep = filter_robot_self_points(pts, ticks_hover, is_hover=True)
        self.assertTrue(bool(keep[0]))
        self.assertFalse(bool(keep[1]))

        # 2. 垂降必须关闭重力积分微调、开启负载动态触停，且遵守 min_table_z_mm 动态底板
        descent_calls: list[dict] = []

        def fake_linear(_bus, ticks, **kw):
            descent_calls.append(dict(kw))
            return dict(ticks), 0.2, False, False, 0.0

        with (
            patch.object(calibrated_pick, "_move_cartesian_linear", side_effect=fake_linear),
            patch.object(calibrated_pick, "preflight_cartesian_waypoints", return_value=(True, "ok", [])),
            patch.object(calibrated_pick.motion, "execute_gripper", return_value={"elapsed_s": 0.2, "holding": False, "gripper_tick": 1465, "load": 60}),
            patch.object(calibrated_pick.motion, "read_arm_ticks", side_effect=lambda _b, t: dict(t)),
        ):
            res = pick_primitives.execute_descend_and_pick(
                object(),
                ticks_hover,
                surface_z_mm=-90.0,
                table_plane=[0.1, 0.0, -112.0],
                object_height_mm=44.0,
                min_table_z_mm=-83.0,
            )
        self.assertTrue(descent_calls)
        desc = descent_calls[0]
        self.assertFalse(desc.get("enable_gravity_trim", True))
        self.assertTrue(desc.get("contact_stop_on_load", False))
        # min_table_z_mm=-83.0 高于外推平面，抓取深度应基于 -83.0 贴桌下探（44mm 物体约 -80.6mm）而非低桌面
        self.assertGreaterEqual(float(res["local_table_z_mm"]), -83.0)
        self.assertGreaterEqual(float(desc["tz"]), -81.0)

    def test_measure_jaw_axis_edges_and_dynamic_graze_margin(self) -> None:
        import numpy as np
        from so101.domain.rgbd_perception import compute_graze_margin_mm, measure_jaw_axis_edges_mm

        # 构造一颗真实中心在 (250, 26)、直径 66mm 的圆球点云，而 VLM 点击略偏右至 (250, 20)（偏心 6mm）
        # 张合轴 e_x = (0, -1)（定爪在左 +Y、动爪在右 -Y）
        angles = np.linspace(0, 2 * np.pi, 360, endpoint=False)
        radii = np.linspace(5.0, 33.0, 8)
        pts_list = []
        for r in radii:
            xs = 250.0 + r * np.cos(angles)
            ys = 26.0 + r * np.sin(angles)
            zs = np.full_like(xs, -40.0)
            pts_list.append(np.column_stack([xs, ys, zs]))
        fg_xyz = np.vstack(pts_list)

        # 1. 相对略偏心的参考点 (250, 20)，实测固定爪侧外缘应为 -39mm（而非 33mm），跨度仍为 ~66mm
        edges = measure_jaw_axis_edges_mm(fg_xyz, (250.0, 20.0), (0.0, -1.0), cross_band_mm=28.0)
        self.assertIsNotNone(edges)
        assert edges is not None
        self.assertLess(edges["s_fixed_mm"], -36.0)
        self.assertGreater(edges["s_moving_mm"], 24.0)
        self.assertAlmostEqual(edges["span_mm"], 66.0, delta=3.5)

        # 2. 相对实时固定爪尖 (250, 62)（距球左缘 26+33=59 仅剩 +3mm 净隙，即将擦顶），
        #    动态贴边裕量 g_target ≈ 6.3mm -> 应向外退让约 3.3mm 达到刚好贴边
        edges_from_tip = measure_jaw_axis_edges_mm(fg_xyz, (250.0, 62.0), (0.0, -1.0), cross_band_mm=28.0)
        self.assertIsNotNone(edges_from_tip)
        assert edges_from_tip is not None
        self.assertAlmostEqual(edges_from_tip["s_fixed_mm"], 3.0, delta=1.8)
        g_ball = compute_graze_margin_mm(edges_from_tip["span_mm"], 108.0)
        g_pen = compute_graze_margin_mm(12.0, 108.0)
        self.assertTrue(5.5 <= g_ball <= 8.0)
        self.assertTrue(8.0 <= g_pen <= 9.5)
        # 需向外（-e_x = +Y）退让 shift_along = s_fixed - g_ball < 0
        self.assertLess(edges_from_tip["s_fixed_mm"] - g_ball, -1.5)

    def test_hover_3d_near_core_ignores_nearby_taller_basket_wall(self) -> None:
        import numpy as np
        from so101.domain.rgbd_perception import DepthFrame, ScanDepthGeometry, analyze_hover_target_3d

        # 复现 2ada2b40c89f：正下方 (205, -45) 有高 28mm 物体，55mm 外 (260, -45) 有高 72mm 框壁；
        # 悬停 3D 必须锁在正下方 28mm 物体，严禁被远处框壁拉高 r_top 后吸走质心！
        h, w = 120, 160
        fx = fy = 220.0
        cx, cy = 80.0, 60.0
        # 相机光心位于 (215, -45, 110)，竖直向下俯拍 (-Z_base)
        c_base = np.array([215.0, -45.0, 110.0], dtype=np.float64)
        r_c2b = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
        geom = ScanDepthGeometry(
            fx=fx, fy=fy, cx=cx, cy=cy, img_w=float(w), img_h=float(h),
            r_c2b=r_c2b, c_base=c_base, z_table=-100.0, table_plane=None,
        )
        # 默认整张桌面在 z=-100 (depth=210mm -> u16=2100, scale=0.1mm)
        depth_mm = np.full((h, w), 210.0, dtype=np.float64)
        yy, xx = np.mgrid[0:h, 0:w]
        # 按 210mm 桌面反算每像素 X, Y，在物体区压低深度对应高度
        world_x_tbl = c_base[0] + (xx - cx) / fx * 210.0
        world_y_tbl = c_base[1] - (yy - cy) / fy * 210.0
        # 正下方 28mm 物体（中心 x=205, y=-45，半径 16mm -> depth=182mm）
        toy_mask = np.hypot(world_x_tbl - 205.0, world_y_tbl - (-45.0)) <= 16.0
        depth_mm[toy_mask] = 182.0
        # 远处 72mm 框壁（中心 x=262, y=-45，宽 24mm 高 72mm -> depth=138mm）
        wall_mask = (np.abs(world_x_tbl - 262.0) <= 14.0) & (np.abs(world_y_tbl - (-45.0)) <= 36.0)
        depth_mm[wall_mask] = 138.0
        dframe = DepthFrame(
            depth_u16=np.round(depth_mm * 10.0).astype(np.uint16),
            width=w,
            height=h,
            depth_scale_mm=0.1,
            timestamp=0.0,
            seq=1,
            device="/dev/video-depth",
            rotate=0,
            usb_speed_mbps=5000,
        )
        ticks = {1: 2048, 2: 2048, 3: 2048, 4: 3072, 5: 2048, 6: 2900}
        with (
            patch("so101.domain.rgbd_perception.camera_pose_at_ticks", return_value=geom),
            patch("so101.domain.rgbd_perception.filter_robot_self_points", side_effect=lambda pts, *a, **kw: np.ones(len(pts), dtype=bool)),
            patch("so101.kinematics.fk.fk_ticks", return_value={"x_mm": 215.0, "y_mm": -10.0, "z_mm": 40.0, "pitch_deg": 90.0, "roll_deg": 0.0}),
        ):
            res = analyze_hover_target_3d(
                dframe, ticks, {"scan_ticks": ticks}, (218.0, -45.0), expected_obj_height_mm=28.0
            )
        self.assertTrue(res.get("reliable"), msg=str(res))
        self.assertLess(abs(float(res["center_xy_mm"][0]) - 205.0), 6.0)
        self.assertLess(abs(float(res["height_mm"]) - 28.0), 6.0)

    def test_scan_3d_center_fusion_and_hover_blocked_guardrail(self) -> None:
        from so101.agent.context import SessionContext
        from so101.agent.handlers.hover import handle_hover_pixel
        from so101.agent.handlers.pick import handle_descend_and_pick
        from so101.domain.agent import AgentRunSpec

        ticks = {1: 2048, 2: 1400, 3: 2300, 4: 3050, 5: 2048, 6: 2900}
        calib = {
            "version": "v2_6dof",
            "calibrated": True,
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": -100.0,
            "scan_ticks": ticks,
            "homography": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
        ctx = SessionContext(
            spec=AgentRunSpec(instruction="抓起桌面物体"),
            bus=object(),
            dry_arm=None,
            init_ticks=dict(ticks),
            handeye_calib=calib,
            surface_z_mm=-100.0,
            table_plane=None,
            scan_ticks_map=dict(ticks),
            cruise_z=50.0,
            grasp_z=-95.0,
            at_scan_pose=True,
            has_initial_empty_scan=True,
            scan_depth_frame=object(),
            primary_camera=None,
        )
        captured_hover_xy: list[tuple[float, float]] = []

        def fake_hover_xy(_bus, _ticks, *, target_x_mm, target_y_mm, **kw):
            captured_hover_xy.append((target_x_mm, target_y_mm))
            # 模拟悬停受阻且未到位（目标与实测差 55mm）
            return {
                "ok": True,
                "blocked": True,
                "aborted": False,
                "target_xy_mm": [target_x_mm, target_y_mm + 30.0],
                "object_center_xy_mm": [target_x_mm, target_y_mm],
                "jaw_shift_mm": [0.0, 30.0],
                "hover_z_mm": -10.0,
                "achieved": {"x_mm": target_x_mm - 45.0, "y_mm": target_y_mm - 10.0, "z_mm": 60.0, "roll_deg": 0.0},
                "elapsed_s": 0.5,
            }

        scan_3d_res = {
            "reliable": True,
            "center_xy_mm": [210.0, -40.0],
            "width_mm": 34.0,
            "height_mm": 28.0,
            "length_mm": 60.0,
            "fg_points": 1200,
        }
        with (
            patch("so101.agent.handlers.hover.norm_pixel_to_robot_xyz", return_value=(224.0, -35.0, -100.0)),
            patch("so101.agent.handlers.hover.correct_ray_height_parallax", return_value=(222.0, -36.0, (-2.0, -1.0))),
            patch("so101.agent.handlers.hover._workspace_reach_error", return_value=None),
            patch("so101.agent.handlers.hover.kinematics.check_spherical_reach", return_value=(True, "ok")),
            patch("so101.agent.dispatch.measure_scan_target_3d", return_value=scan_3d_res),
            patch("so101.agent.dispatch.execute_hover_xy", side_effect=fake_hover_xy),
            patch("so101.domain.rgbd_perception.measure_scan_jaw_edges_3d", return_value=None),
        ):
            res_h, _, _, _, _ = handle_hover_pixel(ctx, {"u": 560, "v": 460, "object_width_mm": 40, "object_height_mm": 30}, ticks)
        # 1. 扫描 3D 中心 (210, -40) 应前置替代偏差 12.6mm 的 VLM 粗点击点 (222, -36)
        self.assertEqual(captured_hover_xy, [(210.0, -40.0)])
        self.assertTrue(res_h["depth_3d_measure"].get("scan_center_applied"))
        # 2. 悬停受阻且水平偏离目标 > 15mm 时，必须拦截紧随其后的 descend_and_pick 盲降
        self.assertIsNotNone(ctx.hover_incomplete_error)
        res_dp, _, _, blk_dp, _ = handle_descend_and_pick(ctx, {"object_height_mm": 28}, ticks)
        self.assertFalse(res_dp["ok"])
        self.assertTrue(res_dp.get("guardrail_blocked"))
        self.assertTrue(blk_dp)
        # 3. 清理悬停态后拦截标志自动解除
        ctx.clear_hover_state()
        self.assertIsNone(ctx.hover_incomplete_error)

    def test_rotating_caliper_obb_and_auto_short_side_grasp_roll(self) -> None:
        import math
        import numpy as np
        from so101.agent.context import SessionContext
        from so101.agent.handlers.helpers import _resolve_auto_grasp_roll
        from so101.domain.rgbd_perception import compute_oriented_footprint_2d

        rng = np.random.default_rng(7)
        # 1. 斜放 18° 的 44x56mm 矩形/玩偶轮廓：准确求得短边 44mm、长边 56mm、旋转框中心与 18° 主轴
        theta = math.radians(18.0)
        u_pts = rng.uniform(-22.0, 22.0, 600)
        v_pts = rng.uniform(-28.0, 28.0, 600)
        rot = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
        rect_xy = np.column_stack([u_pts, v_pts]) @ rot.T + np.array([204.0, 83.5])
        obb_rect = compute_oriented_footprint_2d(rect_xy)
        self.assertAlmostEqual(obb_rect["width_mm"], 44.0, delta=4.0)
        self.assertAlmostEqual(obb_rect["length_mm"], 56.0, delta=4.5)
        self.assertGreaterEqual(obb_rect["span_saving_mm"], 12.0)
        self.assertAlmostEqual(float(obb_rect["box_center_xy"][0]), 204.0, delta=2.0)
        self.assertAlmostEqual(float(obb_rect["box_center_xy"][1]), 83.5, delta=2.0)

        # 2. 斜放 45° 的 50x50mm 方盒：旋转卡壳避开 70mm 对角线，直接锁到 50mm 平直短边
        th45 = math.radians(45.0)
        sq = np.column_stack([rng.uniform(-25.0, 25.0, 600), rng.uniform(-25.0, 25.0, 600)])
        r45 = np.array([[math.cos(th45), -math.sin(th45)], [math.sin(th45), math.cos(th45)]])
        obb_sq = compute_oriented_footprint_2d(sq @ r45.T)
        self.assertAlmostEqual(obb_sq["width_mm"], 50.0, delta=4.5)
        self.assertGreaterEqual(obb_sq["span_saving_mm"], 9.0)

        # 3. 直径 54mm 圆球：全向跨度近乎一致，不触发无谓转腕
        ang = rng.uniform(0.0, 2.0 * math.pi, 800)
        rad = 27.0 * np.sqrt(rng.uniform(0.0, 1.0, 800))
        obb_ball = compute_oriented_footprint_2d(np.column_stack([rad * np.cos(ang), rad * np.sin(ang)]))
        self.assertLess(obb_ball["elongation"], 1.12)
        self.assertLess(obb_ball["span_saving_mm"], 5.0)

        # 4. 扫描位 3D 旋转框驱动 _resolve_auto_grasp_roll（即使 VLM 未传 axis_u1..v2！）
        from types import SimpleNamespace

        ctx = SimpleNamespace(handeye_calib={"calibrated": True, "record_roll_deg": 0.0})
        curr_ticks = {1: 2048, 2: 1569, 3: 2268, 4: 3121, 5: 2048, 6: 1147}
        scan_bunny = {
            "reliable": True,
            "width_mm": 44.7,
            "length_mm": 55.5,
            "max_span_mm": 65.5,
            "span_saving_mm": 20.8,
            "elongation": 1.24,
            "major_axis_xy": [round(float(obb_rect["major_vec"][0]), 4), round(float(obb_rect["major_vec"][1]), 4)],
            "fg_points": 4165,
        }
        roll_b, meta_b = _resolve_auto_grasp_roll(
            ctx,
            {"u": 270, "v": 450},
            target_x_mm=204.0,
            target_y_mm=83.5,
            target_z_mm=-30.0,
            center_height_mm=15.0,
            curr_ticks=curr_ticks,
            object_width_mm=44.7,
            grasp_z_mm=-95.0,
            scan_3d_meta=scan_bunny,
        )
        self.assertIsNotNone(meta_b)
        assert meta_b is not None
        self.assertEqual(meta_b["source"], "scan_3d_obb")
        self.assertTrue(meta_b["rotated"])
        self.assertGreater(abs(roll_b), 12.0)

        # 圆球扫描 3D 保持 0° 不乱转
        scan_ball = {
            "reliable": True,
            "width_mm": 52.0,
            "length_mm": 54.0,
            "max_span_mm": 55.5,
            "span_saving_mm": 3.5,
            "elongation": 1.04,
            "major_axis_xy": [0.23, 0.97],
            "fg_points": 6000,
        }
        roll_ball, meta_ball = _resolve_auto_grasp_roll(
            ctx,
            {"u": 250, "v": 510},
            target_x_mm=190.6,
            target_y_mm=78.0,
            target_z_mm=-20.0,
            center_height_mm=31.0,
            curr_ticks=curr_ticks,
            object_width_mm=52.0,
            grasp_z_mm=-85.0,
            scan_3d_meta=scan_ball,
        )
        self.assertIsNone(meta_ball)
        self.assertEqual(roll_ball, 0.0)


if __name__ == "__main__":
    unittest.main()
