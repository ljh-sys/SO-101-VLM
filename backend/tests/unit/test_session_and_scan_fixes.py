"""扫描位免重复移动、僵尸会话收敛与 Planner 思考预算调优单元测试。"""
from __future__ import annotations

import unittest
from contextlib import contextmanager
from typing import Any

from so101.agent.loop import _is_at_scan_pose
from so101.agent.planning.decomposer import plan_complex_task
from so101.repositories.agent_repo import AgentRepository


class _FakeCursor:
    def __init__(self, rowcount: int) -> None:
        self.rowcount = rowcount


class _FakeConn:
    def __init__(self, rowcount: int) -> None:
        self.rowcount = rowcount
        self.calls: list[tuple[str, tuple[Any, ...]]] = []

    def execute(self, sql: str, params: tuple[Any, ...] = ()) -> _FakeCursor:
        self.calls.append((sql, params))
        return _FakeCursor(self.rowcount)


class _FakeDB:
    def __init__(self, rowcount: int = 3) -> None:
        self.conn = _FakeConn(rowcount)

    @contextmanager
    def connection(self):
        yield self.conn


class TestSessionAndScanFixes(unittest.TestCase):
    def test_is_at_scan_pose_boundaries(self) -> None:
        scan = {1: 2048, 2: 1800, 3: 2200, 4: 1950, 5: 2050, 6: 1650}
        # J1~J5 在 14 tick 容差内，即使 J6 差异很大也判定已在扫描位
        self.assertTrue(
            _is_at_scan_pose(
                {1: 2062, 2: 1786, 3: 2210, 4: 1940, 5: 2064, 6: 3000},
                scan,
            )
        )
        # 任一 J1~J5 超出 14 tick 则返回 False
        self.assertFalse(
            _is_at_scan_pose(
                {1: 2063, 2: 1800, 3: 2200, 4: 1950, 5: 2050, 6: 1650},
                scan,
            )
        )
        # 缺少关键关节或空字典返回 False
        self.assertFalse(_is_at_scan_pose({1: 2048, 2: 1800, 3: 2200, 4: 1950}, scan))
        self.assertFalse(_is_at_scan_pose(None, scan))
        self.assertFalse(_is_at_scan_pose(scan, None))

    def test_recover_stale_running_sessions_sql_and_count(self) -> None:
        db = _FakeDB(rowcount=3)
        repo = AgentRepository(db)  # type: ignore[arg-type]
        recovered = repo.recover_stale_running_sessions(stale_minutes=15)
        self.assertEqual(recovered, 3)
        self.assertEqual(len(db.conn.calls), 1)
        sql, params = db.conn.calls[0]
        self.assertIn("UPDATE agent_sessions", sql)
        self.assertIn("status = 'aborted'", sql)
        self.assertIn("WHERE s.status = 'running'", sql)
        self.assertIn("INTERVAL '1 minute'", sql)
        self.assertIn("GREATEST(", sql)
        self.assertIn("agent_steps", sql)
        self.assertIn("ended_at", sql)
        self.assertEqual(len(params), 2)
        self.assertTrue(bool(params[0]))
        self.assertEqual(params[1], 15)

    def test_planner_uses_tuned_thinking_budget(self) -> None:
        captured: list[dict[str, Any]] = []

        def _fake_caller(_cfg, _msgs, _tools, **kwargs):
            captured.append(kwargs)
            return {
                "tool_args": {
                    "feasible": True,
                    "subtasks": [
                        {"title": "抓红果", "instruction": "抓起红果放左盒", "goal_type": "pick_place"},
                        {"title": "抓青果", "instruction": "抓起青果放右盒", "goal_type": "pick_place"},
                    ],
                },
                "latency_ms": 120,
            }

        plan_complex_task(
            instruction="把红果放左盒，把青果放右盒",
            scan_image_b64="ZmFrZQ==",
            cfg={"model": "test"},
            llm_caller=_fake_caller,
        )
        plan_complex_task(
            instruction="按成熟度分类桌面的水果放到对应盒子",
            scan_image_b64="ZmFrZQ==",
            cfg={"model": "test"},
            llm_caller=_fake_caller,
        )
        self.assertEqual(len(captured), 2)
        self.assertEqual(captured[0]["thinking_budget"], 384)
        self.assertEqual(captured[0]["max_tokens"], 2560)
        self.assertEqual(captured[1]["thinking_budget"], 512)
        self.assertEqual(captured[1]["max_tokens"], 2560)

    def test_policy_gripper_relief_moves_toward_open_tick(self) -> None:
        from unittest.mock import patch
        from so101.policy.runner import ACTPolicyRunner

        runner = ACTPolicyRunner()

        class _FakeBus:
            def __init__(self) -> None:
                self.goals: list[tuple[int, int]] = []

            def set_goal(self, sid: int, goal: int, ignore_status: bool = True) -> None:
                self.goals.append((sid, goal))

        # 正向标定: open_t > close_t -> 泄压朝 open_t 增大方向退（上限 12 tick）
        bus1 = _FakeBus()
        with (
            patch("so101.policy.runner.kinematics.is_gripper_holding", return_value=True),
            patch("so101.policy.runner.kinematics.gripper_open_tick", return_value=2400),
            patch("so101.policy.runner.kinematics.gripper_close_tick", return_value=1200),
            patch("so101.policy.runner.kinematics.gripper_relief_ticks", return_value=40),
        ):
            runner._apply_gripper_relief_if_holding(bus1, {6: 1600})  # type: ignore[arg-type]
        self.assertEqual(bus1.goals, [(6, 1612)])

        # 反向标定: open_t < close_t -> 泄压朝 open_t 减小方向退（上限 12 tick）
        bus2 = _FakeBus()
        with (
            patch("so101.policy.runner.kinematics.is_gripper_holding", return_value=True),
            patch("so101.policy.runner.kinematics.gripper_open_tick", return_value=1200),
            patch("so101.policy.runner.kinematics.gripper_close_tick", return_value=2400),
            patch("so101.policy.runner.kinematics.gripper_relief_ticks", return_value=40),
        ):
            runner._apply_gripper_relief_if_holding(bus2, {6: 1800})  # type: ignore[arg-type]
        self.assertEqual(bus2.goals, [(6, 1788)])

    def test_place_xy_allows_release_when_blk_near_drop_z_and_blocks_when_stuck_high(self) -> None:
        from unittest.mock import patch
        from so101 import kinematics
        from so101.domain.pose import MotionResult
        from so101.motion.calibrated_pick import execute_place_xy

        sol_start, _, _ = kinematics.solve_ik_flexible_pitch(
            210.0, 20.0, 120.0, preferred_pitch_deg=82.0, roll_deg=0.0
        )
        assert sol_start is not None
        start_ticks = dict(sol_start)
        start_ticks[6] = 1650

        def _fake_path_near_blk(bus, ticks, wps, **kwargs):
            last = dict(wps[-1])
            return MotionResult(
                achieved_ticks=last,
                achieved_pose=kinematics.fk_ticks(last),
                elapsed_s=0.5,
                blocked=True,
                aborted=False,
            )

        # 1) 融合/垂直下探虽然 blk=True，但水平到位且已贴近释放高度 -> 正常松爪释放
        release_calls = {"n": 0}

        def _fake_grip(bus, open_gripper=True, **kwargs):
            if open_gripper:
                release_calls["n"] += 1
            return {"elapsed_s": 0.1, "aborted": False, "holding": False}

        def _fake_linear_near(bus, ticks, *, tx, ty, tz, **kwargs):
            sol, _, _ = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz, preferred_pitch_deg=kwargs.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
            )
            nxt = dict(ticks)
            if sol:
                nxt.update(sol)
            return nxt, 0.3, False, True, 0.0

        with (
            patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=_fake_linear_near),
            patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path_near_blk),
            patch("so101.motion.calibrated_pick.motion.execute_gripper", side_effect=_fake_grip),
            patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
        ):
            res_ok = execute_place_xy(
                object(),  # type: ignore[arg-type]
                start_ticks,
                place_x_mm=240.0,
                place_y_mm=-10.0,
                surface_z_mm=-80.0,
                place_height_mm=40.0,
                held_width_mm=25.0,
                held_height_mm=25.0,
            )
        self.assertTrue(res_ok["ok"])
        self.assertTrue(res_ok["placed"])
        self.assertEqual(release_calls["n"], 1)

        # 2) 融合/垂直下探 blk=True 且高出释放高度 >35mm -> 保持夹紧拒绝松爪
        release_calls["n"] = 0

        def _fake_path_stuck_high(bus, ticks, wps, **kwargs):
            last_pose = kinematics.fk_ticks(wps[-1])
            sol, _, _ = kinematics.solve_ik_flexible_pitch(
                last_pose["x_mm"],
                last_pose["y_mm"],
                last_pose["z_mm"] + 50.0,
                preferred_pitch_deg=90.0,
                roll_deg=0.0,
                seed_ticks=wps[-1],
            )
            nxt = dict(wps[-1])
            if sol:
                nxt.update(sol)
            return MotionResult(
                achieved_ticks=nxt,
                achieved_pose=kinematics.fk_ticks(nxt),
                elapsed_s=0.5,
                blocked=True,
                aborted=False,
            )

        def _fake_linear_stuck_high(bus, ticks, *, tx, ty, tz, **kwargs):
            sol, _, _ = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz + 50.0, preferred_pitch_deg=kwargs.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
            )
            nxt = dict(ticks)
            if sol:
                nxt.update(sol)
            return nxt, 0.3, False, True, 0.0

        with (
            patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=_fake_linear_stuck_high),
            patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path_stuck_high),
            patch("so101.motion.calibrated_pick.motion.execute_gripper", side_effect=_fake_grip),
            patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
        ):
            res_blk = execute_place_xy(
                object(),  # type: ignore[arg-type]
                start_ticks,
                place_x_mm=240.0,
                place_y_mm=-10.0,
                surface_z_mm=-80.0,
                place_height_mm=40.0,
                held_width_mm=25.0,
                held_height_mm=25.0,
            )
        self.assertFalse(res_blk["ok"])
        self.assertFalse(res_blk["placed"])
        self.assertEqual(release_calls["n"], 0)
        self.assertNotIn("mm", res_blk["error"])

    def test_crop_refiner_distinguishes_solid_stack_vs_container(self) -> None:
        import io
        import threading
        from unittest.mock import patch
        from PIL import Image
        from so101.agent.crop_refiner import _refine_place_pixel_crop

        buf = io.BytesIO()
        Image.new("RGB", (320, 240), (180, 120, 100)).save(buf, format="JPEG")
        raw_jpg = buf.getvalue()

        prompts: list[str] = []

        def _fake_call(cfg, messages, abort_event, **kwargs):
            prompts.append(str(messages[1]["content"][0]["text"]))
            return {"tool_name": "confirm_place_pixel", "tool_args": {"u": 500, "v": 500, "why": "ok"}, "latency_ms": 50}

        ev = threading.Event()
        with patch("so101.agent.loop._call_llm_abortable", side_effect=_fake_call):
            _refine_place_pixel_crop(
                {}, raw_jpg, 500, 500, "stack",
                instruction="把紫色积木放到红色积木上面",
                abort_event=ev,
                target_height_mm=45.0,
            )
            _refine_place_pixel_crop(
                {}, raw_jpg, 500, 500, "box",
                instruction="把番茄放到盒子里",
                abort_event=ev,
                target_height_mm=50.0,
            )
        self.assertEqual(len(prompts), 2)
        self.assertIn("实体顶面", prompts[0])
        self.assertNotIn("敞口高容器", prompts[0])
        self.assertNotIn("亮白椭圆口沿", prompts[0])
        self.assertIn("敞口高容器", prompts[1])

    def test_pre_grasp_tick_accounts_for_hinged_jaw_depth_no_reopen(self) -> None:
        import math
        from unittest.mock import patch
        from so101 import kinematics
        from so101.domain.servo import DEG_PER_TICK
        from so101.motion.cartesian_primitives import (
            _moving_pad_span,
            _projected_grasp_gaps,
            compute_fixed_jaw_clearance_mm,
            compute_pre_grasp_tick,
            tick_for_moving_pad_span,
        )

        open_t = kinematics.gripper_open_tick()
        close_t = kinematics.gripper_close_tick()
        open_span = kinematics.estimate_jaw_opening_mm(open_t)
        clr = compute_fixed_jaw_clearance_mm(36.0, open_span)
        pre_t = compute_pre_grasp_tick(36.0, clr, object_height_mm=37.0)
        self.assertLess(pre_t, open_t) if open_t >= close_t else self.assertGreater(pre_t, open_t)

        sol_grasp, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 20.0, -96.0, preferred_pitch_deg=90.0, roll_deg=0.0)
        assert sol_grasp is not None
        wrist = kinematics.fk_wrist_tf_ticks(sol_grasp)
        ang = math.radians(abs(pre_t - close_t) * DEG_PER_TICK)
        pad_span = _moving_pad_span(ang, 31.4, wrist)
        self.assertGreaterEqual(pad_span, 36.0 + clr + 12.0)

        # 验证真实下探姿态下的动爪净隙一次通过（不再触发猛张到最大）
        tx, ty, _ = kinematics.compensate_single_jaw_xy(
            220.0, 20.0, -96.0, object_width_mm=36.0, pitch_deg=90.0, roll_deg=0.0, seed_ticks=sol_grasp, clearance_mm=clr
        )
        sol_c, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, -96.0, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=sol_grasp)
        assert sol_c is not None
        gaps = _projected_grasp_gaps({**sol_c, 6: pre_t}, (220.0, 20.0), 36.0, -96.0 + 31.4)
        self.assertIsNotNone(gaps)
        assert gaps is not None
        self.assertGreaterEqual(gaps[1], 10.0)

        # 验证反向标定（open_t < close_t）下二分求解同样正确
        with (
            patch("so101.motion.calibrated_pick.kinematics.gripper_open_tick", return_value=1450),
            patch("so101.motion.calibrated_pick.kinematics.gripper_close_tick", return_value=2850),
        ):
            t_rev = tick_for_moving_pad_span(55.0, 31.4, wrist)
            self.assertGreater(t_rev, 1450)
            self.assertLess(t_rev, 2850)

    def test_descend_midair_moves_disable_gravity_trim_and_merge_small_align(self) -> None:
        from unittest.mock import patch
        from so101 import kinematics
        from so101.motion import calibrated_pick as cp

        sol_h, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 20.0, 0.0, preferred_pitch_deg=90.0, roll_deg=0.0)
        assert sol_h is not None
        hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
        pose_h = kinematics.fk_ticks(hover_ticks)

        linear_calls: list[dict[str, Any]] = []

        def _fake_linear(bus, ticks, *, tx, ty, tz, **kw):
            linear_calls.append(
                {
                    "tx": round(float(tx), 1),
                    "ty": round(float(ty), 1),
                    "tz": round(float(tz), 1),
                    "trim": bool(kw.get("enable_gravity_trim", True)),
                }
            )
            sol, _, _ = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
            )
            nxt = dict(ticks)
            if sol:
                nxt.update(sol)
            return nxt, 0.25, False, False, 0.0

        from so101.domain.pose import MotionResult

        path_calls: list[dict[str, Any]] = []

        def _fake_path(bus, ticks, wps, **kw):
            path_calls.append(
                {
                    "poses": [kinematics.fk_ticks(w) for w in wps],
                    "trim": bool(kw.get("enable_gravity_trim", True)),
                }
            )
            last = dict(wps[-1])
            return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.35, blocked=False, aborted=False)

        with (
            patch.object(cp.motion, "execute_cartesian_path", side_effect=_fake_path),
            patch.object(cp, "_move_cartesian_linear", side_effect=_fake_linear),
            patch.object(cp.motion, "read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
            patch.object(
                cp.motion,
                "execute_gripper",
                return_value={"elapsed_s": 0.1, "aborted": False, "holding": True, "gripper_tick": 1800, "load": 180},
            ),
            patch.object(cp.time, "sleep", return_value=None),
        ):
            cp.execute_descend_and_pick(
                object(),  # type: ignore[arg-type]
                hover_ticks,
                surface_z_mm=-85.0,
                object_height_mm=25.0,
                object_width_mm=28.0,
                target_xy_mm=(pose_h["x_mm"] + 6.0, pose_h["y_mm"]),
                fast_approach=True,
            )

        # 小水平对齐直接并入单次多速融合下探 [approach_wp, grasp_wp]（无额外水平刹停段）+ 1 段持物抬升，均禁用重力积分
        self.assertEqual(len(path_calls), 1)
        self.assertEqual(len(path_calls[0]["poses"]), 2)
        self.assertAlmostEqual(path_calls[0]["poses"][0]["x_mm"], pose_h["x_mm"] + 6.0, delta=1.2)
        self.assertFalse(path_calls[0]["trim"])
        self.assertEqual(len(linear_calls), 1)
        self.assertFalse(linear_calls[0]["trim"])

    def test_place_xy_container_drop_disables_gravity_trim_for_fast_release(self) -> None:
        from unittest.mock import patch
        from so101 import kinematics
        from so101.domain.pose import MotionResult
        from so101.motion.calibrated_pick import execute_place_xy

        sol_s, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 20.0, 120.0, preferred_pitch_deg=82.0, roll_deg=0.0)
        assert sol_s is not None
        start_ticks = {**sol_s, 6: 1650}

        def _fake_path(bus, ticks, wps, **kw):
            last = dict(wps[-1])
            return MotionResult(
                achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.4, blocked=False, aborted=False
            )

        def _run(target_h: float, place_h: float) -> list[dict[str, Any]]:
            calls: list[dict[str, Any]] = []

            def _fake_linear(bus, ticks, *, tx, ty, tz, **kw):
                calls.append(
                    {
                        "tz": round(float(tz), 1),
                        "trim": bool(kw.get("enable_gravity_trim", True)),
                        "settle": float(kw.get("settle_after_s", 0.14)),
                    }
                )
                sol, _, _ = kinematics.solve_ik_flexible_pitch(
                    tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=0.0, seed_ticks=ticks
                )
                nxt = dict(ticks)
                if sol:
                    nxt.update(sol)
                return nxt, 0.25, False, False, 0.0

            with (
                patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=_fake_linear),
                patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path),
                patch(
                    "so101.motion.calibrated_pick.motion.execute_gripper",
                    return_value={"elapsed_s": 0.1, "aborted": False, "holding": False},
                ),
                patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda b, fb: dict(fb)),
            ):
                execute_place_xy(
                    object(),  # type: ignore[arg-type]
                    start_ticks,
                    place_x_mm=240.0,
                    place_y_mm=-10.0,
                    surface_z_mm=-80.0,
                    place_height_mm=place_h,
                    held_width_mm=25.0,
                    held_height_mm=25.0,
                    target_height_mm=target_h,
                )
            return calls

        box_calls = _run(target_h=45.0, place_h=70.0)
        self.assertFalse(box_calls[0]["trim"])
        self.assertEqual(box_calls[0]["settle"], 0.0)

        flat_calls = _run(target_h=0.0, place_h=20.0)
        self.assertTrue(flat_calls[0]["trim"])

    def test_fast_ik_accuracy_and_far_reach_speed(self) -> None:
        import time
        from so101 import kinematics
        from so101.kinematics import ik

        tip_flat = ik._flatten_se3(ik.get_tcp_tip_tf())
        for q in (
            [0.0, 0.0, 0.0, 0.0, 0.0],
            [15.0, 30.0, -45.0, 60.0, 25.0],
            [-40.0, 55.0, -30.0, 80.0, -90.0],
            [70.0, -20.0, 75.0, 15.0, 120.0],
            [-8.5, 48.2, -37.9, 77.1, -0.4],
        ):
            r5 = q[4] * ik._DEG2RAD
            end_tf = ik._compose_se3(ik._mul_rz(ik._S4, ik.math.cos(r5), ik.math.sin(r5)), tip_flat)
            fx, fy, fz, fp = ik._fk_fast(q[0], q[1], q[2], q[3], end_tf)
            rx, ry, rz, rp, _ = kinematics.fk_deg(q)
            self.assertLess(max(abs(fx - rx), abs(fy - ry), abs(fz - rz)), 1e-6)
            self.assertLess(abs(fp - rp), 1e-6)

        seed = {1: 2048, 2: 1852, 3: 2261, 4: 3054, 5: 2048, 6: 2600}
        # 预热一次消除首次配置/缓存读取开销
        kinematics.solve_ik_flexible_pitch(240.0, 40.0, -100.0, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=seed)
        t0 = time.monotonic()
        sol, err, _ = kinematics.solve_ik_flexible_pitch(
            327.3, -29.5, -102.0, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=seed
        )
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        self.assertIsNotNone(sol)
        self.assertLessEqual(err, 1.0)
        self.assertLess(elapsed_ms, 40.0)

    def test_hover_high_conf_3d_shift_auto_descends_up_to_22mm(self) -> None:
        from unittest.mock import patch
        from so101 import kinematics
        from so101.agent.context import SessionContext
        from so101.agent.handlers.hover import handle_hover_pixel
        from so101.domain.agent import AgentRunSpec

        calib = {
            "calibrated": True,
            "homography": [[0.0, -0.35, 310.0], [-0.35, 0.0, 110.0], [0.0, 0.0, 1.0]],
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": -90.0,
            "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
        }
        sol_h, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 40.0, -10.0, preferred_pitch_deg=90.0, roll_deg=0.0)
        assert sol_h is not None
        hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
        tip_h = kinematics.fk_ticks(hover_ticks)

        def _run_case(delta_norm: float, fg_pts: int, valid_ratio: float) -> tuple[dict[str, Any], int]:
            ctx = SessionContext(
                spec=AgentRunSpec(instruction="抓取红色小果", dry_run=False),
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
            with (
                patch("so101.agent.handlers.hover._dp") as dp_mock,
                patch("so101.hardware.camera_hub.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
                patch("so101.hardware.depth_cam.depth_hub.capture_for_rgb", return_value=object()),
                patch.object(ctx, "read_ticks_now", return_value=hover_ticks),
            ):
                dp_inst = dp_mock.return_value
                dp_inst.measure_scan_target_3d.return_value = {
                    "reliable": True, "height_mm": 34.5, "width_mm": 27.3, "length_mm": 31.1,
                    "valid_ratio": 0.997, "fg_points": 1470, "center_xy_mm": [213.3, 40.0],
                }
                dp_inst.execute_hover_xy.return_value = {
                    "ok": True, "aborted": False, "blocked": False,
                    "target_xy_mm": [round(tip_h["x_mm"], 1), round(tip_h["y_mm"], 1)],
                    "hover_z_mm": -10.5, "achieved": tip_h, "elapsed_s": 1.2,
                }
                dp_inst.analyze_hover_target_3d.return_value = {
                    "reliable": True,
                    "fg_points": fg_pts,
                    "valid_ratio": valid_ratio,
                    "delta_norm_mm": delta_norm,
                    "width_mm": 26.9,
                    "length_mm": 28.0,
                    "height_mm": 34.3,
                    "table_bias_mm": -0.6,
                    "center_xy_mm": [210.0, 40.0],
                    "is_hollow_container": False,
                }
                dp_inst.dispatch_tool_call.return_value = ({"ok": True, "holding": True}, 1.5, False, False, True)
                out, _, _, _, _ = handle_hover_pixel(
                    ctx,
                    {"u": 200, "v": 285, "object_width_mm": 30, "object_height_mm": 32, "why": "抓取小果"},
                    hover_ticks,
                )
                return out, dp_inst.dispatch_tool_call.call_count

        out_ok, calls_ok = _run_case(delta_norm=16.3, fg_pts=3450, valid_ratio=0.803)
        self.assertTrue(out_ok.get("auto_descend"))
        self.assertEqual(calls_ok, 1)

        out_far, calls_far = _run_case(delta_norm=23.5, fg_pts=3450, valid_ratio=0.803)
        self.assertIsNot(out_far.get("auto_descend"), True)
        self.assertEqual(calls_far, 0)

        out_sparse, calls_sparse = _run_case(delta_norm=16.3, fg_pts=180, valid_ratio=0.803)
        self.assertIsNot(out_sparse.get("auto_descend"), True)
        self.assertEqual(calls_sparse, 0)

    def test_execute_hover_xy_disables_gravity_trim(self) -> None:
        from unittest.mock import patch
        from so101 import kinematics
        from so101.domain.pose import MotionResult
        from so101.motion.calibrated_pick import execute_hover_xy

        captured_kw: dict[str, Any] = {}

        def _fake_path(bus, ticks, wps, **kw):
            captured_kw.update(kw)
            last = dict(wps[-1])
            return MotionResult(
                achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.4, blocked=False, aborted=False
            )

        with patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path):
            res = execute_hover_xy(
                object(),  # type: ignore[arg-type]
                dict(kinematics.SAFE_HOME_TICKS),
                target_x_mm=210.0,
                target_y_mm=30.0,
                surface_z_mm=-85.0,
                hover_clearance_mm=75.0,
                object_width_mm=28.0,
            )

        self.assertTrue(res["ok"])
        self.assertIs(captured_kw.get("enable_gravity_trim"), False)
        self.assertEqual(captured_kw.get("settle_after_s"), 0.02)


if __name__ == "__main__":
    unittest.main()
