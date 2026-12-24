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

        def _fake_path(bus, ticks, wps, **kwargs):
            last = dict(wps[-1])
            return MotionResult(
                achieved_ticks=last,
                achieved_pose=kinematics.fk_ticks(last),
                elapsed_s=0.5,
                blocked=False,
                aborted=False,
            )

        # 1) 垂直下探虽然 blk=True，但水平到位且已贴近释放高度 -> 正常松爪释放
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
            patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path),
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

        # 2) 垂直下探 blk=True 且高出释放高度 >35mm -> 保持夹紧拒绝松爪
        release_calls["n"] = 0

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
            patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=_fake_path),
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


if __name__ == "__main__":
    unittest.main()
