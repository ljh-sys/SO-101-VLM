"""Agent Harness 单元测试与闭环仿真测试（无硬件依赖）。"""
from __future__ import annotations

import unittest
from unittest.mock import patch

from so101 import kinematics
from so101.agent.harness import HarnessMetrics, LoopGuard, validate_tool_call
from so101.agent.prompts import build_system_prompt
from so101.agent.state import state
from so101.agent.tools import AGENT_TOOLS
from so101.agent.verifier import verify_done
from so101.agent.worker import run_closed_loop
from so101.domain.agent import AgentRunSpec
from so101.integrations.llm import (
    _convert_messages_for_responses,
    _convert_tools_for_responses,
    build_responses_endpoint,
    use_responses_api,
)


class TestHarnessValidation(unittest.TestCase):
    def test_unknown_tool_blocked(self) -> None:
        res = validate_tool_call("fly_to_moon", {})
        self.assertFalse(res.ok)
        self.assertIn("未知工具", res.error)

    def test_move_to_missing_and_out_of_reach(self) -> None:
        self.assertFalse(validate_tool_call("move_to", {"x_mm": 200}).ok)
        self.assertFalse(validate_tool_call("move_to", {"x_mm": 500, "y_mm": 0, "z_mm": 50}).ok)
        self.assertFalse(validate_tool_call("move_to", {"x_mm": float("nan"), "y_mm": 0, "z_mm": 50}).ok)

    def test_move_to_clamps_z_above_calibrated_table(self) -> None:
        res = validate_tool_call(
            "move_to",
            {"x_mm": 220, "y_mm": 30, "z_mm": -80, "why": "下探"},
            surface_z_mm=-4.75,
        )
        self.assertTrue(res.ok)
        self.assertAlmostEqual(res.sanitized_args["z_mm"], -19.75, places=2)
        self.assertTrue(res.warnings)

    def test_move_relative_validation_and_clamp(self) -> None:
        self.assertFalse(validate_tool_call("move_relative", {"direction": "diagonal", "distance_mm": 20}).ok)
        self.assertFalse(validate_tool_call("move_relative", {"direction": "left", "distance_mm": -5}).ok)
        res = validate_tool_call("move_relative", {"direction": "forward", "distance_mm": 200})
        self.assertTrue(res.ok)
        self.assertEqual(res.sanitized_args["distance_mm"], 120.0)

    def test_pick_and_place_xy_validation(self) -> None:
        bad = validate_tool_call(
            "pick_and_place_xy",
            {"pick_x_mm": 20, "pick_y_mm": 0, "place_x_mm": 220, "place_y_mm": 80},
        )
        self.assertFalse(bad.ok)
        good = validate_tool_call(
            "pick_and_place_xy",
            {"pick_x_mm": 240, "pick_y_mm": -40, "place_x_mm": 230, "place_y_mm": 90, "why": "入杯"},
            surface_z_mm=-4.75,
        )
        self.assertTrue(good.ok)


class TestLoopGuard(unittest.TestCase):
    def test_detects_duplicate_and_oscillation(self) -> None:
        guard = LoopGuard()
        self.assertEqual(guard.record("move_relative", {"direction": "left", "distance_mm": 20, "why": "a"}), "")
        dup_alert = guard.record("move_relative", {"direction": "left", "distance_mm": 20, "why": "b"})
        self.assertIn("重复动作", dup_alert)
        osc_alert = guard.record("move_relative", {"direction": "right", "distance_mm": 20, "why": "c"})
        self.assertIn("振荡检测", osc_alert)

    def test_detects_consecutive_blocked(self) -> None:
        guard = LoopGuard()
        self.assertEqual(guard.record("move_to", {"x_mm": 200, "y_mm": 0, "z_mm": 50}, blocked=True), "")
        alert = guard.record("move_to", {"x_mm": 210, "y_mm": 0, "z_mm": 50}, unreachable=True)
        self.assertIn("连续受限", alert)

    def test_hover_adjust_soft_cap_prompts_direct_pick(self) -> None:
        guard = LoopGuard()
        self.assertEqual(guard.record("hover_pixel", {"u": 220, "v": 300}), "")
        alert = guard.record("move_relative", {"direction": "backward", "distance_mm": 15})
        self.assertIn("悬停纠偏已到位", alert)
        self.assertIn("descend_and_pick", alert)
        # 下探抓取后计数清零
        self.assertEqual(guard.record("descend_and_pick", {"object_height_mm": 45}, holding=True), "")
        self.assertEqual(guard.hover_adjust_count, 0)


class TestVerifierAndPrompt(unittest.TestCase):
    def test_verify_done_allows_calibrated_pick_and_place(self) -> None:
        chk = verify_done(
            success=True,
            instruction="把网球抓进纸杯里",
            blocked=False,
            aborted=False,
            close_commanded=False,
            last_holding=False,
            ever_held=True,
            z_mm=120.0,
            grasp_z=15.0,
            placed_ok=True,
        )
        self.assertTrue(chk.ok)

    def test_verify_done_rejects_unheld_pick(self) -> None:
        chk = verify_done(
            success=True,
            instruction="抓起网球",
            blocked=False,
            aborted=False,
            close_commanded=False,
            last_holding=False,
            ever_held=False,
            z_mm=120.0,
            grasp_z=15.0,
            placed_ok=False,
        )
        self.assertFalse(chk.ok)

    def test_prompt_uses_calibrated_heights(self) -> None:
        prompt = build_system_prompt(
            "抓网球入纸杯",
            camera_view="wrist_eye_in_hand",
            cruise_z_mm=90.2,
            grasp_z_mm=15.2,
            handeye_calibrated=True,
            surface_z_mm=-5.1,
        )
        self.assertIn("-5.1 mm", prompt)
        self.assertIn("90.2 mm", prompt)
        self.assertIn("scan_tabletop", prompt)
        self.assertIn("默认直接调用", prompt)
        self.assertIn("最多 1 次", prompt)
        scan_tool = next(t for t in AGENT_TOOLS if t["function"]["name"] == "scan_tabletop")
        self.assertNotIn("Always call this first", scan_tool["function"]["description"])

    def test_descend_and_pick_clears_transient_descent_blocked_after_verified_lift(self) -> None:
        from so101.motion import calibrated_pick

        hover_ticks = {1: 2048, 2: 1900, 3: 2200, 4: 2800, 5: 2048, 6: kinematics.gripper_open_tick()}
        hold_tick = int(round(sum(kinematics.gripper_hold_range()) / 2.0))
        lifted_ticks = dict(hover_ticks)
        lifted_ticks[6] = hold_tick

        move_calls = {"n": 0}

        def _fake_move_linear(*_args, **_kwargs):
            move_calls["n"] += 1
            if move_calls["n"] == 1:
                # 下探触碰软物体出现瞬时 blocked=True
                return dict(hover_ticks), 0.5, False, True, {}
            # 抬升阶段顺畅无阻挡
            return dict(lifted_ticks), 0.6, False, False, {}

        with (
            patch.object(calibrated_pick, "preflight_cartesian_waypoints", return_value=(True, "", [])),
            patch.object(calibrated_pick, "_move_cartesian_linear", side_effect=_fake_move_linear),
            patch.object(
                calibrated_pick.motion,
                "execute_gripper",
                return_value={"elapsed_s": 0.3, "holding": True, "gripper_tick": hold_tick, "aborted": False},
            ),
            patch.object(calibrated_pick.motion, "read_arm_ticks", return_value=dict(lifted_ticks)),
            patch.object(
                calibrated_pick.kinematics,
                "fk_ticks",
                # 按夹爪状态返回位姿：未闭爪为下探末态 (78mm)，闭爪抬升后为持物高度 (85mm)，
                # 不依赖逆解调用次数，下探遥测新增的 FK 读取不会打乱既有断言
                side_effect=lambda t: {
                    "x_mm": 250.0,
                    "y_mm": 120.0,
                    "z_mm": 85.0 if int(dict(t).get(6, 0)) == hold_tick else 78.0,
                    "pitch_deg": 80.0,
                    "roll_deg": -90.0,
                },
            ),
            patch.object(calibrated_pick.kinematics, "is_gripper_holding", return_value=True),
        ):
            res = calibrated_pick.execute_descend_and_pick(
                bus=object(),  # type: ignore[arg-type]
                curr_ticks=hover_ticks,
                surface_z_mm=-5.0,
                object_height_mm=45.0,
                settle_after_lift_s=0.0,
            )

        self.assertTrue(res["ok"])
        self.assertTrue(res["holding"])
        self.assertTrue(res["descent_contact"])
        self.assertFalse(res["blocked"])

    def test_auto_perpendicular_roll_for_elongated_and_noop_for_round(self) -> None:
        import math
        from so101.motion.calibrated_pick import _compute_grasp_z

        # 1. 短轴/近似方形物体（<20mm）不应无谓转腕
        r_short, rotated_short, _ = kinematics.solve_perpendicular_roll_deg(220.0, 0.0, 90.0, 10.0, 8.0)
        self.assertFalse(rotated_short)
        self.assertEqual(r_short, 0.0)

        # 2. 长轴沿 X 轴（正对默认 J5=0° 左定右动夹爪短边），无需转腕
        r_x, rotated_x, _ = kinematics.solve_perpendicular_roll_deg(220.0, 0.0, 90.0, 100.0, 0.0)
        self.assertFalse(rotated_x)
        self.assertEqual(r_x, 0.0)

        # 3. 任意桌面朝向（含左右偏置 J1 != 0），解出的 roll_deg 应让张合向量精确垂直于长轴
        for tx, ty, dx, dy in [
            (220.0, 0.0, 0.0, 100.0),      # 沿 Y 轴横放
            (220.0, 0.0, 70.0, 70.0),      # 45° 斜放
            (220.0, 95.0, 0.0, 100.0),     # 桌面左侧横放（带 J1 偏航）
            (220.0, -95.0, 60.0, -80.0),   # 桌面右侧斜放（带 J1 偏航）
        ]:
            r_opt, rotated, axis_len = kinematics.solve_perpendicular_roll_deg(tx, ty, 90.0, dx, dy)
            self.assertTrue(-135.0 <= r_opt <= 135.0)
            self.assertGreater(axis_len, 80.0)
            sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, 90.0, preferred_pitch_deg=90.0, roll_deg=r_opt)
            self.assertIsNotNone(sol)
            ex, ey, _ = kinematics.jaw_opening_dir_world(sol)  # type: ignore[arg-type]
            norm_v = math.hypot(dx, dy)
            dot = abs((ex * dx + ey * dy) / norm_v)
            self.assertLess(dot, 0.06, f"非正交: tx={tx}, ty={ty}, axis=({dx},{dy}), roll={r_opt}, dot={dot:.3f}")
            if abs(r_opt) > 12.0:
                self.assertTrue(rotated)

        # 4. 悬停画面方向映射随腕部旋转同步更新（J5=0° 定爪在左 +Y、动爪在右 -Y、相机朝前 +X）
        sol_0, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 0.0, 90.0, preferred_pitch_deg=90.0, roll_deg=0.0)
        dirs_0 = kinematics.hover_image_directions(sol_0)  # type: ignore[arg-type]
        self.assertEqual(dirs_0["up"], "forward")
        self.assertEqual(dirs_0["right"], "right")

        sol_p90, _, _ = kinematics.solve_ik_flexible_pitch(220.0, 0.0, 90.0, preferred_pitch_deg=90.0, roll_deg=90.0)
        dirs_p90 = kinematics.hover_image_directions(sol_p90)  # type: ignore[arg-type]
        self.assertEqual(dirs_p90["up"], "left")
        self.assertEqual(dirs_p90["right"], "forward")

        # 5. 细扁长物（如 8mm 笔）直贴桌面仅留 0.5mm 防爪垫蹭台，球体（60mm）压低至 18%（10.8mm）确保单铰链动爪尖端落在赤道之下
        self.assertAlmostEqual(_compute_grasp_z(0.0, 8.0), 0.0, places=1)
        self.assertAlmostEqual(_compute_grasp_z(0.0, 60.0), 4.0, places=1)

    def test_narrow_object_dynamic_fixed_jaw_clearance_and_thin_hold_threshold(self) -> None:
        from so101.kinematics.gripper import _sanitize_calib
        from so101.motion.calibrated_pick import compute_fixed_jaw_clearance_mm

        # 全物宽连续退让（无档位跳变，适配 6-DoF 精度）：细件 ~15.4mm，中件 ~14.7mm，宽球 ~11.8mm
        self.assertAlmostEqual(compute_fixed_jaw_clearance_mm(15.0, 105.0), 15.4, places=1)
        self.assertAlmostEqual(compute_fixed_jaw_clearance_mm(25.0, 105.0), 14.7, places=1)
        self.assertAlmostEqual(compute_fixed_jaw_clearance_mm(65.0, 105.0), 11.8, places=1)
        # 单调性：宽度越大退让越小，且任意宽度都不低于 2.5mm 物理下限
        widths = [8.0, 15.0, 30.0, 50.0, 70.0, 90.0]
        clears = [compute_fixed_jaw_clearance_mm(w, 105.0) for w in widths]
        self.assertEqual(clears, sorted(clears, reverse=True))
        self.assertGreaterEqual(min(clears), 2.5)

        # 2.5% 持物下限（30~40 ticks）既高于旧空闭上限（1614），又能直接识别 1644 tick 的细笔
        san = _sanitize_calib({"open_tick": 3065, "close_tick": 1590})
        self.assertEqual(san["hold_min_tick"], 1626)
        self.assertGreater(san["hold_min_tick"], 1614)
        self.assertLess(san["hold_min_tick"], 1644)


class TestResponsesApiAdapter(unittest.TestCase):
    def test_routing_and_endpoint(self) -> None:
        self.assertTrue(use_responses_api({"llm_base_url": "https://api.openai.com/v1", "llm_model": "gpt-6.2-astra"}))
        self.assertFalse(use_responses_api({"llm_base_url": "https://api.deepseek.com", "llm_model": "deepseek-chat"}))
        self.assertEqual(
            build_responses_endpoint("https://api.openai.com/v1"),
            "https://api.openai.com/v1/responses",
        )

    def test_message_and_tool_conversion(self) -> None:
        msgs = [
            {"role": "system", "content": "sys prompt"},
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": "hello"},
                    {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,AAA"}},
                ],
            },
            {
                "role": "assistant",
                "content": "",
                "tool_calls": [
                    {
                        "id": "call_1",
                        "type": "function",
                        "function": {"name": "scan_tabletop", "arguments": '{"why":"scan"}'},
                    }
                ],
            },
            {"role": "tool", "tool_call_id": "call_1", "content": '{"ok": true}'},
        ]
        instructions, inp = _convert_messages_for_responses(msgs)
        self.assertEqual(instructions, "sys prompt")
        self.assertEqual(inp[0]["content"][0]["type"], "input_text")
        self.assertEqual(inp[0]["content"][1]["type"], "input_image")
        self.assertEqual(inp[1]["type"], "function_call")
        self.assertEqual(inp[2]["type"], "function_call_output")

        resp_tools = _convert_tools_for_responses(AGENT_TOOLS)
        tool_names = {t["name"] for t in resp_tools}
        self.assertIn("scan_tabletop", tool_names)
        self.assertIn("pick_and_place_xy", tool_names)


class TestClosedLoopDryRunHarness(unittest.TestCase):
    def test_full_closed_loop_with_guardrail_and_pick_place(self) -> None:
        scripted_calls = [
            # Step 1: scan_tabletop
            {
                "latency_ms": 120,
                "assistant_message": {"role": "assistant", "content": "", "tool_calls": [{"id": "c1", "type": "function", "function": {"name": "scan_tabletop", "arguments": '{"why":"扫描桌面"}'}}]},
                "tool_call_id": "c1",
                "has_native_tool_call": True,
                "tool_name": "scan_tabletop",
                "tool_args": {"why": "扫描桌面"},
                "thought": "扫描桌面",
            },
            # Step 2 (含原地静默重试 1 次): 两次均返回越界 move_to，重试后由 dispatch 护栏拦截并记 guardrail_blocks=1
            {
                "latency_ms": 100,
                "assistant_message": {"role": "assistant", "content": "", "tool_calls": [{"id": "c2a", "type": "function", "function": {"name": "move_to", "arguments": '{"x_mm":999,"y_mm":0,"z_mm":50,"why":"越界测试"}'}}]},
                "tool_call_id": "c2a",
                "has_native_tool_call": True,
                "tool_name": "move_to",
                "tool_args": {"x_mm": 999, "y_mm": 0, "z_mm": 50, "why": "越界测试"},
                "thought": "越界测试",
            },
            {
                "latency_ms": 100,
                "assistant_message": {"role": "assistant", "content": "", "tool_calls": [{"id": "c2b", "type": "function", "function": {"name": "move_to", "arguments": '{"x_mm":999,"y_mm":0,"z_mm":50,"why":"越界重试"}'}}]},
                "tool_call_id": "c2b",
                "has_native_tool_call": True,
                "tool_name": "move_to",
                "tool_args": {"x_mm": 999, "y_mm": 0, "z_mm": 50, "why": "越界重试"},
                "thought": "越界重试",
            },
            # Step 3: valid pick_and_place_xy
            {
                "latency_ms": 150,
                "assistant_message": {"role": "assistant", "content": "", "tool_calls": [{"id": "c3", "type": "function", "function": {"name": "pick_and_place_xy", "arguments": '{"pick_x_mm":240,"pick_y_mm":-30,"place_x_mm":235,"place_y_mm":95,"why":"抓网球入纸杯"}'}}]},
                "tool_call_id": "c3",
                "has_native_tool_call": True,
                "tool_name": "pick_and_place_xy",
                "tool_args": {"pick_x_mm": 240, "pick_y_mm": -30, "place_x_mm": 235, "place_y_mm": 95, "why": "抓网球入纸杯"},
                "thought": "抓网球入纸杯",
            },
            # Step 4: done(success=True)
            {
                "latency_ms": 90,
                "assistant_message": {"role": "assistant", "content": "", "tool_calls": [{"id": "c4", "type": "function", "function": {"name": "done", "arguments": '{"success":true,"summary":"网球已成功放入纸杯"}'}}]},
                "tool_call_id": "c4",
                "has_native_tool_call": True,
                "tool_name": "done",
                "tool_args": {"success": True, "summary": "网球已成功放入纸杯"},
                "thought": "完成",
            },
        ]
        call_iter = iter(scripted_calls)
        steps_recorded: list[dict] = []

        def fake_append_step(sid, rec, imgs):
            steps_recorded.append(rec)
            with state.lock:
                state.data["steps"].append(rec)
                state.data["step_count"] = len(steps_recorded)

        spec = AgentRunSpec(
            instruction="把网球抓进纸杯里",
            max_motion_s=60.0,
            dry_run=True,
            camera_view="wrist_eye_in_hand",
        )
        state.abort_event.clear()
        with state.lock:
            state.data.update({"status": "running", "steps": [], "step_count": 0, "motion_s": 0.0, "summary": "", "error": None})

        with (
            patch("so101.agent.loop.call_llm_step", side_effect=lambda *a, **k: next(call_iter)),
            patch("so101.agent.loop.agent_repo.add_step"),
            patch("so101.agent.loop.agent_repo.finish_session"),
            patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
        ):
            run_closed_loop(
                "test_sess_1",
                spec,
                {"llm_model": "gpt-6.2-astra", "llm_base_url": "https://api.openai.com/v1", "llm_api_key": "sk-test"},
                get_bus=lambda: None,  # type: ignore[return-value]
                get_ticks=lambda: dict(kinematics.SAFE_HOME_TICKS),
                append_step=fake_append_step,
            )

        with state.lock:
            self.assertEqual(state.data["status"], "success")
            self.assertEqual(len(steps_recorded), 4)
            self.assertTrue(steps_recorded[1]["result"].get("guardrail_blocked"))
            self.assertTrue(steps_recorded[2]["result"].get("ok"))
            hm = state.data.get("harness_metrics") or {}
            self.assertEqual(hm.get("guardrail_blocks"), 1)
            self.assertEqual(hm.get("llm_calls"), 4)

    def test_estop_half_open_empty_gripper_self_checks_and_avoids_deadlock(self) -> None:
        """急停导致夹爪停在半开持物区间（如 tick=2079）但实际空爪时，启动闭合自检自动清除假 holding=true，避免护栏死锁。"""
        from so101.agent.dispatch import SessionContext, dispatch_tool_call
        from so101.agent.harness import HarnessMetrics
        from so101.agent.sim import DryRunArm

        # 1. 验证 dispatch.py 中 close_gripper 复核空爪能立即清除遗留的 close_commanded/last_holding
        dry_arm = DryRunArm({1: 2048, 2: 1900, 3: 2200, 4: 2600, 5: 2048, 6: 2079})
        ctx = SessionContext(
            spec=AgentRunSpec(instruction="把小球拿起来", dry_run=True),
            bus=None,
            dry_arm=dry_arm,
            init_ticks=dry_arm.snapshot_ticks(),
            handeye_calib=None,
            surface_z_mm=-5.0,
            table_plane=None,
            scan_ticks_map=None,
            cruise_z=120.0,
            grasp_z=13.0,
            get_home_ticks=None,
            metrics=HarnessMetrics(),
            close_commanded=True,
            last_holding=True,
            ever_held=False,
        )
        # 闭合复核：DryRunArm 在空爪闭合时返回 holding=False
        out_close, _, _, _, hold_now = dispatch_tool_call(ctx, "close_gripper", {"why": "复核空爪"}, dry_arm.snapshot_ticks())
        self.assertFalse(hold_now)
        self.assertFalse(ctx.last_holding)
        self.assertFalse(ctx.close_commanded)

        # 2. 验证真机路径启动时若 tick=2079 落在持物区间，自动调用 execute_gripper(open_gripper=False) 探爪；
        #    空爪合到底 (~1612) -> holding=False -> 不再死锁
        half_open_ticks = {1: 2048, 2: 1900, 3: 2200, 4: 2600, 5: 2048, 6: 2079}
        probed: list[bool] = []

        def fake_exec_gripper(bus, open_gripper=False, timeout_s=1.2, abort_fn=None):
            probed.append(open_gripper)
            return {"open": False, "holding": False, "gripper_tick": 1612, "gripper_pct": 1.5, "elapsed_s": 0.3}

        scripted_calls = [
            {
                "tool_name": "done",
                "tool_args": {"success": False, "summary": "probe-only"},
                "thought": "stop",
                "latency_ms": 10,
                "has_native_tool_call": True,
                "assistant_message": {"role": "assistant", "content": ""},
                "tool_call_id": "c_stop",
            }
        ]
        call_iter = iter(scripted_calls)
        steps_recorded: list[dict] = []

        def fake_append_step(sid, rec, imgs):
            steps_recorded.append(rec)
            with state.lock:
                state.data["steps"].append(rec)
                state.data["step_count"] = len(steps_recorded)

        spec = AgentRunSpec(instruction="把小球拿起来", max_motion_s=30.0, dry_run=False)
        state.abort_event.clear()
        with state.lock:
            state.data.update({"status": "running", "steps": [], "step_count": 0, "motion_s": 0.0, "summary": "", "error": None})

        with (
            patch("so101.agent.loop.settings_repo.get", side_effect=lambda k: "/dev/video4" if k == "camera_device" else "0"),
            patch("so101.agent.loop.load_handeye_calibration", return_value=None),
            patch("so101.agent.loop.execute_gripper", side_effect=fake_exec_gripper),
            patch("so101.agent.loop.runtime.health_snapshot", return_value={"level": "ok", "alerts": []}),
            patch("so101.agent.loop.camera_hub.current_seq", return_value=1),
            patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
            patch("so101.agent.loop.call_llm_step", side_effect=lambda *a, **k: next(call_iter)),
            patch("so101.agent.loop.agent_repo.add_step"),
            patch("so101.agent.loop.agent_repo.finish_session"),
            patch("so101.agent.dispatch.read_arm_ticks", return_value={**half_open_ticks, 6: 1612}),
        ):
            run_closed_loop(
                "test_estop_recover",
                spec,
                {"llm_model": "qwen", "llm_base_url": "http://x", "llm_api_key": "k"},
                get_bus=lambda: object(),  # type: ignore[return-value]
                get_ticks=lambda: dict(half_open_ticks),
                append_step=fake_append_step,
            )

        self.assertEqual(probed, [False])
        self.assertEqual(len(steps_recorded), 1)
        self.assertFalse(steps_recorded[0]["holding"])


if __name__ == "__main__":
    unittest.main()
