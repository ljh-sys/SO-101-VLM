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
                side_effect=[
                    {"x_mm": 250.0, "y_mm": 120.0, "z_mm": 85.0, "pitch_deg": 80.0, "roll_deg": -90.0},
                    {"x_mm": 250.0, "y_mm": 120.0, "z_mm": 78.0, "pitch_deg": 80.0, "roll_deg": -90.0},
                ],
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


if __name__ == "__main__":
    unittest.main()
