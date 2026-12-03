"""复杂任务 Fast-Path 分流、高层拆解与 SubtaskRunner 状态机单元测试。"""
from __future__ import annotations

from unittest.mock import patch

from so101 import kinematics
from so101.agent.loop import run_closed_loop
from so101.agent.planning import (
    SubtaskRunner,
    is_complex_instruction,
    plan_complex_task,
)
from so101.agent.state import state
from so101.agent.verifier import verify_done
from so101.domain.agent import AgentRunSpec


def test_fast_path_router_never_intercepts_simple_tasks() -> None:
    simple_cases = [
        "把小球拿起来",
        "把桌上的小球放到杯子里",
        "把纸巾拿起来",
        "把黑色长物体拿起来",
        "把网球抓进纸杯里",
        "把红色番茄拿起来放到一边",
        "把橙子放框里",
        "把笔竖着放到杯子里",
        "把红白纸杯拿起来",
        "安全归位",
        "放下手中物体",
    ]
    for inst in simple_cases:
        assert is_complex_instruction(inst) is False, f"简单任务不应触发拆解: {inst}"

    complex_cases = [
        "把纸杯盖到小球上",
        "把倒扣的杯子罩住网球",
        "先把红球移开再抓蓝球",
        "把桌上的两个物体依次放进盘子里",
        "把小方块叠到大方块上面",
        "把熟番茄放到框里，把生的放到杯子里",
        "红球放框里，绿球放杯子里",
        "把笔和胶带放到框里",
        "把桌上的水果分类放好",
    ]
    for inst in complex_cases:
        assert is_complex_instruction(inst) is True, f"复杂任务应触发拆解: {inst}"


def test_planner_decomposes_cover_task_and_handles_infeasible_and_errors() -> None:
    def fake_ok_llm(cfg, messages, tools, **kwargs):
        return {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "抓起倒扣纸杯",
                        "instruction": "抓起桌面倒扣的纸杯并抬离桌面",
                        "goal_type": "pick",
                    },
                    {
                        "title": "罩落到网球上",
                        "instruction": "将手中倒扣纸杯移到黄色网球正上方约 75mm 处垂直罩落放下",
                        "goal_type": "cover",
                        "place_height_hint_mm": 75,
                    },
                ],
            },
            "latency_ms": 1400,
        }

    plan = plan_complex_task(
        instruction="把纸杯盖到小球上",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=fake_ok_llm,
    )
    assert plan.used_planner is True
    assert plan.feasible is True
    assert len(plan.subtasks) == 2
    assert plan.subtasks[0].goal_type == "pick"
    assert plan.subtasks[0].status == "running"
    assert plan.subtasks[1].goal_type == "cover"
    assert plan.subtasks[1].place_height_hint_mm == 75.0

    # 不可行任务应秒拒并给出原因
    def fake_infeasible_llm(cfg, messages, tools, **kwargs):
        return {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": False,
                "infeasible_reason": "纸杯当前正放（杯口朝上），单臂无法在空中 180° 翻转倒扣，请先倒扣放置。",
            },
            "latency_ms": 950,
        }

    plan_no = plan_complex_task(
        instruction="把纸杯盖到小球上",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=fake_infeasible_llm,
    )
    assert plan_no.used_planner is True
    assert plan_no.feasible is False
    assert "倒扣" in plan_no.infeasible_reason

    # 网关异常时安全降级，不抛异常
    def fake_err_llm(cfg, messages, tools, **kwargs):
        raise RuntimeError("gateway timeout")

    plan_fb = plan_complex_task(
        instruction="把纸杯盖到小球上",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=fake_err_llm,
    )
    assert plan_fb.used_planner is False
    assert plan_fb.feasible is True


def test_subtask_runner_auto_handover_and_cover_verifier() -> None:
    plan = plan_complex_task(
        instruction="把纸杯盖到小球上",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {"title": "抓起倒扣纸杯", "instruction": "抓起倒扣纸杯", "goal_type": "pick"},
                    {"title": "罩落到小球上", "instruction": "移到小球上方罩下", "goal_type": "cover", "place_height_hint_mm": 75},
                ],
            },
            "latency_ms": 800,
        },
    )
    runner = SubtaskRunner("把纸杯盖到小球上")
    assert runner.activate(plan) is True
    assert runner.current_is_place_phase(True) is False  # 第 1 阶段聚焦纯抓取

    # 未抬离净空时不交接
    h0 = runner.evaluate_handover(
        tool_name="descend_and_pick",
        tool_out={"holding": True},
        holding_now=True,
        z_mm=15.0,
        grasp_z=10.0,
        blocked=False,
        placed_ok=False,
        is_done_called=False,
        done_ok=False,
    )
    assert h0.advanced is False

    # 抬离安全净空后自动交接到第 2 阶段（罩落）
    h1 = runner.evaluate_handover(
        tool_name="descend_and_pick",
        tool_out={"holding": True},
        holding_now=True,
        z_mm=105.0,
        grasp_z=10.0,
        blocked=False,
        placed_ok=False,
        is_done_called=False,
        done_ok=False,
    )
    assert h1.advanced is True
    assert runner.current is not None and runner.current.index == 2
    assert runner.current_is_place_phase(False) is True
    assert "place_height_mm=75" in runner.build_subtask_prompt_note()

    # verifier 正确识别“盖”为放置/罩扣任务
    chk_fail = verify_done(
        success=True,
        instruction="把纸杯盖到小球上",
        blocked=False,
        aborted=False,
        close_commanded=True,
        last_holding=True,
        ever_held=True,
        z_mm=100.0,
        grasp_z=10.0,
        placed_ok=False,
    )
    assert chk_fail.ok is False

    chk_ok = verify_done(
        success=True,
        instruction="把纸杯盖到小球上",
        blocked=False,
        aborted=False,
        close_commanded=False,
        last_holding=False,
        ever_held=True,
        z_mm=100.0,
        grasp_z=10.0,
        placed_ok=True,
    )
    assert chk_ok.ok is True


def test_simple_task_bypasses_planner_completely_in_closed_loop() -> None:
    """回归保证：简单指令在完整闭环中绝对不会调用 plan_complex_task，零额外开销。"""
    planner_calls = 0

    def spy_planner(**kwargs):
        nonlocal planner_calls
        planner_calls += 1
        return plan_complex_task(**kwargs)

    scripted = [
        {
            "tool_name": "done",
            "tool_args": {"success": False, "summary": "fast-path-check"},
            "thought": "exit",
            "latency_ms": 10,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c1",
        }
    ]
    it = iter(scripted)
    spec = AgentRunSpec(instruction="把小球拿起来", max_motion_s=30.0, dry_run=True)
    state.begin("sess_simple_fast", spec.instruction, True, 30.0)

    with (
        patch("so101.agent.loop.plan_complex_task", side_effect=spy_planner),
        patch("so101.agent.loop.call_llm_step", side_effect=lambda *a, **k: next(it)),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
    ):
        run_closed_loop(
            "sess_simple_fast",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: None,  # type: ignore[return-value]
            get_ticks=lambda: dict(kinematics.SAFE_HOME_TICKS),
            append_step=state.append_step,
        )

    assert planner_calls == 0
    assert state.snapshot()["plan"] == []


def test_tall_held_cup_transit_clearance_lifts_high_above_ball() -> None:
    """持有 90mm 倒扣纸杯去罩 65mm 网球时，高位越障高度 clear_z 必须 >= 175mm 且先原地垂直抬升防斜切撞球。"""
    from so101.motion.calibrated_pick import execute_place_xy
    from so101.domain.pose import MotionResult

    # 构造抓起纸杯后悬停在 (194.7, 127.7, 130.5) 的起始关节刻度（夹爪挤压至 2063 tick ≈ 32%）
    sol_start, _, _ = kinematics.solve_ik_flexible_pitch(194.7, 127.7, 130.5, preferred_pitch_deg=80.0, roll_deg=-90.0)
    assert sol_start is not None
    start_ticks = dict(sol_start)
    start_ticks[6] = 2063

    linear_calls: list[tuple[float, float, float]] = []

    def fake_linear(bus, ticks, *, tx, ty, tz, **kwargs):
        linear_calls.append((round(tx, 1), round(ty, 1), round(tz, 1)))
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=kwargs.get("pitch_deg", 85.0), roll_deg=-90.0)
        nxt = dict(ticks)
        if sol:
            nxt.update(sol)
        return nxt, 0.4, False, False, ""

    def fake_path(bus, ticks, wps, **kwargs):
        last = dict(wps[-1])
        return MotionResult(achieved_ticks=last, achieved_pose=kinematics.fk_ticks(last), elapsed_s=0.6, blocked=False, aborted=False)

    with (
        patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=fake_linear),
        patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=fake_path),
        patch("so101.motion.calibrated_pick.motion.execute_gripper", return_value={"elapsed_s": 0.2, "aborted": False, "holding": False}),
        patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda bus, fb: dict(fb)),
    ):
        res = execute_place_xy(
            object(),  # type: ignore[arg-type]
            start_ticks,
            place_x_mm=271.0,
            place_y_mm=4.8,
            surface_z_mm=-4.0,
            place_height_mm=90.0,
            held_width_mm=38.0,
            held_height_mm=90.0,
            target_height_mm=0.0,
        )

    assert res["ok"] is True
    # 连续物理模型：90mm 高物体自动抬高至 >= 180mm，且先原地纯垂直抬升防斜切
    assert res["clear_z_mm"] >= 180.0, f"clear_z_mm too low: {res['clear_z_mm']}"
    assert len(linear_calls) >= 2
    assert abs(linear_calls[0][0] - 194.7) < 3.0
    assert abs(linear_calls[0][2] - res["clear_z_mm"]) < 1.0

    # 同样逻辑对 12mm 扁平小物体自动保持紧凑低巡航，不虚高浪费时间
    linear_calls.clear()
    with (
        patch("so101.motion.calibrated_pick._move_cartesian_linear", side_effect=fake_linear),
        patch("so101.motion.calibrated_pick.motion.execute_cartesian_path", side_effect=fake_path),
        patch("so101.motion.calibrated_pick.motion.execute_gripper", return_value={"elapsed_s": 0.2, "aborted": False, "holding": False}),
        patch("so101.motion.calibrated_pick.motion.read_arm_ticks", side_effect=lambda bus, fb: dict(fb)),
    ):
        res_small = execute_place_xy(
            object(),  # type: ignore[arg-type]
            start_ticks,
            place_x_mm=271.0,
            place_y_mm=4.8,
            surface_z_mm=-4.0,
            place_height_mm=15.0,
            held_width_mm=15.0,
            held_height_mm=12.0,
            target_height_mm=0.0,
        )
    assert res_small["ok"] is True
    assert res_small["clear_z_mm"] <= 140.0
    assert res["clear_z_mm"] > res_small["clear_z_mm"] + 40.0


def test_multi_object_pick_place_handover_and_six_subtask_cap() -> None:
    """多物体分类任务支持 pick_place 一体阶段、最多 6 步拆解与自动回扫描位交接。"""
    plan = plan_complex_task(
        instruction="把熟番茄放到框里，把生的放到杯子里",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "熟番茄入木框",
                        "instruction": "把红色小番茄（约22mm）抓起放到木框里",
                        "goal_type": "pick_place",
                        "place_height_hint_mm": 65,
                    },
                    {
                        "title": "生番茄入纸杯",
                        "instruction": "把青色小番茄（约22mm）抓起放到纸杯里",
                        "goal_type": "pick_place",
                        "place_height_hint_mm": 100,
                    },
                ],
            },
            "latency_ms": 900,
        },
    )
    assert plan.used_planner is True
    assert len(plan.subtasks) == 2
    assert plan.subtasks[0].goal_type == "pick_place"

    runner = SubtaskRunner("把熟番茄放到框里，把生的放到杯子里")
    assert runner.activate(plan) is True
    assert runner.current_is_place_phase(False) is True
    note1 = runner.build_subtask_prompt_note()
    assert "熟番茄入木框" in note1 and "生番茄入纸杯" in note1
    assert "切勿在此步提前宣布总任务完成" in note1

    # 第 1 个物体接力放置完成 → 自动交接到第 2 个物体并触发回扫描位 + 重置放置标志
    h = runner.evaluate_handover(
        tool_name="descend_and_pick",
        tool_out={"ok": True, "placed": True, "holding": False},
        holding_now=False,
        z_mm=80.0,
        grasp_z=10.0,
        blocked=False,
        placed_ok=True,
        is_done_called=False,
        done_ok=False,
    )
    assert h.advanced is True
    assert h.need_rescan is True
    assert h.reset_place_flags is True
    assert runner.current is not None and runner.current.index == 2
    assert "[已完成] 1." in runner.build_subtask_prompt_note()
    assert "[当前] 2." in runner.build_subtask_prompt_note()


