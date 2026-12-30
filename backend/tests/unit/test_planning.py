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

    path_wps_list: list[list[dict[str, float]]] = []

    def fake_path(bus, ticks, wps, **kwargs):
        path_wps_list.append([kinematics.fk_ticks(w) for w in wps])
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
    # 连续物理模型：90mm 高物体自动抬高至 >= 180mm，且首路点先原地纯垂直抬升（紧融合）防斜切
    assert res["clear_z_mm"] >= 180.0, f"clear_z_mm too low: {res['clear_z_mm']}"
    assert len(path_wps_list) >= 1 and len(path_wps_list[0]) >= 3
    assert abs(path_wps_list[0][0]["x_mm"] - 194.7) < 3.0
    assert abs(path_wps_list[0][0]["z_mm"] - res["clear_z_mm"]) < 2.0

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


def test_multi_object_handover_reuses_cached_scan_without_rescan() -> None:
    """有缓存首帧全景扫描图时，多物体交接直接复用首帧直飞下一目标而不回扫。"""
    plan = plan_complex_task(
        instruction="把熟番茄放到框里，把生的放到杯子里",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {"title": "熟番茄入木框", "instruction": "抓红果放木框", "goal_type": "pick_place"},
                    {"title": "生番茄入纸杯", "instruction": "抓青果放纸杯", "goal_type": "pick_place"},
                ],
            },
            "latency_ms": 500,
        },
    )
    runner = SubtaskRunner("把熟番茄放到框里，把生的放到杯子里")
    assert runner.activate(plan) is True
    assert runner.next_needs_rescan(has_cached_scan=False) is True
    assert runner.next_needs_rescan(has_cached_scan=True) is False
    h = runner.evaluate_handover(
        tool_name="hover_pixel",
        tool_out={"ok": True, "placed": True, "holding": False},
        holding_now=False,
        z_mm=80.0,
        grasp_z=10.0,
        blocked=False,
        placed_ok=True,
        is_done_called=False,
        done_ok=False,
        has_cached_scan=True,
    )
    assert h.advanced is True
    assert h.need_rescan is False
    assert h.reuse_initial_scan is True
    assert h.reset_place_flags is True


def test_observe_text_reusing_cached_scan_not_hover_overhead() -> None:
    """复用首帧全景扫描图时，观测文本不得误标为悬停俯拍。"""
    from so101.agent.observe import build_observation_text

    txt = build_observation_text(
        step_idx=1,
        instruction="抓青果放纸杯",
        curr_ticks={1: 2048, 2: 1800, 3: 2200, 4: 1950, 5: 2048, 6: 2400},
        curr_pose={"x_mm": 220.0, "y_mm": -30.0, "z_mm": 80.0, "pitch_deg": 85.0, "roll_deg": 0.0, "gripper_pct": 100.0},
        holding_est=False,
        at_scan_pose=False,
        held_object_width_mm=None,
        surface_z_mm=-90.0,
        table_plane=None,
        is_place_task=True,
        placed_ok=False,
        ever_held=False,
        wants_home=False,
        at_home_after_task=False,
        grasp_z=-72.0,
        max_motion_s=60.0,
        motion_used=15.0,
        recent_steps=[],
        last_motion_alert="",
        has_initial_empty_scan=True,
        reusing_cached_scan=True,
    )
    assert "正上方悬停俯拍" not in txt
    assert "已复用初始空爪全景扫描图" in txt
    assert "hover_pixel" in txt


def test_subtask_runner_peek_next_and_prompt_note_for_index() -> None:
    """peek_next 与 build_subtask_prompt_note_for_index 准确生成未来阶段提示且不改变当前进度。"""
    plan = plan_complex_task(
        instruction="把三颗水果分类放到盒子里",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {"title": "红果1入熟盒", "instruction": "抓红果1放熟盒", "goal_type": "pick_place"},
                    {"title": "青果1入生盒", "instruction": "抓青果1放生盒", "goal_type": "pick_place"},
                    {"title": "红果2入熟盒", "instruction": "抓红果2放熟盒", "goal_type": "pick_place"},
                ],
            },
            "latency_ms": 400,
        },
    )
    runner = SubtaskRunner("把三颗水果分类放到盒子里")
    assert runner.activate(plan) is True
    assert runner.current is not None and runner.current.index == 1
    nxt = runner.peek_next()
    assert nxt is not None and nxt.index == 2 and nxt.title == "青果1入生盒"
    note2 = runner.build_subtask_prompt_note_for_index(1)
    assert "[已完成] 1." in note2
    assert "[当前] 2." in note2
    assert "[待执行] 3." in note2
    assert "抓青果1放生盒" in note2
    # 不得修改内部当前阶段索引
    assert runner.current.index == 1
    assert runner.build_subtask_prompt_note_for_index(99) == ""


def test_planner_budget_bool_tolerance_and_no_xy_mismatch() -> None:
    """Planner 具备充足 max_tokens、容忍字符串布尔值、不再向用户提示塞入错位基座 (X, Y) 坐标。"""
    captured_kwargs: dict = {}
    captured_prompt: list[str] = []

    def fake_llm(cfg, messages, tools, **kwargs):
        captured_kwargs.update(kwargs)
        user_content = messages[1]["content"]
        captured_prompt.append(str(user_content[0]["text"]))
        return {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "红番茄放左盒",
                        "instruction": "把红番茄放进左侧木盒",
                        "goal_type": "pick_place",
                        "source_instances": [
                            {"source": "左下红番茄", "at_destination": "false"},
                            {"source": "左盒内红番茄", "at_destination": "true"},
                        ],
                    }
                ],
            },
            "latency_ms": 600,
        }

    plan = plan_complex_task(
        instruction="把桌上的番茄分类放好",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=fake_llm,
        scene_3d_summary=[
            {"x_mm": 210.0, "y_mm": 50.0, "height_mm": 35.0, "span_mm": 40.0},
            {"x_mm": 280.0, "y_mm": -60.0, "height_mm": 85.0, "span_mm": 70.0},
        ],
    )
    assert captured_kwargs.get("max_tokens") == 2560
    assert captured_prompt
    assert "35~85mm" in captured_prompt[0]
    assert "X≈" not in captured_prompt[0] and "Y≈" not in captured_prompt[0]
    assert plan.used_planner is True
    assert len(plan.subtasks) == 1
    assert "左下红番茄" in plan.subtasks[0].instruction
    assert "当前画面" in plan.subtasks[0].instruction
    assert "初始全景" not in plan.subtasks[0].instruction


def test_complex_cover_loop_rebuilds_stage1_obs_and_no_consecutive_user_msgs() -> None:
    """复杂任务首帧激活后应按子阶段 1 重建观测文本，且 [pick]->[cover] 交接绝不发出连续两条 user 消息。"""
    import copy
    from so101.agent.planning.decomposer import SubtaskItem, TaskPlan

    fake_plan = TaskPlan(
        feasible=True,
        used_planner=True,
        latency_ms=420,
        subtasks=[
            SubtaskItem(index=1, title="抓起倒扣纸杯", instruction="抓起倒扣纸杯", goal_type="pick", status="running"),
            SubtaskItem(
                index=2,
                title="罩落到小球上",
                instruction="将纸杯罩落到小球上",
                goal_type="cover",
                place_height_hint_mm=75.0,
                status="pending",
            ),
        ],
    )

    seen_messages: list[list[dict]] = []
    call_idx = 0

    def fake_llm(cfg, messages, tools, **kwargs):
        nonlocal call_idx
        seen_messages.append(copy.deepcopy(messages))
        call_idx += 1
        if call_idx == 1:
            return {
                "tool_name": "descend_and_pick",
                "tool_args": {"object_height_mm": 80, "why": "抓起纸杯"},
                "thought": "抓起纸杯",
                "latency_ms": 15,
                "has_native_tool_call": True,
                "assistant_message": {
                    "role": "assistant",
                    "content": "",
                    "tool_calls": [
                        {
                            "id": "c1",
                            "type": "function",
                            "function": {"name": "descend_and_pick", "arguments": '{"object_height_mm": 80}'},
                        }
                    ],
                },
                "tool_call_id": "c1",
            }
        return {
            "tool_name": "done",
            "tool_args": {"success": False, "summary": "stop-after-stage2-check"},
            "thought": "exit",
            "latency_ms": 10,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c2",
        }

    def fake_dispatch(ctx, tool_name, tool_args, curr_ticks):
        if tool_name == "descend_and_pick":
            ctx.ever_held = True
            ctx.last_holding = True
            ctx.close_commanded = True
            ctx.at_scan_pose = False
            if ctx.dry_arm is not None:
                ctx.dry_arm.ticks[6] = kinematics.gripper_close_tick() + 250
            return (
                {"ok": True, "holding": True, "achieved": {"x_mm": 210.0, "y_mm": 20.0, "z_mm": 120.0}},
                0.5,
                False,
                False,
                True,
            )
        return ({"ok": False, "summary": "stop-after-stage2-check"}, 0.0, True, False, True)

    spec = AgentRunSpec(instruction="把纸杯盖到小球上", max_motion_s=40.0, dry_run=True)
    state.begin("sess_cover_msg_seq", spec.instruction, True, 40.0)

    with (
        patch("so101.agent.loop.plan_complex_task", return_value=fake_plan),
        patch("so101.agent.loop.call_llm_step", side_effect=fake_llm),
        patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
        patch(
            "so101.agent.loop.load_handeye_calibration",
            return_value={"scan_ticks": dict(kinematics.SAFE_HOME_TICKS), "surface_z_mm": 0.0},
        ),
        patch("so101.agent.loop.check_handeye_reprojection", return_value={"ok": True}),
    ):
        run_closed_loop(
            "sess_cover_msg_seq",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: None,  # type: ignore[return-value]
            get_ticks=lambda: dict(kinematics.SAFE_HOME_TICKS),
            append_step=state.append_step,
        )

    assert len(seen_messages) == 2

    # Turn 1：阶段 1 首帧观测文本已按子任务 1 重建，不残留总指令且不重复注入 subtask_note
    m1 = seen_messages[0]
    assert [m["role"] for m in m1] == ["system", "user"]
    txt1 = str(m1[1]["content"][0]["text"])
    assert "用户任务：抓起倒扣纸杯" in txt1
    assert "尚未夹住目标" in txt1
    assert "阶段 1/2" not in txt1
    assert "【复杂任务全局规划" not in txt1
    assert "【复杂任务全局规划" in str(m1[0]["content"])

    # Turn 2：[pick] -> [cover] 交接后严格保持 system -> user（无连续 user），初始扫描图合并入同一条 user 且步骤历史隔离
    m2 = seen_messages[1]
    assert [m["role"] for m in m2] == ["system", "user"]
    parts2 = m2[1]["content"]
    img_parts2 = [p for p in parts2 if isinstance(p, dict) and p.get("type") == "image_url"]
    assert len(img_parts2) == 2
    txt2 = str(parts2[0]["text"])
    assert "用户任务：将纸杯罩落到小球上" in txt2
    assert "（尚无历史步骤）" in txt2
    assert "descend_and_pick" not in txt2


def test_multi_pick_place_handover_isolates_steps_and_clears_place_cache() -> None:
    """多阶段 pick_place 交接后，步骤历史完全隔离且跨阶段放置坐标缓存被彻底清空。"""
    import copy
    from so101.agent.planning.decomposer import SubtaskItem, TaskPlan

    fake_plan = TaskPlan(
        feasible=True,
        used_planner=True,
        latency_ms=300,
        subtasks=[
            SubtaskItem(index=1, title="红球放左盒", instruction="把红球放到左盒", goal_type="pick_place", status="running"),
            SubtaskItem(index=2, title="绿球放左盒", instruction="把绿球放到左盒", goal_type="pick_place", status="pending"),
        ],
    )

    seen_messages: list[list[dict]] = []
    cache_after_handover: list[dict] = []
    call_idx = 0

    def fake_llm(cfg, messages, tools, **kwargs):
        nonlocal call_idx
        seen_messages.append(copy.deepcopy(messages))
        call_idx += 1
        if call_idx == 1:
            return {
                "tool_name": "descend_and_pick",
                "tool_args": {"object_height_mm": 30, "place_height_mm": 60, "why": "抓放红球"},
                "thought": "抓放红球",
                "latency_ms": 15,
                "has_native_tool_call": True,
                "assistant_message": {
                    "role": "assistant",
                    "content": "",
                    "tool_calls": [
                        {
                            "id": "c1",
                            "type": "function",
                            "function": {"name": "descend_and_pick", "arguments": '{"object_height_mm": 30}'},
                        }
                    ],
                },
                "tool_call_id": "c1",
            }
        return {
            "tool_name": "done",
            "tool_args": {"success": False, "summary": "stop-after-stage2-cache-check"},
            "thought": "exit",
            "latency_ms": 10,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c2",
        }

    def fake_dispatch(ctx, tool_name, tool_args, curr_ticks):
        if tool_name == "descend_and_pick":
            ctx._store_place_cache(250.0, 220.0, 50.0, {"ok": True, "u": 252.0, "v": 221.0, "why": "stage1"})
            ctx.ever_held = True
            ctx.placed_ok = True
            ctx.last_holding = False
            ctx.at_scan_pose = True
            return (
                {"ok": True, "placed": True, "holding": False, "achieved": {"x_mm": 200.0, "y_mm": 0.0, "z_mm": 90.0}},
                0.8,
                False,
                False,
                False,
            )
        cache_after_handover.append(list(ctx._refined_place_cache))
        return ({"ok": False, "summary": "stop-after-stage2-cache-check"}, 0.0, True, False, False)

    spec = AgentRunSpec(instruction="把红球放到左盒，把绿球放到左盒", max_motion_s=40.0, dry_run=True)
    state.begin("sess_sort_cache_clear", spec.instruction, True, 40.0)

    with (
        patch("so101.agent.loop.plan_complex_task", return_value=fake_plan),
        patch("so101.agent.loop.call_llm_step", side_effect=fake_llm),
        patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
    ):
        run_closed_loop(
            "sess_sort_cache_clear",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: None,  # type: ignore[return-value]
            get_ticks=lambda: dict(kinematics.SAFE_HOME_TICKS),
            append_step=state.append_step,
        )

    assert len(seen_messages) == 2
    assert cache_after_handover == [[]]
    txt2 = str(seen_messages[1][1]["content"][0]["text"])
    assert "用户任务：把绿球放到左盒" in txt2
    assert "（尚无历史步骤）" in txt2
    assert "placed=true" not in txt2


def test_planner_caps_pick_place_subtasks_to_explicit_instruction_count() -> None:
    """复现 f29f407cf3c6：指令明确写“3个打印件分类到两个框”，Planner 误拆 4 条 pick_place 时须截断为 3 条。"""
    from so101.agent.planning.decomposer import _extract_explicit_item_count, plan_complex_task

    assert _extract_explicit_item_count("根据颜色不同，将3个打印件分类到两个框中") == 3
    assert _extract_explicit_item_count("把桌面上的两个螺丝刀捡起来放到收纳筐里") == 2
    assert _extract_explicit_item_count("把2个红果和1个青果放到框里") == 3
    assert _extract_explicit_item_count("把水果分类到两个框中") is None
    assert _extract_explicit_item_count("各拿一个放到框里") is None

    def fake_caller(cfg, messages, tools, **kwargs):
        return {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {"title": "中上黑件放右上框", "instruction": "抓中上黑件放右上框", "goal_type": "pick_place"},
                    {"title": "中左黑件放右上框", "instruction": "抓中左黑件放右上框", "goal_type": "pick_place"},
                    {"title": "中间白件放右下框", "instruction": "抓中间白件放右下框", "goal_type": "pick_place"},
                    {"title": "左下白件放右下框", "instruction": "抓左下白件放右下框", "goal_type": "pick_place"},
                ],
            },
            "latency_ms": 1200,
        }

    plan = plan_complex_task(
        instruction="根据颜色不同，将3个打印件分类到两个框中",
        scan_image_b64="AA==",
        cfg={"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
        llm_caller=fake_caller,
    )
    assert plan.used_planner is True
    assert len(plan.subtasks) == 3
    assert [s.index for s in plan.subtasks] == [1, 2, 3]
    assert [s.status for s in plan.subtasks] == ["running", "pending", "pending"]
    assert all("左下白件" not in s.title for s in plan.subtasks)


def test_loop_upfront_prefetches_all_pick_place_subtasks_without_blocking_on_place_prefetch() -> None:
    """激活 3 项 pick_place 计划后，非 dry_run 下须立刻并行预取阶段 2 与阶段 3（不等待 _place_prefetch），放下后零等待命中。"""
    import threading
    import time as _t
    from unittest.mock import MagicMock

    from so101.agent.loop import run_closed_loop
    from so101.agent.planning.models import SubtaskItem, TaskPlan
    from so101.agent.state import state

    fake_plan = TaskPlan(
        feasible=True,
        used_planner=True,
        subtasks=[
            SubtaskItem(index=1, title="黑件放右上框", instruction="把黑件放到右上框", goal_type="pick_place", status="running"),
            SubtaskItem(index=2, title="左白件放右下框", instruction="把左白件放到右下框", goal_type="pick_place", status="pending"),
            SubtaskItem(index=3, title="中白件放右下框", instruction="把中白件放到右下框", goal_type="pick_place", status="pending"),
        ],
    )
    lock = threading.Lock()
    prefetch_calls: list[tuple[str, float]] = []
    stage1_done_ev = threading.Event()
    main_calls: list[str] = []
    handover_times: list[float] = []

    def fake_llm(cfg, messages, *args, **kwargs):
        sys_txt = str(messages[0].get("content", ""))
        is_pref = threading.current_thread().name.startswith("next-subtask-")
        if is_pref:
            with lock:
                prefetch_calls.append((threading.current_thread().name, _t.monotonic()))
            return {
                "tool_name": "hover_pixel",
                "tool_args": {"u": 300, "v": 300, "object_width_mm": 35, "object_height_mm": 25},
                "thought": f"pref-{threading.current_thread().name}",
                "latency_ms": 120,
                "has_native_tool_call": True,
                "assistant_message": {"role": "assistant", "content": ""},
                "tool_call_id": f"p-{threading.current_thread().name}",
            }
        main_calls.append(sys_txt[:40])
        if len(main_calls) == 1:
            return {
                "tool_name": "hover_pixel",
                "tool_args": {"u": 400, "v": 200, "object_width_mm": 35, "object_height_mm": 25},
                "thought": "stage1",
                "latency_ms": 50,
                "has_native_tool_call": True,
                "assistant_message": {"role": "assistant", "content": ""},
                "tool_call_id": "m1",
            }
        return {
            "tool_name": "done",
            "tool_args": {"success": True, "summary": "ok"},
            "thought": "done",
            "latency_ms": 10,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "m_done",
        }

    def fake_dispatch(ctx, tool_name, tool_args, curr_ticks):
        if tool_name == "hover_pixel":
            # 模拟阶段 1 放置预取未完成（done Event 未 set），验证后台子任务预取不会因此阻塞
            if not stage1_done_ev.is_set():
                ctx._place_prefetch = {"done": threading.Event()}
                stage1_done_ev.set()
            ctx.ever_held = True
            ctx.placed_ok = True
            ctx.last_holding = False
            handover_times.append(_t.monotonic())
            return (
                {"ok": True, "placed": True, "holding": False, "achieved": {"x_mm": 200.0, "y_mm": 0.0, "z_mm": 80.0}},
                0.5,
                False,
                False,
                False,
            )
        return ({"ok": True, "summary": "ok"}, 0.0, True, True, False)

    spec = AgentRunSpec(instruction="根据颜色不同，将3个打印件分类到两个框中", max_motion_s=40.0, dry_run=False)
    state.begin("sess_upfront_prefetch", spec.instruction, False, 40.0)
    fake_bus = MagicMock()
    scan_ticks = {**kinematics.SAFE_HOME_TICKS, 6: kinematics.gripper_open_tick()}
    fake_calib = {
        "calibrated": True,
        "record_roll_deg": 0.0,
        "surface_z_mm": -100.0,
        "scan_ticks": dict(scan_ticks),
        "homography": [[0.2, 0, 140], [0, 0.2, -100], [0, 0, 1]],
    }
    with (
        patch("so101.agent.loop.settings_repo.get", side_effect=lambda k, *a: "/dev/video2" if k == "camera_device" else None),
        patch("so101.agent.loop.depth_hub.acquire_keepalive", return_value=None),
        patch("so101.agent.loop.depth_hub.release_keepalive"),
        patch("so101.agent.loop.load_handeye_calibration", return_value=fake_calib),
        patch("so101.agent.loop.check_handeye_reprojection", return_value={"ok": True}),
        patch("so101.agent.loop.safe_move_to_preset", return_value=(True, MagicMock(elapsed_s=0.0, aborted=False, blocked=False))),
        patch("so101.agent.loop.plan_complex_task", return_value=fake_plan),
        patch("so101.agent.loop._call_llm_with_format_retry", side_effect=fake_llm),
        patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.loop.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.agent.loop.camera_hub.current_seq", return_value=1),
        patch("so101.agent.loop.camera_hub.latest_jpeg", return_value=(1, 1.0, b"\xff\xd8\xff\xd9")),
        patch("so101.agent.loop.depth_hub.status_for_rgb", return_value={"available": False}),
        patch("so101.agent.loop.depth_hub.capture_for_rgb", return_value=None),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
    ):
        run_closed_loop(
            "sess_upfront_prefetch",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: fake_bus,
            get_ticks=lambda: dict(scan_ticks),
            append_step=state.append_step,
        )

    names = {n for n, _ in prefetch_calls}
    assert "next-subtask-2" in names
    assert "next-subtask-3" in names
    # 阶段 2 和阶段 3 均在主循环直接命中预取缓存，因此除阶段 1 外无需再调 main_calls 的 hover_pixel
    assert len(main_calls) == 1


def test_router_and_decomposer_detect_arbitrary_multi_item_quantities_and_restate() -> None:
    """复现 37761396fce7 / c9f73e69f84e：“把这四个打印件放到框里”与“保证框里有4个”须进入拆解且正确提取数量4。"""
    from so101.agent.planning.decomposer import _extract_explicit_item_count
    from so101.agent.planning.router import is_complex_instruction

    # 必须识别为多物体复杂任务
    for instr in (
        "把这四个打印件放到框里",
        "把四个打印件放到框里，保证框里有4个打印件",
        "把4个零件放到白框里",
        "把5颗水果放进篮子",
        "把2件黑色物体放到框里",
        "把这些打印件放到框里",
        "把两个盒子拿起来",
        "put four parts into the basket",
    ):
        assert is_complex_instruction(instr) is True, f"expected complex: {instr}"

    # 单物体任务仍走 Fast-Path，绝不误触发拆解
    for instr in (
        "把这个零件抓起来放白框里面",
        "把黑色打印件放到框里",
        "把一个黑色打印件放到两个框中左边那个",
        "把小球放到杯子里",
        "把盘子的螺丝拿起来",
        "把1个零件放到框里",
    ):
        assert is_complex_instruction(instr) is False, f"expected simple: {instr}"

    # 显式数量提取：避免“四个”与“保证框里有4个”重复累加变成 8
    assert _extract_explicit_item_count("把这四个打印件放到框里") == 4
    assert _extract_explicit_item_count("把四个打印件放到框里，保证框里有4个打印件") == 4
    assert _extract_explicit_item_count("保证框里有4个打印件") == 4
    assert _extract_explicit_item_count("把2个红果和3个青果放到框里") == 5


def test_loop_returns_to_home_after_success_only_when_gripper_empty() -> None:
    """智能体任务完成后：空爪自动回到示教初始位姿（保留示教夹爪刻度）；持物任务（如拿起来）绝不回初始位姿。"""
    from unittest.mock import MagicMock

    from so101.agent.loop import run_closed_loop
    from so101.agent.state import state

    home_ticks = {1: 2048, 2: 1450, 3: 2700, 4: 2250, 5: 2048, 6: 1200}
    scan_ticks = {1: 2048, 2: 1650, 3: 2500, 4: 2600, 5: 2048, 6: kinematics.gripper_open_tick()}
    place_end_ticks = {1: 2400, 2: 2000, 3: 2100, 4: 2700, 5: 2200, 6: kinematics.gripper_open_tick()}
    pick_hold_ticks = {1: 2200, 2: 1900, 3: 2200, 4: 2600, 5: 2048, 6: 1550}
    fake_calib = {
        "calibrated": True,
        "record_roll_deg": 0.0,
        "surface_z_mm": -100.0,
        "scan_ticks": dict(scan_ticks),
        "homography": [[0.2, 0, 140], [0, 0.2, -100], [0, 0, 1]],
    }

    def _run_case(instruction: str, holding_after: bool, end_ticks: dict[int, int]) -> list[dict[int, int]]:
        preset_targets: list[dict[int, int]] = []
        step_done = [False]

        def fake_preset(_bus, _cur, tgt, **_kw):
            preset_targets.append(dict(tgt))
            return True, MagicMock(elapsed_s=0.4, aborted=False, blocked=False, achieved_ticks=dict(tgt))

        def fake_llm(*_a, **_kw):
            return {
                "tool_name": "hover_pixel",
                "tool_args": {"u": 400, "v": 300, "object_width_mm": 30, "object_height_mm": 25},
                "thought": "go",
                "latency_ms": 20,
                "has_native_tool_call": True,
                "assistant_message": {"role": "assistant", "content": ""},
                "tool_call_id": "c1",
            }

        def fake_dispatch(ctx, _name, _args, _ticks):
            step_done[0] = True
            ctx.ever_held = True
            ctx.placed_ok = not holding_after
            ctx.last_holding = holding_after
            ctx.close_commanded = holding_after
            return (
                {
                    "ok": True,
                    "placed": not holding_after,
                    "holding": holding_after,
                    "achieved": {"x_mm": 200.0, "y_mm": 0.0, "z_mm": 60.0},
                },
                0.8,
                False,
                False,
                holding_after,
            )

        spec = AgentRunSpec(instruction=instruction, max_motion_s=40.0, dry_run=False)
        state.begin("sess_auto_home", spec.instruction, False, 40.0)
        with (
            patch("so101.agent.loop.settings_repo.get", side_effect=lambda k, *a: "/dev/video2" if k == "camera_device" else None),
            patch("so101.agent.loop.depth_hub.acquire_keepalive", return_value=None),
            patch("so101.agent.loop.depth_hub.release_keepalive"),
            patch("so101.agent.loop.load_handeye_calibration", return_value=fake_calib),
            patch("so101.agent.loop.check_handeye_reprojection", return_value={"ok": True}),
            patch("so101.agent.loop.safe_move_to_preset", side_effect=fake_preset),
            patch("so101.agent.loop._call_llm_with_format_retry", side_effect=fake_llm),
            patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
            patch("so101.agent.loop.agent_repo.add_step"),
            patch("so101.agent.loop.agent_repo.finish_session"),
            patch("so101.agent.loop.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
            patch("so101.agent.loop.camera_hub.current_seq", return_value=1),
            patch("so101.agent.loop.camera_hub.latest_jpeg", return_value=(1, 1.0, b"\xff\xd8\xff\xd9")),
            patch("so101.agent.loop.depth_hub.status_for_rgb", return_value={"available": False}),
            patch("so101.agent.loop.depth_hub.capture_for_rgb", return_value=None),
            patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
        ):
            run_closed_loop(
                "sess_auto_home",
                spec,
                {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
                get_bus=lambda: MagicMock(),
                get_ticks=lambda: dict(end_ticks if step_done[0] else scan_ticks),
                append_step=state.append_step,
                get_home_ticks=lambda: dict(home_ticks),
            )
        return preset_targets

    # 1) 放物完成且空爪：必须自动回到示教初始位姿（含示教 J6=1200）
    targets_empty = _run_case("把黑色打印件放到框里", holding_after=False, end_ticks=place_end_ticks)
    assert targets_empty[-1] == home_ticks

    # 2) 纯抓取完成且仍夹着物体：绝不回初始位姿
    targets_holding = _run_case("把盘子的螺丝拿起来", holding_after=True, end_ticks=pick_hold_ticks)
    assert home_ticks not in targets_holding


def test_destination_label_prompt_note_and_anti_mixup_guardrail() -> None:
    """多容器分类：校验 destination_label 解析/防混框提示、跨类冲突拦截纠偏与同类大幅漂移回锁。"""
    from unittest.mock import MagicMock

    plan = plan_complex_task(
        instruction="根据颜色不同，将3个打印件分类到两个框中",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "左上黑件放右上浅盒",
                        "instruction": "抓取左上黑色打印件放到右上浅白盒中",
                        "goal_type": "pick_place",
                        "destination_label": "右上浅白盒",
                    },
                    {
                        "title": "中上黑件放右上浅盒",
                        "instruction": "抓取中上黑色打印件放到右上浅白盒中",
                        "goal_type": "pick_place",
                        "destination_label": "右上浅白盒",
                    },
                    {
                        "title": "中左白件放右下高网框",
                        "instruction": "抓取中左白色打印件放到右下高网框中",
                        "goal_type": "pick_place",
                        "destination_label": "右下高网框",
                    },
                ],
            },
            "latency_ms": 500,
        },
    )
    assert [s.destination_label for s in plan.subtasks] == ["右上浅白盒", "右上浅白盒", "右下高网框"]

    runner = SubtaskRunner("根据颜色不同，将3个打印件分类到两个框中")
    assert runner.activate(plan) is True
    note_s3 = runner.build_subtask_prompt_note_for_index(2)
    assert "右下高网框" in note_s3 and "右上浅白盒" in note_s3 and "防混框" in note_s3

    scan_ticks = {1: 2048, 2: 1650, 3: 2500, 4: 2600, 5: 2048, 6: kinematics.gripper_open_tick()}
    fake_calib = {
        "calibrated": True,
        "record_roll_deg": 0.0,
        "surface_z_mm": -100.0,
        "scan_ticks": dict(scan_ticks),
        "homography": [[0.2, 0, 140], [0, 0.2, -100], [0, 0, 1]],
    }

    # 模拟 4 次主循环 LLM 调用（包含阶段 3 冲突后的原地纠偏重试）：
    # 1) 阶段 1（黑件 -> 右上浅白盒）：正常输出 (750, 200)
    # 2) 阶段 2（黑件 -> 右上浅白盒）：误漂移到 (780, 520) -> 护栏自动回锁至 (750, 200)
    # 3) 阶段 3（白件 -> 右下高网框）：误指向已占用容器「右上浅白盒」附近的 (760, 210) -> 护栏拦截并重试
    # 4) 阶段 3 纠偏重试：收到【防混框纠偏】后正确输出 (780, 520)
    llm_responses = [
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 250, "v": 200, "place_u": 750, "place_v": 200, "object_width_mm": 30, "object_height_mm": 25},
            "thought": "s1",
            "latency_ms": 20,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c1",
        },
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 350, "v": 250, "place_u": 780, "place_v": 520, "object_width_mm": 30, "object_height_mm": 25},
            "thought": "s2_drift",
            "latency_ms": 20,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c2",
        },
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 280, "v": 500, "place_u": 760, "place_v": 210, "object_width_mm": 30, "object_height_mm": 25},
            "thought": "s3_conflict",
            "latency_ms": 20,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c3",
        },
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 280, "v": 500, "place_u": 780, "place_v": 520, "object_width_mm": 30, "object_height_mm": 25},
            "thought": "s3_fixed",
            "latency_ms": 25,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c4",
        },
    ]
    llm_idx = [0]
    retry_prompts: list[str] = []
    dispatched_places: list[tuple[float, float]] = []

    import threading

    def fake_llm(_cfg, msgs, **_kw):
        # 后台 prefetch 线程快速返回空工具以回退主循环直调，避免单元测试串行竞态或等待
        if threading.current_thread().name.startswith("next-subtask-"):
            return {"tool_name": "", "tool_args": {}, "thought": "", "latency_ms": 1}
        if msgs and isinstance(msgs[-1].get("content"), str) and "防混框纠偏" in msgs[-1]["content"]:
            retry_prompts.append(msgs[-1]["content"])
        i = llm_idx[0]
        llm_idx[0] += 1
        return dict(llm_responses[min(i, len(llm_responses) - 1)])

    def fake_dispatch(ctx, name, args, _ticks):
        assert name == "hover_pixel"
        pu, pv = float(args["place_u"]), float(args["place_v"])
        dispatched_places.append((pu, pv))
        ctx.last_pick_scan_uv = (float(args["u"]), float(args["v"]))
        ctx.saved_place_uv = (pu, pv)
        ctx.ever_held = True
        ctx.placed_ok = True
        ctx.last_holding = False
        ctx.close_commanded = False
        return (
            {
                "ok": True,
                "placed": True,
                "holding": False,
                "achieved": {"x_mm": 200.0, "y_mm": 0.0, "z_mm": 60.0},
            },
            0.6,
            False,
            False,
            False,
        )

    spec = AgentRunSpec(instruction="根据颜色不同，将3个打印件分类到两个框中", max_motion_s=80.0, dry_run=False)
    state.begin("sess_anti_mixup", spec.instruction, False, 80.0)
    with (
        patch("so101.agent.loop.settings_repo.get", side_effect=lambda k, *a: "/dev/video2" if k == "camera_device" else None),
        patch("so101.agent.loop.depth_hub.acquire_keepalive", return_value=None),
        patch("so101.agent.loop.depth_hub.release_keepalive"),
        patch("so101.agent.loop.load_handeye_calibration", return_value=fake_calib),
        patch("so101.agent.loop.check_handeye_reprojection", return_value={"ok": True}),
        patch("so101.agent.loop.safe_move_to_preset", return_value=(True, MagicMock(elapsed_s=0.3, aborted=False, blocked=False, achieved_ticks=dict(scan_ticks)))),
        patch("so101.agent.loop.plan_complex_task", return_value=plan),
        patch("so101.agent.loop._call_llm_with_format_retry", side_effect=fake_llm),
        patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.loop.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.agent.loop.camera_hub.current_seq", return_value=1),
        patch("so101.agent.loop.camera_hub.latest_jpeg", return_value=(1, 1.0, b"\xff\xd8\xff\xd9")),
        patch("so101.agent.loop.depth_hub.status_for_rgb", return_value={"available": False}),
        patch("so101.agent.loop.depth_hub.capture_for_rgb", return_value=None),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
    ):
        run_closed_loop(
            "sess_anti_mixup",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: MagicMock(),
            get_ticks=lambda: dict(scan_ticks),
            append_step=state.append_step,
        )

    assert len(retry_prompts) == 1
    assert "右上浅白盒" in retry_prompts[0] and "右下高网框" in retry_prompts[0]
    assert dispatched_places == [
        (750.0, 200.0),  # 阶段 1：右上浅白盒
        (750.0, 200.0),  # 阶段 2：同目的地漂移自动回锁至 (750, 200)
        (780.0, 520.0),  # 阶段 3：跨类冲突纠偏后落入右下高网框
    ]


def test_same_container_verified_center_converges_edge_drift() -> None:
    """复现 7f28a04fbe98 第 2 步：阶段 1 精准投放在精读中心 (830, 125) 后，阶段 2 偏左 70 格 (760, 130) 须自动收敛至 (830, 125) 防撞框壁。"""
    import threading
    from unittest.mock import MagicMock

    plan = plan_complex_task(
        instruction="把两个黑件放到右上浅框中",
        scan_image_b64="AAAA",
        cfg={"llm_model": "qwen3.8-flash"},
        llm_caller=lambda *a, **k: {
            "tool_name": "submit_task_plan",
            "tool_args": {
                "feasible": True,
                "subtasks": [
                    {
                        "title": "左上黑件放浅框",
                        "instruction": "抓取左上黑色打印件放到右上浅白框中",
                        "goal_type": "pick_place",
                        "destination_label": "右上浅白框",
                    },
                    {
                        "title": "中上黑件放浅框",
                        "instruction": "抓取中上黑色打印件放到右上浅白框中",
                        "goal_type": "pick_place",
                        "destination_label": "右上浅白框",
                    },
                ],
            },
            "latency_ms": 400,
        },
    )
    scan_ticks = {1: 2048, 2: 1650, 3: 2500, 4: 2600, 5: 2048, 6: kinematics.gripper_open_tick()}
    fake_calib = {
        "calibrated": True,
        "record_roll_deg": 0.0,
        "surface_z_mm": -100.0,
        "scan_ticks": dict(scan_ticks),
        "homography": [[0.2, 0, 140], [0, 0.2, -100], [0, 0, 1]],
    }
    calls = [
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 250, "v": 105, "place_u": 830, "place_v": 130, "object_width_mm": 35, "object_height_mm": 25},
            "thought": "s1",
            "latency_ms": 20,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c1",
        },
        {
            "tool_name": "hover_pixel",
            "tool_args": {"u": 450, "v": 160, "place_u": 760, "place_v": 130, "object_width_mm": 35, "object_height_mm": 25},
            "thought": "s2_edge_drift",
            "latency_ms": 20,
            "has_native_tool_call": True,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c2",
        },
    ]
    idx = [0]
    dispatched_places: list[tuple[float, float]] = []

    def fake_llm(_cfg, _msgs, **_kw):
        if threading.current_thread().name.startswith("next-subtask-"):
            return {"tool_name": "", "tool_args": {}, "thought": "", "latency_ms": 1}
        i = idx[0]
        idx[0] += 1
        return dict(calls[min(i, len(calls) - 1)])

    def fake_dispatch(ctx, _name, args, _ticks):
        pu, pv = float(args["place_u"]), float(args["place_v"])
        dispatched_places.append((pu, pv))
        ctx.last_pick_scan_uv = (float(args["u"]), float(args["v"]))
        ctx.saved_place_uv = (pu, pv)
        ctx.ever_held = True
        ctx.placed_ok = True
        ctx.last_holding = False
        ctx.close_commanded = False
        # 阶段 1 模拟 3x 精读微调至 (830.0, 125.0) 且无碰撞精准落位（release_xy_err_mm=3.6）
        refined_uv = [830.0, 125.0] if len(dispatched_places) == 1 else [pu, pv]
        return (
            {
                "ok": True,
                "placed": True,
                "holding": False,
                "pixel_uv": refined_uv,
                "release_xy_err_mm": 3.6,
                "achieved": {"x_mm": 307.0, "y_mm": -160.0, "z_mm": -38.0},
            },
            0.5,
            False,
            False,
            False,
        )

    spec = AgentRunSpec(instruction="把两个黑件放到右上浅框中", max_motion_s=60.0, dry_run=False)
    state.begin("sess_center_conv", spec.instruction, False, 60.0)
    with (
        patch("so101.agent.loop.settings_repo.get", side_effect=lambda k, *a: "/dev/video2" if k == "camera_device" else None),
        patch("so101.agent.loop.depth_hub.acquire_keepalive", return_value=None),
        patch("so101.agent.loop.depth_hub.release_keepalive"),
        patch("so101.agent.loop.load_handeye_calibration", return_value=fake_calib),
        patch("so101.agent.loop.check_handeye_reprojection", return_value={"ok": True}),
        patch("so101.agent.loop.safe_move_to_preset", return_value=(True, MagicMock(elapsed_s=0.3, aborted=False, blocked=False, achieved_ticks=dict(scan_ticks)))),
        patch("so101.agent.loop.plan_complex_task", return_value=plan),
        patch("so101.agent.loop._call_llm_with_format_retry", side_effect=fake_llm),
        patch("so101.agent.loop.dispatch_tool_call", side_effect=fake_dispatch),
        patch("so101.agent.loop.agent_repo.add_step"),
        patch("so101.agent.loop.agent_repo.finish_session"),
        patch("so101.agent.loop.camera_hub.get_camera_params_for_device", return_value=(30, 640, 480, 0)),
        patch("so101.agent.loop.camera_hub.current_seq", return_value=1),
        patch("so101.agent.loop.camera_hub.latest_jpeg", return_value=(1, 1.0, b"\xff\xd8\xff\xd9")),
        patch("so101.agent.loop.depth_hub.status_for_rgb", return_value={"available": False}),
        patch("so101.agent.loop.depth_hub.capture_for_rgb", return_value=None),
        patch("so101.agent.observe.capture_fresh_frame", return_value=b"\xff\xd8\xff\xd9"),
    ):
        run_closed_loop(
            "sess_center_conv",
            spec,
            {"llm_model": "qwen3.8-flash", "llm_base_url": "http://x", "llm_api_key": "k"},
            get_bus=lambda: MagicMock(),
            get_ticks=lambda: dict(scan_ticks),
            append_step=state.append_step,
        )

    assert dispatched_places == [
        (830.0, 130.0),
        (830.0, 125.0),  # 阶段 2 偏左 70 格自动回锁至阶段 1 精读并验证的浅框中心 (830, 125)
    ]






