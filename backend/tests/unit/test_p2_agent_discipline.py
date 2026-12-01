"""P2 Agent 硬纪律、三层解耦与 DryRunArm 无真机回归单元测试。"""
from __future__ import annotations

from so101 import kinematics
from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.harness import LoopGuard, classify_failure_tag, validate_tool_call
from so101.agent.loop import _call_llm_with_format_retry
from so101.agent.prompts import build_system_prompt, prune_message_images
from so101.agent.sim import DryRunArm
from so101.agent.state import state as agent_state
from so101.agent.worker import build_observation, capture_fresh_frame, run_closed_loop
from so101.domain.agent import AgentRunSpec
from so101.integrations.llm import extract_json_fallback, parse_tool_arguments


def test_worker_split_facade_exports_all_three_layers():
    assert callable(run_closed_loop)
    assert callable(capture_fresh_frame)
    assert callable(build_observation)
    assert callable(dispatch_tool_call)


def test_llm_json_tolerance_strips_markdown_and_trailing_commas():
    raw_md = '```json\n{"u": 320, "v": 480, "object_width_mm": 63,}\n```'
    args, err = parse_tool_arguments(raw_md)
    assert err == "" and args == {"u": 320, "v": 480, "object_width_mm": 63}

    bad_args, bad_err = parse_tool_arguments('{"u": 320, broken')
    assert bad_args == {} and "JSON 解析失败" in bad_err

    fb = extract_json_fallback('先看画面：\n```json\n{"tool": "hover_pixel", "args": {"u": 250, "v": 400,}}\n```')
    assert fb == ("hover_pixel", {"u": 250, "v": 400})


def test_format_retry_recovers_in_place_without_burning_step(monkeypatch):
    calls = {"n": 0}

    def fake_call(cfg, msgs, tools, **_kwargs):
        calls["n"] += 1
        if calls["n"] == 1:
            # 第一次返回越界坐标 u=1500
            return {
                "latency_ms": 100,
                "assistant_message": {"role": "assistant", "content": ""},
                "tool_call_id": "c1",
                "has_native_tool_call": True,
                "tool_name": "hover_pixel",
                "tool_args": {"u": 1500, "v": 500},
                "parse_error": "",
                "thought": "bad coord",
            }
        # 原地重试 1 次后修正为合法坐标
        assert "校验未通过" in msgs[-1]["content"]
        return {
            "latency_ms": 120,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "c2",
            "has_native_tool_call": True,
            "tool_name": "hover_pixel",
            "tool_args": {"u": 500, "v": 500, "object_width_mm": 40},
            "parse_error": "",
            "thought": "fixed",
        }

    monkeypatch.setattr("so101.agent.loop.call_llm_step", fake_call)
    res = _call_llm_with_format_retry({}, [{"role": "user", "content": "hi"}], surface_z_mm=-5.0)
    assert calls["n"] == 2
    assert res["tool_name"] == "hover_pixel" and res["tool_args"]["u"] == 500


def test_large_estimated_width_clamped_instead_of_rejected():
    res = validate_tool_call("hover_pixel", {"u": 500, "v": 500, "object_width_mm": 130})
    assert res.ok is True and res.ungraspable is False
    assert res.sanitized_args["object_width_mm"] == 90.0

    ok_res = validate_tool_call("hover_pixel", {"u": 500, "v": 500, "object_width_mm": 63})
    assert ok_res.ok is True and ok_res.ungraspable is False
    assert ok_res.sanitized_args["object_width_mm"] == 63.0


def test_loop_guard_retry_cap_3_and_stuck_detection():
    # 1. 连续 3 次抓空 -> 触发重试上限中止
    g1 = LoopGuard()
    for i in range(3):
        g1.record("descend_and_pick", {"object_height_mm": 40}, tcp_xyz=(200.0 + i * 10, 0.0, 90.0), holding=False)
    assert g1.grasp_failures == 3
    assert "连续 3 次抓取未成功" in g1.abort_reason

    # 2. 连续 3 步位移 < 3mm -> 触发原地卡死中止
    g2 = LoopGuard()
    g2.record("move_relative", {"direction": "left", "distance_mm": 10}, tcp_xyz=(200.0, 10.0, 90.0))
    g2.record("move_relative", {"direction": "left", "distance_mm": 10}, tcp_xyz=(200.5, 10.5, 90.0))
    g2.record("move_relative", {"direction": "left", "distance_mm": 10}, tcp_xyz=(201.0, 10.8, 90.0))
    g2.record("move_relative", {"direction": "left", "distance_mm": 10}, tcp_xyz=(201.2, 11.0, 90.0))
    assert g2.stuck_count >= 3
    assert "原地卡死" in g2.abort_reason


def test_failure_attribution_tags():
    assert classify_failure_tag("hover_pixel", {"ungraspable": True}) == "ungraspable"
    assert classify_failure_tag("descend_and_pick", {"slipped_after_lift": True, "holding": False}) == "slip_after_lift"
    assert classify_failure_tag("descend_and_pick", {"holding": False}) == "empty_grasp"
    assert classify_failure_tag("move_relative", {"blocked": True}) == "blocked"
    assert classify_failure_tag("move_to", {"unreachable": True}) == "unreachable"
    assert classify_failure_tag("open_gripper", {"timed_out": True}) == "timeout"
    assert classify_failure_tag("place_pixel", {"guardrail_blocked": True}) == "guardrail"
    assert classify_failure_tag("done", {"verify_ok": False}) == "verify_rejected"
    assert classify_failure_tag("hover_pixel", {"ok": True}) == ""


def test_dry_run_arm_full_pick_and_place_regression():
    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    dry = DryRunArm(init_ticks)
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把小球放到盘子中", dry_run=True),
        bus=None,
        dry_arm=dry,
        init_ticks=init_ticks,
        handeye_calib={
            "calibrated": True,
            "homography": [[0.4, 0.0, 120.0], [0.0, 0.3, -70.0], [0.0, 0.0, 1.0]],
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": 0.0,
        },
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(init_ticks),
        cruise_z=95.0,
        grasp_z=18.0,
    )
    # 1. 空爪禁止直接 place_pixel -> 应被护栏拦截并打上 guardrail 标签
    out_blk, _, _, _, _ = dispatch_tool_call(ctx, "place_pixel", {"u": 700, "v": 300}, ctx.read_ticks_now())
    assert out_blk.get("guardrail_blocked") is True
    assert out_blk.get("failure_tag") == "guardrail"

    # 2. 估算偏宽物体（如软包纸巾 120mm）不再硬拒绝，而是安全夹紧宽度后放行悬停
    out_wide, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 300, "v": 400, "object_width_mm": 120}, ctx.read_ticks_now()
    )
    assert out_wide["ok"] is True
    assert out_wide.get("ungraspable") is not True

    # 3. 完整闭环：hover_pixel -> descend_and_pick -> place_pixel -> done(success=True)
    out_h, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 300, "v": 400, "object_width_mm": 63}, ctx.read_ticks_now()
    )
    assert out_h["ok"] is True
    out_p, _, _, _, h_now = dispatch_tool_call(ctx, "descend_and_pick", {"object_height_mm": 63}, ctx.read_ticks_now())
    assert out_p["ok"] is True and h_now is True
    out_pl, _, _, _, h_after = dispatch_tool_call(ctx, "place_pixel", {"u": 700, "v": 300}, ctx.read_ticks_now())
    assert out_pl["ok"] is True and out_pl["placed"] is True and h_after is False
    out_done, _, is_done, done_ok, _ = dispatch_tool_call(
        ctx, "done", {"success": True, "summary": "DryRun 闭环完成"}, ctx.read_ticks_now()
    )
    assert is_done is True and done_ok is True and out_done["verify_ok"] is True


def test_prune_message_images_keep_first_preserves_initial_unoccluded_scan():
    def _img_msg(tag: str) -> dict:
        return {
            "role": "user",
            "content": [
                {"type": "text", "text": f"step-{tag}"},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{tag}"}},
            ],
        }

    msgs = [_img_msg("0"), _img_msg("1"), _img_msg("2"), _img_msg("3"), _img_msg("4")]

    # keep_first=False: 只保留最后 2 帧 (3, 4)
    pruned_default = prune_message_images(msgs, keep_last=2, keep_first=False)
    has_img_default = [
        any(p.get("type") == "image_url" for p in m["content"]) for m in pruned_default
    ]
    assert has_img_default == [False, False, False, True, True]

    # keep_first=True: 永久保留第 0 帧空爪无遮挡扫描图 + 最近 2 帧 (0, 3, 4)
    pruned_keep_first = prune_message_images(msgs, keep_last=2, keep_first=True)
    has_img_first = [
        any(p.get("type") == "image_url" for p in m["content"]) for m in pruned_keep_first
    ]
    assert has_img_first == [True, False, False, True, True]


def test_hover_pixel_saves_place_uv_and_blocks_occluded_scan_while_holding():
    # 1. 参数校验：合法 place_u / place_v 通过，越界被拒
    v_ok = validate_tool_call("hover_pixel", {"u": 400, "v": 600, "place_u": 720, "place_v": 480})
    assert v_ok.ok is True
    assert v_ok.sanitized_args["place_u"] == 720.0
    assert v_ok.sanitized_args["place_v"] == 480.0

    v_bad = validate_tool_call("hover_pixel", {"u": 400, "v": 600, "place_u": 1200, "place_v": 480})
    assert v_bad.ok is False

    # 2. 持物且已有初始空爪扫描图/预记录杯口坐标 -> scan_tabletop 必须被防遮挡护栏拦截
    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    dry = DryRunArm(init_ticks)
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把网球放进纸杯中", dry_run=True),
        bus=None,
        dry_arm=dry,
        init_ticks=init_ticks,
        handeye_calib={
            "calibrated": True,
            "homography": [[0.4, 0.0, 120.0], [0.0, 0.3, -70.0], [0.0, 0.0, 1.0]],
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": 0.0,
        },
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(init_ticks),
        cruise_z=95.0,
        grasp_z=18.0,
        has_initial_empty_scan=True,
    )
    out_h, _, _, _, _ = dispatch_tool_call(
        ctx,
        "hover_pixel",
        {"u": 300, "v": 400, "object_width_mm": 63, "place_u": 720, "place_v": 480},
        ctx.read_ticks_now(),
    )
    assert out_h["ok"] is True
    assert ctx.saved_place_uv == (720.0, 480.0)

    out_p, _, _, _, h_now = dispatch_tool_call(
        ctx, "descend_and_pick", {"object_height_mm": 63}, ctx.read_ticks_now()
    )
    assert out_p["ok"] is True and h_now is True

    out_scan_blk, _, _, _, h_scan = dispatch_tool_call(
        ctx, "scan_tabletop", {}, ctx.read_ticks_now()
    )
    assert out_scan_blk["ok"] is False
    assert out_scan_blk.get("guardrail_blocked") is True
    assert out_scan_blk.get("failure_tag") == "guardrail"
    assert out_scan_blk.get("saved_place_uv") == [720.0, 480.0]
    assert h_scan is True

    # 3. 若一开始就已持物且没有空爪扫描图、也没有预记录坐标 -> 允许 scan_tabletop
    ctx_init_hold = SessionContext(
        spec=AgentRunSpec(instruction="把手中网球放进纸杯中", dry_run=True),
        bus=None,
        dry_arm=DryRunArm(init_ticks),
        init_ticks=init_ticks,
        handeye_calib=ctx.handeye_calib,
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(init_ticks),
        cruise_z=95.0,
        grasp_z=18.0,
        close_commanded=True,
        last_holding=True,
        ever_held=True,
        has_initial_empty_scan=False,
        saved_place_uv=None,
    )
    out_scan_ok, _, _, _, _ = dispatch_tool_call(
        ctx_init_hold, "scan_tabletop", {}, ctx_init_hold.read_ticks_now()
    )
    assert out_scan_ok["ok"] is True and not out_scan_ok.get("guardrail_blocked")


def test_wrist_camera_only_prompt_and_spec_default():
    spec = AgentRunSpec(instruction="抓取网球")
    assert spec.camera_view == "wrist_eye_in_hand"
    prompt = build_system_prompt("抓取网球", camera_rotation=180, handeye_calibrated=True, surface_z_mm=0.0)
    assert "腕部第一视角" in prompt
    assert "腕部相机已 180° 校正" in prompt
    assert "多视角输入" not in prompt
    assert "第二相机" not in prompt


def test_closed_loop_releases_running_lock_after_completion(monkeypatch):
    monkeypatch.setattr("so101.agent.loop.load_handeye_calibration", lambda: None)
    monkeypatch.setattr("so101.agent.loop.agent_repo.finish_session", lambda *a, **kw: None)
    monkeypatch.setattr("so101.agent.loop.agent_repo.add_step", lambda *a, **kw: None)
    monkeypatch.setattr(
        "so101.agent.loop.call_llm_step",
        lambda cfg, msgs, tools, **_kw: {
            "latency_ms": 10,
            "assistant_message": {"role": "assistant", "content": ""},
            "tool_call_id": "done1",
            "has_native_tool_call": True,
            "tool_name": "done",
            "tool_args": {"success": False, "summary": "主动结束测试"},
            "parse_error": "",
            "thought": "finish",
        },
    )
    agent_state.begin("sess_release_test", "测试释放运行锁", True, 30.0)
    assert agent_state.running is True and agent_state.data["running"] is True
    run_closed_loop(
        "sess_release_test",
        AgentRunSpec(instruction="测试释放运行锁", dry_run=True),
        {"llm_model": "mock"},
        get_bus=lambda: None,
        get_ticks=lambda: dict(kinematics.SAFE_HOME_TICKS),
        append_step=agent_state.append_step,
    )
    assert agent_state.running is False
    assert agent_state.data["running"] is False
    assert agent_state.data["status"] == "failed"


def test_out_of_workspace_pixel_is_rejected_and_regrasp_resets_placed_ok():
    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把物体放到容器中", dry_run=True),
        bus=None,
        dry_arm=DryRunArm(init_ticks),
        init_ticks=init_ticks,
        handeye_calib={
            "calibrated": True,
            # u=950 -> u_px=608 -> x = 0.6*608 + 50 = 414.8mm (明显超出 X_MAX=325mm)
            "homography": [[0.6, 0.0, 50.0], [0.0, 0.3, -70.0], [0.0, 0.0, 1.0]],
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": 0.0,
        },
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(init_ticks),
        cruise_z=95.0,
        grasp_z=18.0,
        placed_ok=True,
    )
    # 1. 超出工作区的像素不应静默截断，直接报 unreachable
    out_far, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 950, "v": 200, "object_width_mm": 50}, ctx.read_ticks_now()
    )
    assert out_far["ok"] is False
    assert out_far.get("unreachable") is True
    assert out_far.get("failure_tag") == "unreachable"

    # 2. 合法重抓 hover_pixel 应清零旧的 placed_ok
    out_ok, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 400, "v": 400, "object_width_mm": 40}, ctx.read_ticks_now()
    )
    assert out_ok["ok"] is True
    assert ctx.placed_ok is False

    # 3. 提示词包含高容器顶部开口 3D 视差校正规则
    prompt = build_system_prompt("把物体放到容器中", handeye_calibrated=True, surface_z_mm=0.0)
    assert "place_target_height_mm" in prompt
    assert "底部与桌面接触处的中心" in prompt


def test_place_pixel_3d_rim_parallax_correction_left_and_right():
    """验证高容器顶部开口 3D 射线视差校正：左右两侧杯口均精准向相机光轴内缩，平面放置(h=0)零偏移。"""
    from so101.domain.vision import correct_ray_height_parallax

    cal = {
        "calibrated": True,
        "scan_ticks": dict(kinematics.SAFE_HOME_TICKS),
    }
    cx, cy, cz = kinematics.wrist_camera_pos_mm(kinematics.SAFE_HOME_TICKS)
    # 左侧杯口（Y 远大于 cy）：反投 85mm 后应明显向 -Y 方向（靠近光轴）收缩
    lx, ly, (lsx, lsy) = correct_ray_height_parallax(cal, cx - 50.0, cy + 120.0, 0.0, object_center_height_mm=85.0)
    assert lsy < -20.0 and lsx > 5.0
    # 右侧杯口（Y 远小于 cy）：反投 85mm 后应明显向 +Y 方向（靠近光轴）收缩
    rx, ry, (rsx, rsy) = correct_ray_height_parallax(cal, cx - 30.0, cy - 120.0, 0.0, object_center_height_mm=85.0)
    assert rsy > 20.0 and rsx > 3.0
    # 平面放置（h=0）：零偏移
    fx, fy, (fsx, fsy) = correct_ray_height_parallax(cal, cx - 30.0, cy - 120.0, 0.0, object_center_height_mm=0.0)
    assert fsx == 0.0 and fsy == 0.0 and fx == round(cx - 30.0, 1) and fy == round(cy - 120.0, 1)
