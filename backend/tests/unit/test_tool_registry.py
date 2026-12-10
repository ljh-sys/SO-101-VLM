"""ToolRegistry 单点扩展与模块化拆分解耦回归测试。"""
from __future__ import annotations

from so101 import kinematics
from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.harness import VALID_TOOLS, HarnessMetrics, ValidationResult, validate_tool_call
from so101.agent.sim import DryRunArm
from so101.agent.tool_registry import tool_registry
from so101.agent.tools import AGENT_TOOLS, get_agent_tools
from so101.domain.agent import AgentRunSpec


def _make_ctx(*, holding: bool = False) -> tuple[SessionContext, dict[int, int]]:
    ticks = dict(kinematics.SAFE_HOME_TICKS)
    if holding:
        ticks[6] = kinematics.gripper_close_tick() + 260
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="测试扩展工具", dry_run=True),
        bus=None,
        dry_arm=DryRunArm(ticks),
        init_ticks=dict(ticks),
        handeye_calib=None,
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=None,
        cruise_z=120.0,
        grasp_z=10.0,
        metrics=HarnessMetrics(),
        close_commanded=holding,
        last_holding=holding,
    )
    return ctx, ticks


def test_builtin_tools_all_registered_with_guardrails() -> None:
    """全部 16 个内置工具均已自动注册到 ToolRegistry，并绑定对应物理前置护栏。"""
    assert VALID_TOOLS.issubset(tool_registry.names())
    schema_names = {item["function"]["name"] for item in get_agent_tools()}
    assert VALID_TOOLS.issubset(schema_names)
    assert len(get_agent_tools()) >= len(AGENT_TOOLS)

    for grasp_tool in ("hover_pixel", "descend_and_pick", "pick_pixel", "pick_xy", "pick_and_place_xy"):
        spec = tool_registry.get(grasp_tool)
        assert spec is not None and spec.requires_empty_gripper is True

    for place_tool in ("place_pixel", "place_here"):
        spec = tool_registry.get(place_tool)
        assert spec is not None and spec.requires_holding is True


def test_single_point_tool_registration_flows_through_schema_harness_and_dispatch() -> None:
    """单点 @tool_registry.register 新增工具，无需改 tools/harness/dispatch/loop 即可全链路生效。"""
    tool_name = "_test_custom_nudge"
    custom_schema = {
        "type": "function",
        "function": {
            "name": tool_name,
            "description": "Custom test extension tool.",
            "parameters": {
                "type": "object",
                "properties": {
                    "strength": {"type": "number"},
                    "why": {"type": "string"},
                },
                "required": ["strength", "why"],
            },
        },
    }

    def custom_validator(args: dict, surface_z_mm: float | None) -> ValidationResult:
        val = args.get("strength")
        if val is None or not (1 <= float(val) <= 10):
            return ValidationResult(ok=False, error="strength 必须在 1..10 之间")
        return ValidationResult(ok=True, sanitized_args={**args, "strength": float(val)})

    @tool_registry.register(
        tool_name,
        schema=custom_schema,
        validator=custom_validator,
        category="extension",
        requires_empty_gripper=True,
    )
    def handle_custom_nudge(ctx, args, curr_ticks):
        return {"ok": True, "echo_strength": args["strength"]}, 0.25, False, False, False

    try:
        # 1. 自动出现在给 VLM 的 Schema 列表中
        all_names = [item["function"]["name"] for item in get_agent_tools()]
        assert tool_name in all_names

        # 2. 自定义校验器在 harness 中自动生效
        bad_val = validate_tool_call(tool_name, {"strength": 99, "why": "bad"})
        assert bad_val.ok is False and "1..10" in bad_val.error
        ok_val = validate_tool_call(tool_name, {"strength": 5, "why": "ok"})
        assert ok_val.ok is True and ok_val.sanitized_args["strength"] == 5.0

        # 3. 持物时自动受防摔硬护栏拦截
        ctx_hold, ticks_hold = _make_ctx(holding=True)
        out_blk, _, _, _, _ = dispatch_tool_call(ctx_hold, tool_name, {"strength": 5, "why": "try"}, ticks_hold)
        assert out_blk["ok"] is False and out_blk["guardrail_blocked"] is True

        # 4. 空爪时通过 dispatch_tool_call 正常 O(1) 派发执行
        ctx_empty, ticks_empty = _make_ctx(holding=False)
        out_ok, move_s, is_done, _, _ = dispatch_tool_call(
            ctx_empty, tool_name, {"strength": 5, "why": "ok"}, ticks_empty
        )
        assert out_ok["ok"] is True
        assert out_ok["echo_strength"] == 5.0
        assert move_s == 0.25
        assert is_done is False
    finally:
        tool_registry.unregister(tool_name)
        assert not tool_registry.has(tool_name)
