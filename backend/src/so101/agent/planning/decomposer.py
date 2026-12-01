"""高层 VLM 任务拆解器：物理可行性首帧评估 + 2~4 条极简原子子任务生成。"""
from __future__ import annotations

import logging
import re
import threading
from typing import Any, Callable

from so101.agent.planning.models import VALID_GOAL_TYPES, SubtaskItem, TaskPlan
from so101.integrations.llm import call_llm_step

logger = logging.getLogger(__name__)

PLANNER_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "submit_task_plan",
            "description": "提交复杂任务的可行性评估与原子子任务拆解计划（2~4 步）。",
            "parameters": {
                "type": "object",
                "properties": {
                    "feasible": {
                        "type": "boolean",
                        "description": "当前画面下，单臂 6-DOF 平行夹爪机械臂物理上能否完成此任务。",
                    },
                    "infeasible_reason": {
                        "type": "string",
                        "description": "当 feasible=false 时，用 1~2 句中文礼貌说明物理原因及建议调整方式。",
                    },
                    "subtasks": {
                        "type": "array",
                        "description": "当 feasible=true 时，拆解为 2~4 个极简、无歧义的原子子任务。",
                        "items": {
                            "type": "object",
                            "properties": {
                                "title": {
                                    "type": "string",
                                    "description": "4~12 字短标题，用于界面进度条展示（如“抓起倒扣纸杯”）。",
                                },
                                "instruction": {
                                    "type": "string",
                                    "description": "给底层视觉控制器的单步清晰指令（明确目标外观、抓取部位或放置高度）。",
                                },
                                "goal_type": {
                                    "type": "string",
                                    "enum": ["pick", "place", "cover", "move", "home"],
                                    "description": "本子任务的验收类型：pick=抓起抬离；place=放到目标处松爪；cover=罩盖到目标上方松爪；move=移开并放下；home=安全归位。",
                                },
                                "place_height_hint_mm": {
                                    "type": "number",
                                    "description": "仅 place/cover 时可选：按现场物体真实尺寸估算的释放时指尖距桌面高度（mm），遵循通用几何：目标顶高 + 手持物体在指尖下方的悬垂半高（罩扣时略减 10~15mm 以便顺沿落罩）。",
                                },
                            },
                            "required": ["title", "instruction", "goal_type"],
                        },
                    },
                },
                "required": ["feasible"],
            },
        },
    }
]


def _planner_system_prompt() -> str:
    return (
        "你是 SO-101 单臂 6-DOF 平行夹爪机械臂的高层任务规划器（Planner）。\n"
        "你的职责 ONLY 是：结合当前桌面全景图，基于通用物理与运动学规律判断可行性，再把复杂指令拆解为 2~4 条极简、单目标的原子子指令，"
        "然后立即调用 `submit_task_plan` 工具。严禁输出像素坐标或长篇推导。\n\n"
        "【通用物理可行性原则（按画面实测判断，不假设固定物体）】\n"
        "1. 硬件能力：单臂 6-DOF + 平行二指夹爪（最大张口 105mm），支持抓取、平移、垂直轻放、堆叠、直接罩扣、移开障碍、多目标依次操作。\n"
        "2. 物理不可行情形（直接设 feasible=false 并简明说明）：\n"
        "   - 需要单臂在空中对刚性容器/物体做 180° 翻转倒扣（例如目标要求倒扣罩住另一物体，但当前容器开口朝上正放）；\n"
        "   - 需要双臂协同、拧旋螺纹、倾倒液体，或物体所有可抓方向宽度均明显超过 105mm。\n"
        "3. 通用拆解与释放高度估算规律（严禁套用固定常数，必须按画面物体相对尺寸动态估算）：\n"
        "   - 罩/盖类任务：若用于罩盖的容器当前开口已朝下且可抓取，拆为 ① `[pick]` 抓起并抬离该容器；② `[cover]` 移到被罩目标正上方垂直释放；"
        "`place_height_hint_mm` 按通用几何估算为 `被罩目标高度 + 容器半高 - 10mm`（让容器下沿刚好套住目标顶部后垂直自然落罩）。\n"
        "   - 堆叠/置顶类任务：拆为 ① `[pick]` 抓起上方物体；② `[place]` 放到下方物体正上方；"
        "`place_height_hint_mm` 按 `下方物体顶面高度 + 上方物体半高 + 5~10mm` 估算。\n"
        "   - 多物体 / 先移障碍再抓取任务：拆成交替原子步骤（`[pick]` → `[place/cover/move]` → `[pick]` → `[place]`），最多 4 步。\n"
        "4. 每条子指令必须独立、具体、精短（<= 45 字），只包含当前这一步的单一目标。"
    )


def plan_complex_task(
    *,
    instruction: str,
    scan_image_b64: str,
    cfg: dict[str, str],
    abort_event: threading.Event | None = None,
    llm_caller: Callable[..., dict[str, Any]] | None = None,
) -> TaskPlan:
    """调用一次轻量 Planner 拆解复杂任务；任何异常均安全降级为直接执行原指令。"""
    if abort_event is not None and abort_event.is_set():
        return TaskPlan(feasible=True, used_planner=False)

    messages: list[dict[str, Any]] = [
        {"role": "system", "content": _planner_system_prompt()},
        {
            "role": "user",
            "content": [
                {
                    "type": "text",
                    "text": (
                        f"用户原始指令：「{instruction}」\n"
                        "请观察当前桌面全景图，判断物理可行性并调用 `submit_task_plan` 输出极简拆解方案。"
                    ),
                },
                {
                    "type": "image_url",
                    "image_url": {"url": f"data:image/jpeg;base64,{scan_image_b64}"},
                },
            ],
        },
    ]

    caller = llm_caller or call_llm_step
    try:
        res = caller(
            cfg,
            messages,
            PLANNER_TOOLS,
            max_tokens=1024,
            timeout_s=35.0,
            max_retries=1,
            thinking_budget=1024,
            tool_choice={"type": "function", "function": {"name": "submit_task_plan"}},
        )
    except Exception as exc:
        logger.warning("复杂任务 Planner 调用失败，降级为直接执行原指令: %s", exc)
        return TaskPlan(feasible=True, used_planner=False)

    if res.get("aborted") or (abort_event is not None and abort_event.is_set()):
        return TaskPlan(feasible=True, used_planner=False)

    args = res.get("tool_args") if isinstance(res.get("tool_args"), dict) else {}
    latency_ms = int(res.get("latency_ms") or 0)
    if not args or "feasible" not in args:
        logger.warning("Planner 未返回有效 submit_task_plan 参数，降级为直接执行原指令")
        return TaskPlan(feasible=True, latency_ms=latency_ms, used_planner=False)

    feasible = bool(args.get("feasible", True))
    if not feasible:
        reason = str(args.get("infeasible_reason") or "当前桌面物体姿态超出 SO-101 单臂物理执行范围，建议调整后再试。").strip()
        return TaskPlan(
            feasible=False,
            infeasible_reason=reason,
            subtasks=[],
            latency_ms=latency_ms,
            used_planner=True,
        )

    raw_subtasks = args.get("subtasks")
    if not isinstance(raw_subtasks, list) or len(raw_subtasks) < 2:
        return TaskPlan(feasible=True, latency_ms=latency_ms, used_planner=False)

    subtasks: list[SubtaskItem] = []
    for raw in raw_subtasks[:4]:
        if not isinstance(raw, dict):
            continue
        title = str(raw.get("title") or "").strip()
        sub_inst = str(raw.get("instruction") or "").strip()
        gtype = str(raw.get("goal_type") or "pick").strip().lower()
        if gtype not in VALID_GOAL_TYPES:
            gtype = "place" if re.search(r"放|盖|罩|扣|移", sub_inst) else "pick"
        if not sub_inst:
            continue
        if not title:
            title = sub_inst[:12]
        hint_raw = raw.get("place_height_hint_mm")
        hint_mm: float | None = None
        if isinstance(hint_raw, (int, float)) and 0.0 <= float(hint_raw) <= 220.0:
            hint_mm = round(float(hint_raw), 1)
        subtasks.append(
            SubtaskItem(
                index=len(subtasks) + 1,
                title=title[:18],
                instruction=sub_inst,
                goal_type=gtype,
                place_height_hint_mm=hint_mm,
                status="running" if len(subtasks) == 0 else "pending",
            )
        )

    if len(subtasks) < 2:
        return TaskPlan(feasible=True, latency_ms=latency_ms, used_planner=False)

    logger.info(
        "复杂任务已拆解为 %d 个子任务 (%dms): %s",
        len(subtasks),
        latency_ms,
        " -> ".join(f"[{s.goal_type}]{s.title}" for s in subtasks),
    )
    return TaskPlan(
        feasible=True,
        subtasks=subtasks,
        latency_ms=latency_ms,
        used_planner=True,
    )
