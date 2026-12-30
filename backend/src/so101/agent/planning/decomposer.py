"""高层 VLM 任务拆解器：物理可行性首帧评估 + 2~4 条极简原子子任务生成。"""
from __future__ import annotations

import logging
import re
import threading
from typing import Any, Callable

from so101.agent.planning.models import VALID_GOAL_TYPES, SubtaskItem, TaskPlan
from so101.integrations.llm import call_llm_step

logger = logging.getLogger(__name__)

_SORTING_RE = re.compile(r"分类|分拣|归类|\bsort(?:ing)?\b", re.IGNORECASE)
_QUANTITY_RE = re.compile(
    r"(?:\d+|[一二两三四五六七八九十]+)\s*[颗件个枚只支根块瓶盒本袋粒张双对]"
    r"|各一|每类一|\b(?:\d+|one|two|three|four|five|six|single)\b",
    re.IGNORECASE,
)
_CN_NUM_MAP = {"一": 1, "二": 2, "两": 2, "三": 3, "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9, "十": 10}
_COUNT_ITEM_RE = re.compile(
    r"(?P<num>\d+|[一二两三四五六七八九十])\s*[颗件个枚只支根块瓶盒本袋粒张双对](?=(?P<after>[^\s，。、；,!！?？]{0,4}))"
)
_CONTAINER_AFTER_RE = re.compile(r"^(?:框|筐|盒|盘|碗|杯|桶|篮|槽|区|侧|边|处|位|层|排|列|组|类|种|箱)")
_TOTAL_RESTATE_CLAUSE_RE = re.compile(r"保证|确保|一共|总共|共计|凑齐|凑满|里要有|里有|中有")


def _extract_explicit_item_count(instruction: str) -> int | None:
    """提取用户指令中明确指定的目标物体总数（忽略“两个框”等容器量词，以及“保证框里有4个”类总数重申防重复累加）。"""
    if re.search(r"各[抓拿取放挑夹选分]?一|每[类种个组]一", instruction):
        return None
    clauses = [c.strip() for c in re.split(r"[，,；;。]", instruction) if c.strip()]
    action_total = 0
    action_matched = False
    restate_totals: list[int] = []
    for clause in clauses:
        is_restate = bool(_TOTAL_RESTATE_CLAUSE_RE.search(clause))
        clause_sum = 0
        clause_matched = False
        for m in _COUNT_ITEM_RE.finditer(clause):
            after = m.group("after") or ""
            if _CONTAINER_AFTER_RE.match(after):
                continue
            raw_num = m.group("num")
            val = int(raw_num) if raw_num.isdigit() else _CN_NUM_MAP.get(raw_num, 0)
            if val <= 0:
                continue
            clause_sum += val
            clause_matched = True
        if not clause_matched:
            continue
        if is_restate:
            restate_totals.append(clause_sum)
        else:
            action_total += clause_sum
            action_matched = True
    if action_matched:
        total = action_total
    elif restate_totals:
        total = restate_totals[0]
    else:
        return None
    if not (1 <= total <= 6):
        return None
    return total

PLANNER_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "submit_task_plan",
            "description": "提交复杂任务的可行性评估与子任务计划。",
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
                        "description": "普通多阶段任务拆解为 2~6 个极简、无歧义的原子子任务；逐件清点分类任务按类别提交并列出 source_instances。",
                        "items": {
                            "type": "object",
                            "properties": {
                                "title": {
                                    "type": "string",
                                    "description": "4~12 字短标题，用于界面进度条展示（如“熟番茄放入木框”）。",
                                },
                                "instruction": {
                                    "type": "string",
                                    "description": "给底层视觉控制器的单步清晰指令（明确当前目标的外观特征/相对方位、大致尺寸提示及目标容器）。",
                                },
                                "goal_type": {
                                    "type": "string",
                                    "enum": ["pick", "place", "pick_place", "cover", "move", "home"],
                                    "description": (
                                        "本子任务的验收类型："
                                        "pick_place=单物体抓起并放到指定目的地（多物体分类/搬运首选，可一次闭环无缝接力投放）；"
                                        "pick=仅抓起抬离（用于后续需要精细罩盖/堆叠的前置抓取）；"
                                        "place=将手中已持物体放到目标处松爪；"
                                        "cover=将手中开口朝下容器罩盖到目标上方松爪；"
                                        "move=移开障碍物体并放到空桌面；"
                                        "home=安全归位。"
                                    ),
                                },
                                "source_instances": {
                                    "type": "array",
                                    "description": "仅在要求逐件清点分类时填写，列出本类每个实物在初始全景中的方位外观与是否已归位。",
                                    "items": {
                                        "type": "object",
                                        "properties": {
                                            "source": {"type": "string", "description": "方位加外观短语，如左下红果、右下红果。"},
                                            "at_destination": {"type": "boolean", "description": "该实物是否已位于本类指定目的地内。"},
                                        },
                                        "required": ["source", "at_destination"],
                                    },
                                },
                                "place_height_hint_mm": {
                                    "type": "number",
                                    "description": "仅 place/pick_place/cover 时可选：按现场物体真实尺寸估算的释放时指尖距桌面高度（mm），遵循通用几何：目标口沿/顶高 + 手持物体在指尖下方的悬垂半高（罩扣时略减 10~15mm 以便顺沿落罩）。",
                                },
                                "destination_label": {
                                    "type": "string",
                                    "description": (
                                        "仅 place/pick_place/cover 时推荐填写：目标容器/区域的唯一短标签（如“右上浅口实心框”“右下镂空高篮”“左木框”“右杯子”）。"
                                        "当存在多个容器时，必须包含可区分的画面方位+外观特征；同一类物品必须使用完全一致的 destination_label，不同类物品必须使用不同的 destination_label。"
                                    ),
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


def _planner_system_prompt(*, inventory_sort: bool = False) -> str:
    plan_format = "按当前画面分类清点每件实物" if inventory_sort else "把复杂指令拆解为 2~6 条极简、无歧义的原子子任务"
    multi_object = (
        "在用户指定范围内逐件清点首帧，同类同目的地共用一条 `[pick_place]`，通过 `source_instances` 逐件填写每件实物的初始方位、外观与是否已在指定容器内（`at_destination`）。"
        "系统会自动跳过 `at_destination=true` 的已归位实物，并为每件未归位实物展开独立抓放动作（仅当明确看清该实物已在正确容器内时才填 `at_destination=true`）。"
        if inventory_sort
        else (
            "每个独立物体拆为 **1 条 `[pick_place]` 子任务**（例如 ① `[pick_place]` 把红色熟番茄抓起放到木框里 → ② `[pick_place]` 把青色生番茄抓起放到杯子里），"
            "底层会自动利用空爪扫描预定位 + 无缝接力投放，完成第 1 个后自动回扫描位执行第 2 个，避免无谓拆碎！"
        )
    )
    return (
        "你是 SO-101 单臂 6-DOF 平行夹爪机械臂的高层任务规划器（Planner）。\n"
        f"你的职责 ONLY 是：结合当前桌面全景图，基于通用物理与运动学规律判断可行性，再{plan_format}，"
        "然后立即调用 `submit_task_plan` 工具。严禁输出像素坐标或长篇推导。\n\n"
        "【通用物理可行性原则（按画面实测判断，不假设固定物体）】\n"
        "1. 硬件能力：单臂 6-DOF + 平行二指夹爪（最大张口 105mm），支持抓取、平移、垂直轻放、堆叠、直接罩扣、移开障碍、多目标分类/依次搬运。\n"
        "2. 物理不可行情形（直接设 feasible=false 并简明说明）：\n"
        "   - 需要单臂在空中对刚性容器/物体做 180° 翻转倒扣（例如目标要求倒扣罩住另一物体，但当前容器开口朝上正放或侧躺无法翻转）；\n"
        "   - 需要双臂协同、拧旋螺纹、倾倒液体，或物体所有可抓方向宽度均明显超过 105mm，或画面中根本不存在指令提到的关键目标物体。\n"
        "3. 通用拆解策略（优先高效、防错、顺序合理）：\n"
        "   - **多物体分类 / 依次搬运任务**（如“把熟番茄放到框里，把生的放到杯子里”、“把笔和胶带放进框里”）：\n"
        f"     {multi_object}\n"
        "     **数量上限与边缘防误检**：若指令已明确写出目标数量（如“将3个打印件分类”“把四个打印件放到框里”），`[pick_place]` 子任务总数严禁超过该数量；若指令要求“保证框里有 N 个”且框内已有部分物体，先核对框内已有件数并只为桌面上尚未入框的剩余物体生成子任务以凑齐 N 个；忽略全景图最底边紧贴机械臂底座/夹爪边缘的反光、线夹或杂物（属不可达死区）。\n"
        "     **顺序规划原则**：先抓无遮挡/靠前/易抓的目标；若有遮挡物或障碍物，先拆一条 `[move]` 把障碍移到空桌面再抓目标。\n"
        "   - **罩/盖类任务**：若用于罩盖的容器当前开口已朝下且可抓取，拆为 ① `[pick]` 抓起并抬离该容器；② `[cover]` 移到被罩目标正上方垂直释放；"
        "`place_height_hint_mm` 按通用几何估算为 `被罩目标高度 + 容器半高 - 10mm`（让容器下沿刚好套住目标顶部后垂直自然落罩）。\n"
        "   - **堆叠/置顶类任务**：拆为 ① `[pick]` 抓起上方物体；② `[place]` 放到下方物体正上方；"
        "`place_height_hint_mm` 按 `下方物体顶面高度 + 上方物体半高 + 5~10mm` 估算。\n"
        "   - **归位要求**：若原始指令要求最后回到初始位置，在末尾追加 1 条 `[home]` 子任务。\n"
        "4. 每条子指令必须独立、具体、精短（<= 50 字），只包含当前这一步的单一目标：\n"
        "   - **同类多物体必须给出唯一方位与外观区分**（例如标题用“左青物放右框 / 右青物放右框”，指令写明“画面偏中下/偏右下的青色圆物”，严禁多条子任务使用完全相同的模糊标题）；\n"
        "   - **多容器分类必须显式区分每个容器的唯一方位与外观**：当画面有 2 个及以上容器（尤其是上下或左右紧挨的同色容器）时，每条子任务的 `title`、`instruction` 和 `destination_label` 都必须明确区分相对方位与结构特征（例如“右上实心浅框” vs “右下镂空高篮”），严禁笼统全部写成“右框/白框”；同一类别必须共用完全一致的 `destination_label`，不同类别必须指向不同容器；\n"
        "   - **严禁臆测毫米尺寸**，仅描述外观特征（如“小尺寸/细长/高容器”）并由底层通过网格跨度 `(span_u, span_v)` 实测真实尺寸。"
    )


def _coerce_bool(val: Any) -> bool | None:
    """兼容模型返回布尔值或字符串形式的 'true'/'false'。"""
    if isinstance(val, bool):
        return val
    if isinstance(val, str):
        low = val.strip().lower()
        if low in ("true", "yes", "1"):
            return True
        if low in ("false", "no", "0"):
            return False
    return None


def plan_complex_task(
    *,
    instruction: str,
    scan_image_b64: str,
    cfg: dict[str, str],
    abort_event: threading.Event | None = None,
    llm_caller: Callable[..., dict[str, Any]] | None = None,
    scene_3d_summary: list[dict[str, float]] | None = None,
) -> TaskPlan:
    """调用一次轻量 Planner 拆解复杂任务；任何异常均安全降级为直接执行原指令。"""
    if abort_event is not None and abort_event.is_set():
        return TaskPlan(feasible=True, used_planner=False)

    height_hint_text = ""
    if scene_3d_summary:
        heights = [
            float(b["height_mm"])
            for b in scene_3d_summary
            if isinstance(b, dict) and b.get("height_mm") is not None
        ]
        if heights:
            height_hint_text = (
                f"【深度相机实测参考】桌面共检测到 {len(heights)} 处凸起物体/容器，"
                f"实测顶高约 {min(heights):.0f}~{max(heights):.0f}mm（仅作高度参考，物体方位请直接以全景图为准）。\n"
            )

    inventory_sort = bool(_SORTING_RE.search(instruction) and not _QUANTITY_RE.search(instruction))
    messages: list[dict[str, Any]] = [
        {"role": "system", "content": _planner_system_prompt(inventory_sort=inventory_sort)},
        {
            "role": "user",
            "content": [
                {
                    "type": "text",
                    "text": (
                        f"用户原始指令：「{instruction}」\n"
                        + height_hint_text
                        + "请观察当前桌面全景图，判断物理可行性并调用 `submit_task_plan` 输出极简拆解方案。"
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
    planner_thinking = 384 if inventory_sort else 256
    try:
        res = caller(
            cfg,
            messages,
            PLANNER_TOOLS,
            max_tokens=2560,
            timeout_s=35.0,
            max_retries=1,
            thinking_budget=planner_thinking,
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
    if not isinstance(raw_subtasks, list) or not raw_subtasks:
        return TaskPlan(feasible=True, latency_ms=latency_ms, used_planner=False)

    has_inventory = inventory_sort and any(
        isinstance(raw, dict) and "source_instances" in raw for raw in raw_subtasks
    )
    subtasks: list[SubtaskItem] = []
    counted_groups = 0
    for raw in (raw_subtasks if has_inventory else raw_subtasks[:6]):
        if not isinstance(raw, dict):
            continue
        title = str(raw.get("title") or "").strip()
        sub_inst = str(raw.get("instruction") or "").strip()
        gtype = str(raw.get("goal_type") or "pick").strip().lower()
        if gtype not in VALID_GOAL_TYPES:
            has_pick = bool(re.search(r"抓|拿|夹|拾", sub_inst))
            has_place = bool(re.search(r"放|盖|罩|扣|移|入|进", sub_inst))
            gtype = "pick_place" if (has_pick and has_place) else ("place" if has_place else "pick")
        if not sub_inst:
            continue
        if not title:
            title = sub_inst[:12]
        hint_raw = raw.get("place_height_hint_mm")
        hint_mm: float | None = None
        if isinstance(hint_raw, (int, float)) and 0.0 <= float(hint_raw) <= 220.0:
            hint_mm = round(float(hint_raw), 1)
        dest_label = str(raw.get("destination_label") or "").strip()[:18]
        actions = [(title, sub_inst)]
        instances = raw.get("source_instances")
        if (
            inventory_sort
            and gtype == "pick_place"
            and isinstance(instances, list)
            and instances
            and all(
                isinstance(item, dict)
                and isinstance(item.get("source"), str)
                and item["source"].strip()
                and _coerce_bool(item.get("at_destination")) is not None
                for item in instances
            )
        ):
            counted_groups += 1
            sources = dict.fromkeys(
                item["source"].strip()
                for item in instances
                if not _coerce_bool(item.get("at_destination"))
            )
            actions = [
                (f"{source}·{title}", f"优先处理当前画面中对应的{source}。{sub_inst}")
                for source in sources
            ]
        for action_title, action_instruction in actions:
            subtasks.append(
                SubtaskItem(
                    index=len(subtasks) + 1,
                    title=action_title[:18],
                    instruction=action_instruction,
                    goal_type=gtype,
                    place_height_hint_mm=hint_mm,
                    destination_label=dest_label,
                    status="running" if len(subtasks) == 0 else "pending",
                )
            )

    if not has_inventory:
        explicit_cnt = _extract_explicit_item_count(instruction)
        if explicit_cnt is not None:
            kept: list[SubtaskItem] = []
            pp_kept = 0
            trimmed = 0
            for item in subtasks:
                if item.goal_type == "pick_place":
                    if pp_kept >= explicit_cnt:
                        trimmed += 1
                        continue
                    pp_kept += 1
                kept.append(item)
            if trimmed > 0:
                logger.warning(
                    "Planner 拆解出 %d 个 pick_place 超出指令明确数量 %d，已截断多余 %d 项",
                    pp_kept + trimmed,
                    explicit_cnt,
                    trimmed,
                )
                subtasks = [
                    SubtaskItem(
                        index=i + 1,
                        title=s.title,
                        instruction=s.instruction,
                        goal_type=s.goal_type,
                        place_height_hint_mm=s.place_height_hint_mm,
                        destination_label=s.destination_label,
                        status="running" if i == 0 else "pending",
                    )
                    for i, s in enumerate(kept)
                ]

    complete_inventory = counted_groups > 0 and counted_groups == len(raw_subtasks)
    if len(subtasks) < 2 and not complete_inventory:
        return TaskPlan(feasible=True, latency_ms=latency_ms, used_planner=False)

    logger.info(
        "复杂任务已拆解为 %d 个子任务 (%dms): %s",
        len(subtasks),
        latency_ms,
        " -> ".join(f"[{s.goal_type}]{s.title}" for s in subtasks) if subtasks else "全部已归位",
    )
    return TaskPlan(
        feasible=True,
        subtasks=subtasks,
        latency_ms=latency_ms,
        used_planner=True,
        already_complete=complete_inventory and not subtasks,
    )
