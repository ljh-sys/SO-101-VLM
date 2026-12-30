"""子任务执行状态机（SubtaskRunner）：上下文隔离、物理自动交接与阶段进度管理。"""
from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any

from so101.agent.planning.models import SubtaskItem, TaskPlan

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class HandoverDecision:
    advanced: bool
    need_rescan: bool = False
    reset_place_flags: bool = False
    reuse_initial_scan: bool = False
    message: str = ""


class SubtaskRunner:
    """管理复杂任务拆解后的多阶段子任务状态流转；空计划时全部为无开销透传。"""

    def __init__(self, root_instruction: str) -> None:
        self.root_instruction = root_instruction
        self._subtasks: list[SubtaskItem] = []
        self._idx: int = 0

    @property
    def active(self) -> bool:
        return len(self._subtasks) >= 1

    @property
    def current(self) -> SubtaskItem | None:
        if not self.active or self._idx >= len(self._subtasks):
            return None
        return self._subtasks[self._idx]

    @property
    def has_next(self) -> bool:
        return self.active and (self._idx + 1 < len(self._subtasks))

    def peek_next(self) -> SubtaskItem | None:
        """在不改变当前进度的前提下返回下一阶段子任务。"""
        if not self.has_next:
            return None
        return self._subtasks[self._idx + 1]

    def next_needs_rescan(self, *, has_cached_scan: bool = False) -> bool:
        """若存在下一阶段且缺少可复用的首帧全景扫描图，则返回 True（用于松爪即融合回扫）。"""
        if not self.has_next or has_cached_scan:
            return False
        nxt = self._subtasks[self._idx + 1]
        return nxt.goal_type in ("pick", "pick_place", "move")

    def activate(self, plan: TaskPlan) -> bool:
        if not plan.used_planner or not plan.feasible or not plan.subtasks:
            return False
        self._subtasks = list(plan.subtasks)
        self._idx = 0
        for i, item in enumerate(self._subtasks):
            item.status = "running" if i == 0 else "pending"
        return True

    def ui_plan(self) -> list[dict[str, Any]]:
        return [s.to_dict() for s in self._subtasks]

    def current_instruction(self) -> str:
        cur = self.current
        return cur.instruction if cur is not None else self.root_instruction

    def current_is_place_phase(self, default_is_place: bool) -> bool:
        cur = self.current
        if cur is None:
            return default_is_place
        return cur.goal_type in ("place", "pick_place", "cover", "move")

    def build_subtask_prompt_note(self) -> str:
        """生成给底层视觉控制器的精简阶段聚焦提示与全局进度清单（简单任务返回空串）。"""
        return self.build_subtask_prompt_note_for_index(self._idx)

    def build_subtask_prompt_note_for_index(self, target_idx: int) -> str:
        """按指定阶段索引生成精简阶段聚焦提示（不改变当前执行状态，供后台预取下一阶段指令）。"""
        if not self.active or target_idx < 0 or target_idx >= len(self._subtasks):
            return ""
        cur = self._subtasks[target_idx]
        total = len(self._subtasks)
        plan_lines: list[str] = []
        for i, item in enumerate(self._subtasks):
            tag = "[已完成]" if i < target_idx else ("[当前]" if i == target_idx else "[待执行]")
            plan_lines.append(f"  {tag} {item.index}. [{item.goal_type}] {item.title}")
        lines = [
            f"【复杂任务全局规划（总目标：{self.root_instruction}）】",
            *plan_lines,
            f"【当前执行阶段 {cur.index}/{total}：{cur.title}】",
            f"- 本阶段 ONLY 专注完成：「{cur.instruction}」，切勿混淆或提前处理其他阶段的物体与容器。",
        ]
        if target_idx + 1 < total:
            lines.append("- 本阶段完成后系统会自动切换下一阶段，**切勿在此步提前宣布总任务完成**。")
        if cur.goal_type == "pick_place":
            lines.append(
                "- **抓放一体阶段提示**：在空爪扫描位调用 `hover_pixel` 时，请一并传入当前目标的 `(u, v)` 与其对应目的地的 `(place_u, place_v, place_target_height_mm)`，"
                "并在 `descend_and_pick` 传入 `place_height_mm` 以便抓稳后无缝接力投放。"
            )
            if cur.destination_label:
                other_dests = list(
                    dict.fromkeys(
                        item.destination_label
                        for item in self._subtasks
                        if item.destination_label and item.destination_label != cur.destination_label
                    )
                )
                if other_dests:
                    lines.append(
                        f"- **目的地防混框**：本阶段指定容器为「{cur.destination_label}」，严禁投放到其他类别容器（{'、'.join(other_dests)}）；"
                        "若两个容器紧邻，请务必将 `(place_u, place_v)` 瞄准本容器自身开口正中心，切勿点在两框交界隔墙上。"
                    )
            if cur.place_height_hint_mm is not None:
                lines.append(f"- **建议放置高度**：`place_height_mm ≈ {cur.place_height_hint_mm:.0f} mm`。")
        elif cur.goal_type == "cover":
            if cur.place_height_hint_mm is not None:
                lines.append(
                    f"- **罩/盖投放提示**：调用 `place_pixel(u, v, place_height_mm={cur.place_height_hint_mm:.0f}, place_target_height_mm=0)` "
                    "将手中开口朝下的容器精准移至被罩目标正上方后垂直释放，确保自然套住目标而不侧撞。"
                )
            else:
                lines.append(
                    "- **罩/盖投放提示**：调用 `place_pixel(u, v, place_height_mm=..., place_target_height_mm=0)`，"
                    "`place_height_mm` 按「被罩目标高度 + 手持容器半高 - 10mm」动态估算，垂直释放自然套住目标。"
                )
        elif cur.goal_type in ("place", "move") and cur.place_height_hint_mm is not None:
            lines.append(
                f"- **建议放置高度**：`place_height_mm ≈ {cur.place_height_hint_mm:.0f} mm`。"
            )
        return "\n".join(lines)

    def evaluate_handover(
        self,
        *,
        tool_name: str,
        tool_out: dict[str, Any],
        holding_now: bool,
        z_mm: float,
        grasp_z: float,
        blocked: bool,
        placed_ok: bool,
        is_done_called: bool,
        done_ok: bool,
        has_cached_scan: bool = False,
    ) -> HandoverDecision:
        """根据物理执行证据判断是否自动交接到下一个子任务。"""
        cur = self.current
        if cur is None or not self.has_next:
            return HandoverDecision(advanced=False)

        # 阶段为 pick：只要物理实测抓起并抬离安全净空，立即自动切入下一阶段（省掉一次多余 done 推理）
        if cur.goal_type == "pick":
            lifted_ok = holding_now and (z_mm >= grasp_z + 20.0) and not blocked
            if lifted_ok or (is_done_called and done_ok and holding_now):
                return self._advance(
                    need_rescan=False,
                    reset_place_flags=False,
                    msg=f"子任务 {cur.index}「{cur.title}」已物理抓起，自动切入下一阶段",
                )

        # 阶段为 place / pick_place / cover / move：完成释放且还有后续子任务（例如多物体第 2 个目标）
        if cur.goal_type in ("place", "pick_place", "cover", "move"):
            released_ok = (bool(tool_out.get("placed")) or (is_done_called and done_ok and placed_ok)) and not holding_now
            if released_ok:
                nxt = self._subtasks[self._idx + 1]
                wants_scan_view = nxt.goal_type in ("pick", "pick_place", "move")
                reuse_scan = bool(wants_scan_view and has_cached_scan)
                return self._advance(
                    need_rescan=(wants_scan_view and not reuse_scan),
                    reset_place_flags=True,
                    reuse_initial_scan=reuse_scan,
                    msg=f"子任务 {cur.index}「{cur.title}」已放置释放，切入下一阶段「{nxt.title}」",
                )

        # 阶段为 home：安全归位完成
        if cur.goal_type == "home" and tool_name == "go_home" and not blocked:
            return self._advance(
                need_rescan=False,
                reset_place_flags=False,
                msg=f"子任务 {cur.index}「{cur.title}」已完成",
            )

        return HandoverDecision(advanced=False)

    def _advance(
        self,
        *,
        need_rescan: bool,
        reset_place_flags: bool,
        reuse_initial_scan: bool = False,
        msg: str,
    ) -> HandoverDecision:
        self._subtasks[self._idx].status = "done"
        self._idx += 1
        self._subtasks[self._idx].status = "running"
        logger.info("SubtaskRunner 自动交接: %s", msg)
        return HandoverDecision(
            advanced=True,
            need_rescan=need_rescan,
            reset_place_flags=reset_place_flags,
            reuse_initial_scan=reuse_initial_scan,
            message=msg,
        )

    def mark_finished(self, final_status: str) -> None:
        if not self.active:
            return
        if final_status == "success":
            for item in self._subtasks:
                item.status = "done"
        elif self._idx < len(self._subtasks):
            self._subtasks[self._idx].status = "failed"
