"""复杂任务拆解与子任务执行的数据模型。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

VALID_GOAL_TYPES = frozenset({"pick", "place", "pick_place", "cover", "move", "home"})


@dataclass
class SubtaskItem:
    index: int
    title: str
    instruction: str
    goal_type: str
    place_height_hint_mm: float | None = None
    destination_label: str = ""
    status: str = "pending"  # pending | running | done | failed

    def to_dict(self) -> dict[str, Any]:
        return {
            "index": self.index,
            "title": self.title,
            "instruction": self.instruction,
            "goal_type": self.goal_type,
            "place_height_hint_mm": self.place_height_hint_mm,
            "destination_label": self.destination_label,
            "status": self.status,
        }


@dataclass
class TaskPlan:
    feasible: bool = True
    infeasible_reason: str = ""
    subtasks: list[SubtaskItem] = field(default_factory=list)
    latency_ms: int = 0
    used_planner: bool = False
    already_complete: bool = False

    def to_ui_list(self) -> list[dict[str, Any]]:
        return [s.to_dict() for s in self.subtasks]
