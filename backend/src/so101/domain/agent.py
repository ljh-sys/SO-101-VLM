"""智能体运行参数。"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class AgentRunSpec:
    instruction: str
    max_steps: int = 15
    max_motion_s: float = 45.0
    dry_run: bool = False
    auto_cruise: bool = True
    camera_view: str = "front_facing"
