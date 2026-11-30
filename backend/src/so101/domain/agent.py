"""智能体运行参数。"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class AgentRunSpec:
    instruction: str
    max_motion_s: float = 45.0
    dry_run: bool = False
    camera_view: str = "wrist_eye_in_hand"
