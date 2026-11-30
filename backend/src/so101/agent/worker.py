"""闭环执行器兼容入口：实际实现已拆分为 observe / dispatch / loop 三层。"""
from __future__ import annotations

from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.loop import run_closed_loop
from so101.agent.observe import ObservationFrame, build_observation, capture_fresh_frame

__all__ = [
    "ObservationFrame",
    "SessionContext",
    "build_observation",
    "capture_fresh_frame",
    "dispatch_tool_call",
    "run_closed_loop",
]
