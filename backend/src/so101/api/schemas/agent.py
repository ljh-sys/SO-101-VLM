"""智能体请求模型。"""
from __future__ import annotations

from pydantic import BaseModel, Field


class AgentRunRequest(BaseModel):
    instruction: str = Field(..., min_length=1, max_length=600)
    max_steps: int = Field(15, ge=1, le=30)
    max_motion_s: float = Field(45.0, ge=5.0, le=120.0)
    dry_run: bool = False
    auto_cruise: bool = True
    camera_view: str = Field("front_facing", max_length=40)


class ManualCommandRequest(BaseModel):
    action: str = Field(..., min_length=1, max_length=20)
    value_mm: float = Field(20.0, ge=0.0, le=120.0)


class CruiseDescendRequest(BaseModel):
    cruise_z: float | None = None
