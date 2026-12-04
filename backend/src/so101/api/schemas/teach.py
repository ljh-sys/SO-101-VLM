"""示教请求模型。"""
from __future__ import annotations

from pydantic import BaseModel, Field


class AddActionRequest(BaseModel):
    name: str = Field(..., min_length=1, max_length=60)
    is_home: bool = False


class UpdateActionRequest(BaseModel):
    name: str | None = Field(None, min_length=1, max_length=60)
    positions: dict[str, int] | None = None


class PlayRequest(BaseModel):
    interval_ms: int = Field(1200, ge=100, le=20000)
    loops: int = Field(1, ge=1, le=50)
