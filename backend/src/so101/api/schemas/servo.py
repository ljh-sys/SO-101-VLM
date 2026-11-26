"""串口与舵机请求模型。"""
from __future__ import annotations

from pydantic import BaseModel, Field

from so101.domain.servo import POSITION_CENTER


class ConnectRequest(BaseModel):
    port: str = "/dev/ttyUSB0"
    baud: int = 1_000_000


class ScanRequest(BaseModel):
    first: int = Field(1, ge=0, le=253)
    last: int = Field(20, ge=0, le=253)


class GoalRequest(BaseModel):
    position: int = Field(POSITION_CENTER, ge=0, le=4095)


class TorqueRequest(BaseModel):
    enable: bool = True


class TeachModeRequest(BaseModel):
    enable: bool = True
