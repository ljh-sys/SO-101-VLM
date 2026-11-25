"""Pydantic request schemas for the SO-101 control console API."""
from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field, model_validator

from servo_bus import POSITION_CENTER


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


class SpeedSettingsRequest(BaseModel):
    speed_percent: int = Field(..., ge=1, le=100)


class SerialSettingsRequest(BaseModel):
    port: str
    baud: int = Field(1_000_000, ge=1, le=4_000_000)


class LlmConfigRequest(BaseModel):
    provider: str = Field(..., min_length=1, max_length=40)
    model: str = Field(..., min_length=1, max_length=160)
    base_url: str = Field(..., max_length=300)
    api_key: str = Field("", max_length=500)
    temperature: float = Field(0.7, ge=0, le=2)
    max_tokens: int = Field(4096, ge=1, le=131072)
    system_prompt: str = Field("", max_length=4000)
    enabled: bool = True


class CameraSettingsRequest(BaseModel):
    device: str = Field("", max_length=64)
    resolution: str = Field("640x480", max_length=20)
    rotation: int = 0


class HeightsSettingsRequest(BaseModel):
    cruise_height_z: float = Field(..., ge=-160.0, le=350.0)
    grasp_height_z: float | None = Field(None, ge=-160.0, le=350.0)
    step_size_mm: float = Field(20.0, ge=5.0, le=60.0)


class HeightCaptureRequest(BaseModel):
    target: str = Field(..., pattern="^(cruise|grasp)$")


class VerticalModeRequest(BaseModel):
    enable: bool


class JointViewCalibration(BaseModel):
    sign: Literal[1, -1]
    offset_deg: float = Field(..., ge=-180.0, le=180.0)


class GripperViewCalibration(BaseModel):
    closed_tick: int = Field(1450, ge=0, le=4095)
    open_tick: int = Field(2850, ge=0, le=4095)
    closed_deg: float = Field(..., ge=-180.0, le=180.0)
    open_deg: float = Field(..., ge=-180.0, le=180.0)

    @model_validator(mode="after")
    def validate_tick_span(self) -> "GripperViewCalibration":
        if self.closed_tick == self.open_tick:
            raise ValueError("夹爪闭合与张开刻度不能相同")
        return self


class ArmViewCalibrationRequest(BaseModel):
    joints: dict[str, JointViewCalibration]
    gripper: GripperViewCalibration

    @model_validator(mode="after")
    def validate_joint_keys(self) -> "ArmViewCalibrationRequest":
        if set(self.joints) != {str(sid) for sid in range(1, 6)}:
            raise ValueError("joints 必须且仅包含 1-5 号关节标定")
        return self
