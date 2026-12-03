"""设置与标定请求模型。"""
from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field, model_validator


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


class LlmProfileRequest(BaseModel):
    name: str = Field("", max_length=120)
    provider: str = Field(..., min_length=1, max_length=40)
    model: str = Field(..., min_length=1, max_length=160)
    base_url: str = Field(..., max_length=300)
    api_key: str = Field("", max_length=500)
    temperature: float = Field(0.7, ge=0, le=2)
    max_tokens: int = Field(4096, ge=1, le=131072)
    system_prompt: str = Field("", max_length=4000)
    activate: bool = True


class LlmModelsRequest(BaseModel):
    base_url: str = Field("", max_length=300)
    api_key: str = Field("", max_length=500)
    profile_id: str = Field("", max_length=64)


class LlmTestRequest(BaseModel):
    base_url: str = Field("", max_length=300)
    api_key: str = Field("", max_length=500)
    model: str = Field("", max_length=160)
    profile_id: str = Field("", max_length=64)
    check_vision: bool = True


class CameraSettingsRequest(BaseModel):
    slot: int = Field(1, ge=1, le=2)
    device: str = Field("", max_length=256)
    resolution: str = Field("1280x720", max_length=20)
    rotation: int = 0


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
    updated_at: str | None = None

    @model_validator(mode="after")
    def validate_joint_keys(self) -> "ArmViewCalibrationRequest":
        if set(self.joints) != {str(sid) for sid in range(1, 6)}:
            raise ValueError("joints 必须且仅包含 1-5 号关节标定")
        return self


class CloudStorageSettingsRequest(BaseModel):
    enabled: bool = True
    provider: str = Field(default="aliyun_oss", max_length=32)
    endpoint: str = Field(default="", max_length=256)
    region: str = Field(default="cn-beijing", max_length=64)
    bucket: str = Field(default="", max_length=128)
    access_key_id: str = Field(default="", max_length=128)
    access_key_secret: str | None = Field(default=None, max_length=256)
    prefix: str = Field(default="", max_length=128)
    addressing_style: str = Field(default="virtual", max_length=16)
    presign_expires_s: int = Field(default=900, ge=60, le=86400)
    configure_cors: bool = True
