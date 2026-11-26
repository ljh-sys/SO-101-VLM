"""设置与标定路由。"""
from __future__ import annotations

import logging
import re
from typing import Any

from fastapi import APIRouter, HTTPException
from pydantic import ValidationError

from so101 import config, kinematics
from so101.api.schemas import (
    ArmViewCalibrationRequest,
    CameraSettingsRequest,
    HeightCaptureRequest,
    HeightsSettingsRequest,
    LlmConfigRequest,
    SerialSettingsRequest,
    SpeedSettingsRequest,
    VerticalModeRequest,
)
from so101.domain.calibration import fit_vertical_model
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import goal_speed_limit
from so101.repositories import settings_repo, vertical_repo

logger = logging.getLogger(__name__)

router = APIRouter(tags=["settings"])

ARM_VIEW_CALIBRATION_KEY = "arm_view_calibration"


@router.get("/api/settings")
def get_settings() -> dict[str, Any]:
    with runtime.lock:
        percent = runtime.state["speed_percent"]
        port = runtime.state["serial_port"]
        baud = runtime.state["serial_baud"]
    camera_device = settings_repo.get("camera_device") or ""
    camera_resolution = settings_repo.get("camera_resolution") or "640x480"
    camera_rotation_raw = settings_repo.get("camera_rotation") or "0"
    try:
        camera_rotation = int(camera_rotation_raw)
    except ValueError:
        camera_rotation = 0
    if camera_rotation not in (0, 90, 180, 270):
        camera_rotation = 0
    return {
        "speed_percent": percent,
        "goal_speed": goal_speed_limit(percent),
        "serial_port": port,
        "serial_baud": baud,
        "camera_device": camera_device,
        "camera_resolution": camera_resolution,
        "camera_rotation": camera_rotation,
    }


@router.post("/api/settings/camera")
def update_camera_settings(req: CameraSettingsRequest) -> dict[str, Any]:
    if req.device and not config.CAMERA_DEVICE_RE.fullmatch(req.device):
        raise HTTPException(status_code=400, detail="相机设备格式错误")
    if not re.fullmatch(r"\d{3,4}x\d{3,4}", req.resolution):
        raise HTTPException(status_code=400, detail="分辨率格式错误")
    if req.rotation not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="旋转角度仅支持 0/90/180/270")
    try:
        settings_repo.set("camera_device", req.device)
        settings_repo.set("camera_resolution", req.resolution)
        settings_repo.set("camera_rotation", str(req.rotation))
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存相机配置失败: {exc}") from exc
    return {
        "ok": True,
        "camera_device": req.device,
        "camera_resolution": req.resolution,
        "camera_rotation": req.rotation,
    }


@router.get("/api/settings/arm-view")
def get_arm_view_calibration() -> dict[str, Any]:
    """读取仅用于三维显示的姿态标定；缺失或损坏时返回 null，由前端使用默认值。"""
    raw = settings_repo.get(ARM_VIEW_CALIBRATION_KEY)
    if not raw:
        return {"ok": True, "calibration": None}
    try:
        calibration = ArmViewCalibrationRequest.model_validate_json(raw)
    except ValidationError:
        logger.warning("存储的三维姿态标定数据无效，已忽略")
        return {"ok": True, "calibration": None}
    return {"ok": True, "calibration": calibration.model_dump()}


@router.post("/api/settings/arm-view")
def update_arm_view_calibration(req: ArmViewCalibrationRequest) -> dict[str, Any]:
    try:
        settings_repo.set(ARM_VIEW_CALIBRATION_KEY, req.model_dump_json())
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存三维姿态标定失败: {exc}") from exc
    return {"ok": True, "calibration": req.model_dump()}


@router.post("/api/settings")
def update_settings(req: SpeedSettingsRequest) -> dict[str, Any]:
    runtime.save_persisted_settings(req.speed_percent)
    with runtime.lock:
        runtime.state["speed_percent"] = req.speed_percent
        bus = runtime.state["bus"]
        ids = list(runtime.state["ids"])
        port = runtime.state["serial_port"]
        baud = runtime.state["serial_baud"]
    if bus is not None and bus.is_open:
        bus.sync_set_goal_speed(ids, goal_speed_limit(req.speed_percent))
    return {
        "ok": True,
        "speed_percent": req.speed_percent,
        "goal_speed": goal_speed_limit(req.speed_percent),
        "serial_port": port,
        "serial_baud": baud,
    }


@router.post("/api/settings/serial")
def update_serial_settings(req: SerialSettingsRequest) -> dict[str, Any]:
    if not config.SERIAL_PORT_RE.fullmatch(req.port):
        raise HTTPException(
            status_code=400,
            detail="只支持外部串口 /dev/ttyUSB* 或 /dev/ttyACM*",
        )
    with runtime.lock:
        runtime.state["serial_port"] = req.port
        runtime.state["serial_baud"] = req.baud
    try:
        runtime.save_persisted_settings()
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存串口配置失败: {exc}") from exc
    return {"ok": True, "serial_port": req.port, "serial_baud": req.baud}


@router.get("/api/settings/heights")
def get_height_settings() -> dict[str, Any]:
    cruise_raw = settings_repo.get("cruise_height_z")
    step_raw = settings_repo.get("step_size_mm")

    cruise_z = float(cruise_raw) if cruise_raw is not None else 65.0
    step_size = float(step_raw) if step_raw is not None else 20.0

    ticks = runtime.get_servo_ticks()
    current_xyz = kinematics.estimate_cartesian_position(ticks) if ticks else (0.0, 0.0, 0.0)

    return {
        "ok": True,
        "cruise_height_z": cruise_z,
        "step_size_mm": step_size,
        "current_z": current_xyz[2],
        "current_xyz": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
    }


@router.post("/api/settings/heights")
def save_height_settings(req: HeightsSettingsRequest) -> dict[str, Any]:
    settings_repo.set("cruise_height_z", str(req.cruise_height_z))
    if req.grasp_height_z is not None:
        settings_repo.set("grasp_height_z", str(req.grasp_height_z))
    settings_repo.set("step_size_mm", str(req.step_size_mm))
    res: dict[str, Any] = {
        "ok": True,
        "cruise_height_z": req.cruise_height_z,
        "step_size_mm": req.step_size_mm,
    }
    if req.grasp_height_z is not None:
        res["grasp_height_z"] = req.grasp_height_z
    return res


@router.post("/api/settings/heights/capture")
def capture_height_setting(req: HeightCaptureRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    if not ticks:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，无法捕获高度")

    current_xyz = kinematics.estimate_cartesian_position(ticks)
    curr_z = current_xyz[2]

    if req.target == "cruise":
        settings_repo.set("cruise_height_z", str(curr_z))
    elif req.target == "grasp":
        settings_repo.set("grasp_height_z", str(curr_z))

    cruise_raw = settings_repo.get("cruise_height_z")
    step_raw = settings_repo.get("step_size_mm")

    return {
        "ok": True,
        "captured_target": req.target,
        "captured_z": curr_z,
        "cruise_height_z": float(cruise_raw) if cruise_raw is not None else 65.0,
        "step_size_mm": float(step_raw) if step_raw is not None else 20.0,
    }


@router.get("/api/settings/vertical/samples")
def get_vertical_teach_samples() -> dict[str, Any]:
    samples = vertical_repo.get_samples()
    calib = vertical_repo.get_calib()
    with runtime.lock:
        servos = dict(runtime.state["servos"])
        is_mode = bool(runtime.state.get("vertical_teach_mode", False))
    current_servos: dict[str, int] = {}
    for sid in [2, 3, 4, 5]:
        s = servos.get(str(sid), {})
        if s.get("position") is not None:
            current_servos[str(sid)] = s["position"]
    return {
        "ok": True,
        "calibrated": calib["calibrated"],
        "params": calib,
        "samples": samples,
        "sample_count": len(samples),
        "teach_mode": is_mode,
        "current_servos": current_servos,
    }


@router.post("/api/settings/vertical/mode")
def set_vertical_teach_mode(req: VerticalModeRequest) -> dict[str, Any]:
    bus = runtime.bus()
    with runtime.lock:
        runtime.state["vertical_teach_mode"] = req.enable
        ids = list(runtime.state["ids"])
    target_ids = [sid for sid in [2, 3, 4, 5] if sid in ids]
    for sid in target_ids:
        try:
            bus.set_torque(sid, not req.enable)
        except Exception:
            pass
    return {"ok": True, "teach_mode": req.enable}


@router.post("/api/settings/vertical/capture")
def capture_vertical_teach_sample() -> dict[str, Any]:
    servos = runtime.servos()
    t2 = servos.get("2", {}).get("position")
    t3 = servos.get("3", {}).get("position")
    t4 = servos.get("4", {}).get("position")
    t5 = servos.get("5", {}).get("position", 2048)

    if t2 is None or t3 is None or t4 is None:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认连接正常")

    vertical_repo.add_sample(t2, t3, t4, t5)
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@router.delete("/api/settings/vertical/samples/{sample_id}")
def delete_vertical_teach_sample(sample_id: int) -> dict[str, Any]:
    vertical_repo.delete_sample(sample_id)
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@router.delete("/api/settings/vertical/samples")
def clear_vertical_teach_samples() -> dict[str, Any]:
    vertical_repo.clear_samples()
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@router.post("/api/settings/vertical/fit")
def fit_vertical_teach_model() -> dict[str, Any]:
    samples = vertical_repo.get_samples()
    if len(samples) < 3:
        raise HTTPException(status_code=400, detail="至少需要采集 3 个不同姿势点才能进行回归拟合学习")
    pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
    a, b, c, mae = fit_vertical_model(pts)
    vertical_repo.save_calib(a, b, c, mae)
    kinematics.refresh_vertical_calib()
    bus = runtime.bus()
    with runtime.lock:
        runtime.state["vertical_teach_mode"] = False
        ids = list(runtime.state["ids"])
    for sid in [2, 3, 4, 5]:
        if sid in ids:
            try:
                bus.set_torque(sid, True)
            except Exception:
                pass
    return get_vertical_teach_samples()


@router.post("/api/settings/vertical/test")
def test_vertical_teach_compensation() -> dict[str, Any]:
    bus = runtime.bus()
    servos = runtime.servos()
    t2 = servos.get("2", {}).get("position")
    t3 = servos.get("3", {}).get("position")
    if t2 is None or t3 is None:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置")

    for sid in [2, 3, 4, 5]:
        try:
            bus.set_torque(sid, True)
        except Exception:
            pass
    with runtime.lock:
        runtime.state["vertical_teach_mode"] = False

    t4_target = kinematics.compute_vertical_wrist_tick(t2, t3)
    bus.sync_set_goals({4: t4_target, 5: 2048})
    return {
        "ok": True,
        "t2": t2,
        "t3": t3,
        "t4_target": t4_target,
        "t5_target": 2048,
    }


@router.get("/api/llm/config")
def get_llm_config() -> dict[str, Any]:
    return config.read_llm_config()


@router.post("/api/llm/config")
def update_llm_config(req: LlmConfigRequest) -> dict[str, Any]:
    settings_repo.set("llm_provider", req.provider.strip())
    settings_repo.set("llm_model", req.model.strip())
    settings_repo.set("llm_base_url", req.base_url.strip())
    settings_repo.set("llm_temperature", str(req.temperature))
    settings_repo.set("llm_max_tokens", str(req.max_tokens))
    settings_repo.set("llm_system_prompt", req.system_prompt)
    settings_repo.set("llm_enabled", "1" if req.enabled else "0")
    if req.api_key.strip():
        settings_repo.set("llm_api_key", req.api_key.strip())
    return config.read_llm_config()


@router.delete("/api/llm/config")
def reset_llm_config() -> dict[str, Any]:
    for key in config.LLM_SETTING_KEYS.values():
        settings_repo.delete(key)
    return config.read_llm_config()
