"""设置与标定路由。"""
from __future__ import annotations

import json
import logging
import re
import time
from typing import Any

from fastapi import APIRouter, HTTPException
from pydantic import ValidationError

from so101 import kinematics
from so101.core import config
from so101.api.schemas import (
    ArmViewCalibrationRequest,
    CameraSettingsRequest,
    CloudStorageSettingsRequest,
    LlmConfigRequest,
    LlmModelsRequest,
    LlmProfileRequest,
    LlmTestRequest,
    SerialSettingsRequest,
    SpeedSettingsRequest,
    VerticalModeRequest,
)
from so101.core.crypto import decrypt_secret, encrypt_secret
from so101.domain import llm_profiles
from so101.domain.calibration import fit_vertical_model
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import goal_speed_limit
from so101.integrations.llm import fetch_available_models, test_vlm_connectivity
from so101.repositories import settings_repo, vertical_repo
from so101.storage import (
    S3ObjectStorage,
    get_object_storage,
    invalidate_storage_client,
    load_storage_config,
    public_storage_config,
    save_storage_config,
)

logger = logging.getLogger(__name__)

router = APIRouter(tags=["settings"])

ARM_VIEW_CALIBRATION_KEY = "arm_view_calibration"


def _camera_key(slot: int, field: str) -> str:
    return f"camera_{field}" if slot == 1 else f"camera{slot}_{field}"


def _read_camera(slot: int) -> dict[str, Any]:
    device = settings_repo.get(_camera_key(slot, "device")) or ""
    resolution = settings_repo.get(_camera_key(slot, "resolution")) or "640x480"
    rotation_raw = settings_repo.get(_camera_key(slot, "rotation")) or "0"
    try:
        rotation = int(rotation_raw)
    except ValueError:
        rotation = 0
    if rotation not in (0, 90, 180, 270):
        rotation = 0
    return {"device": device, "resolution": resolution, "rotation": rotation}


@router.get("/api/settings")
def get_settings() -> dict[str, Any]:
    with runtime.lock:
        percent = runtime.state["speed_percent"]
        port = runtime.state["serial_port"]
        baud = runtime.state["serial_baud"]
    camera1 = _read_camera(1)
    camera2 = _read_camera(2)
    return {
        "speed_percent": percent,
        "goal_speed": goal_speed_limit(percent),
        "serial_port": port,
        "serial_baud": baud,
        "camera_device": camera1["device"],
        "camera_resolution": camera1["resolution"],
        "camera_rotation": camera1["rotation"],
        "camera2_device": camera2["device"],
        "camera2_resolution": camera2["resolution"],
        "camera2_rotation": camera2["rotation"],
    }


@router.post("/api/settings/camera")
def update_camera_settings(req: CameraSettingsRequest) -> dict[str, Any]:
    if req.device and not config.CAMERA_DEVICE_RE.fullmatch(req.device):
        raise HTTPException(status_code=400, detail="相机设备格式错误")
    if req.device:
        try:
            from so101.api.routers.camera import _camera_fourccs

            fourccs = _camera_fourccs(req.device)
            if fourccs and all(f in ("Z16", "Y16", "GREY", "BA81") for f in fourccs):
                raise HTTPException(status_code=400, detail="检测到所选设备为纯深度图通道，请选择 RGB 彩色相机节点")
        except HTTPException:
            raise
        except Exception:
            pass
    if not re.fullmatch(r"\d{3,4}x\d{3,4}", req.resolution):
        raise HTTPException(status_code=400, detail="分辨率格式错误")
    if req.rotation not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="旋转角度仅支持 0/90/180/270")
    try:
        settings_repo.set(_camera_key(req.slot, "device"), req.device)
        settings_repo.set(_camera_key(req.slot, "resolution"), req.resolution)
        settings_repo.set(_camera_key(req.slot, "rotation"), str(req.rotation))
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存相机配置失败: {exc}") from exc
    return {
        "ok": True,
        "slot": req.slot,
        "device": req.device,
        "resolution": req.resolution,
        "rotation": req.rotation,
    }


def _read_live_hw_limits() -> dict[int, tuple[int, int]]:
    from so101.motion.trajectory import get_hardware_joint_limits, set_hardware_joint_limits

    limits = get_hardware_joint_limits()
    if limits:
        return limits
    with runtime.lock:
        bus = runtime.state.get("bus")
        ids = list(runtime.state.get("ids") or [])
    if bus is not None and getattr(bus, "is_open", False) and ids:
        try:
            fresh = bus.read_angle_limits(ids)
            if fresh:
                set_hardware_joint_limits(fresh)
                return get_hardware_joint_limits()
        except Exception:
            pass
    return {}


@router.get("/api/settings/arm-view")
def get_arm_view_calibration() -> dict[str, Any]:
    """读取机械臂关节零位与方向姿态校准（供正逆解与 3D 显示共享）；缺失或损坏时返回 null。"""
    raw = settings_repo.get(ARM_VIEW_CALIBRATION_KEY)
    hw_limits = _read_live_hw_limits()
    if not raw:
        est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, None)
        return {"ok": True, "configured": False, "calibration": None, "eeprom_alignment": est}
    try:
        calibration = ArmViewCalibrationRequest.model_validate_json(raw)
    except ValidationError:
        logger.warning("存储的三维姿态标定数据无效，已忽略")
        est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, None)
        return {"ok": True, "configured": False, "calibration": None, "eeprom_alignment": est}
    dumped = calibration.model_dump()
    est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, dumped.get("joints"))
    return {"ok": True, "configured": True, "calibration": dumped, "eeprom_alignment": est}


def _arm_joints_equal(prev_joints: Any, next_joints: Any) -> bool:
    """判断 J1~J5 运动学零位与方向是否实质变化（仅 J1~J5 变化才需要联动重标末端与手眼）。"""
    if not isinstance(prev_joints, dict) or not isinstance(next_joints, dict):
        return False
    for sid in ("1", "2", "3", "4", "5"):
        a = prev_joints.get(sid)
        b = next_joints.get(sid)
        if not isinstance(a, dict) or not isinstance(b, dict):
            return False
        if int(a.get("sign", 1)) != int(b.get("sign", 1)):
            return False
        if abs(float(a.get("offset_deg", 0.0)) - float(b.get("offset_deg", 0.0))) > 1e-4:
            return False
    return True


@router.post("/api/settings/arm-view")
def update_arm_view_calibration(req: ArmViewCalibrationRequest) -> dict[str, Any]:
    payload = req.model_dump()
    prev_data: dict[str, Any] | None = None
    raw_prev = settings_repo.get(ARM_VIEW_CALIBRATION_KEY)
    if raw_prev:
        try:
            prev_data = ArmViewCalibrationRequest.model_validate_json(raw_prev).model_dump()
        except ValidationError:
            prev_data = None

    joints_changed = prev_data is None or not _arm_joints_equal(prev_data.get("joints"), payload.get("joints"))
    prev_updated_at = prev_data.get("updated_at") if isinstance(prev_data, dict) else None
    if joints_changed or not prev_updated_at:
        payload["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    else:
        # J1~J5 零位与方向未改动（误点保存或仅调整 3D 夹爪预览），保留原时间戳避免误把已完成的末端/手眼标定标为「需重标」
        payload["updated_at"] = prev_updated_at

    try:
        settings_repo.set(ARM_VIEW_CALIBRATION_KEY, json.dumps(payload, ensure_ascii=False))
        kinematics.refresh_arm_calib()
        if joints_changed:
            from so101.services.calibration_service import sync_calibrations_after_posture_change

            sync_calibrations_after_posture_change(
                prev_data.get("joints") if isinstance(prev_data, dict) else None,
                payload.get("joints"),
            )
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存姿态标定失败: {exc}") from exc
    est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(_read_live_hw_limits(), payload.get("joints"))
    return {"ok": True, "configured": True, "joints_changed": joints_changed, "calibration": payload, "eeprom_alignment": est}


@router.post("/api/settings/arm-view/auto-align-eeprom")
def auto_align_arm_view_from_eeprom() -> dict[str, Any]:
    """根据当前连接舵机的硬件 EEPROM 机械限位中点，自动对齐 J2/J3/J4 零位偏置并保存。"""
    hw_limits = _read_live_hw_limits()
    prev_data: dict[str, Any] | None = None
    raw_prev = settings_repo.get(ARM_VIEW_CALIBRATION_KEY)
    if raw_prev:
        try:
            prev_data = ArmViewCalibrationRequest.model_validate_json(raw_prev).model_dump()
        except ValidationError:
            prev_data = None

    cur_joints: dict[str, dict[str, Any]] = {}
    for sid in range(1, 6):
        k = str(sid)
        ent = (prev_data or {}).get("joints", {}).get(k) if isinstance(prev_data, dict) else None
        cur_joints[k] = {
            "sign": -1 if isinstance(ent, dict) and ent.get("sign") == -1 else 1,
            "offset_deg": float(ent.get("offset_deg", 0.0)) if isinstance(ent, dict) else 0.0,
        }

    est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, cur_joints)
    if not est.get("available"):
        raise HTTPException(status_code=400, detail=str(est.get("reason") or "未读取到有效硬件 EEPROM 限位"))

    rec_offsets = est.get("recommended_offsets") or {}
    next_joints = {k: dict(v) for k, v in cur_joints.items()}
    for sid in ("2", "3", "4"):
        if sid in rec_offsets:
            next_joints[sid]["offset_deg"] = float(rec_offsets[sid])

    prev_gripper = (prev_data or {}).get("gripper") if isinstance(prev_data, dict) else None
    gripper_payload = (
        dict(prev_gripper)
        if isinstance(prev_gripper, dict)
        else {"closed_tick": 1450, "open_tick": 2850, "closed_deg": -10.0, "open_deg": 100.0}
    )

    req_model = ArmViewCalibrationRequest(joints=next_joints, gripper=gripper_payload)
    payload = req_model.model_dump()
    joints_changed = prev_data is None or not _arm_joints_equal(prev_data.get("joints"), payload.get("joints"))
    prev_updated_at = prev_data.get("updated_at") if isinstance(prev_data, dict) else None
    payload["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S") if (joints_changed or not prev_updated_at) else prev_updated_at

    try:
        settings_repo.set(ARM_VIEW_CALIBRATION_KEY, json.dumps(payload, ensure_ascii=False))
        kinematics.refresh_arm_calib()
        if joints_changed:
            from so101.services.calibration_service import sync_calibrations_after_posture_change

            sync_calibrations_after_posture_change(
                prev_data.get("joints") if isinstance(prev_data, dict) else None,
                payload.get("joints"),
            )
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"自动对齐姿态校准失败: {exc}") from exc

    new_est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, payload.get("joints"))
    logger.info(
        "已按舵机硬件 EEPROM 限位自动对齐 J2/J3/J4 零位: J2=%+.1f° J3=%+.1f° J4=%+.1f° (limits=%s)",
        float(next_joints["2"]["offset_deg"]),
        float(next_joints["3"]["offset_deg"]),
        float(next_joints["4"]["offset_deg"]),
        est.get("hw_limits"),
    )
    return {
        "ok": True,
        "configured": True,
        "joints_changed": joints_changed,
        "calibration": payload,
        "eeprom_alignment": new_est,
        "applied_offsets": rec_offsets,
    }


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
            detail="只支持外部串口 /dev/ttyUSB*、/dev/ttyACM* 或 /dev/serial/by-id/*",
        )
    with runtime.lock:
        runtime.state["serial_port"] = req.port
        runtime.state["serial_baud"] = req.baud
    try:
        runtime.save_persisted_settings()
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存串口配置失败: {exc}") from exc
    return {"ok": True, "serial_port": req.port, "serial_baud": req.baud}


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
                if hasattr(bus, "lock_in_place"):
                    bus.lock_in_place(sid)
                else:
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
            if hasattr(bus, "lock_in_place"):
                bus.lock_in_place(sid)
            else:
                bus.set_torque(sid, True)
        except Exception:
            pass
    with runtime.lock:
        runtime.state["vertical_teach_mode"] = False

    from so101.motion.trajectory import clamp_joint_tick_to_limits

    t4_target = clamp_joint_tick_to_limits(4, kinematics.compute_vertical_wrist_tick(t2, t3))
    t5_target = clamp_joint_tick_to_limits(5, kinematics.joint_deg_to_tick(5, 0.0))
    bus.sync_set_goals({4: t4_target, 5: t5_target})
    return {
        "ok": True,
        "t2": t2,
        "t3": t3,
        "t4_target": t4_target,
        "t5_target": t5_target,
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
        settings_repo.set("llm_api_key", encrypt_secret(req.api_key.strip()))
    return config.read_llm_config()


@router.delete("/api/llm/config")
def reset_llm_config() -> dict[str, Any]:
    for key in config.LLM_SETTING_KEYS.values():
        settings_repo.delete(key)
    return config.read_llm_config()


@router.get("/api/llm/profiles")
def list_llm_profiles() -> dict[str, Any]:
    return llm_profiles.list_profiles()


@router.post("/api/llm/profiles")
def create_llm_profile(req: LlmProfileRequest) -> dict[str, Any]:
    return llm_profiles.create_profile(
        name=req.name,
        provider=req.provider,
        model=req.model,
        base_url=req.base_url,
        api_key=req.api_key,
        temperature=req.temperature,
        max_tokens=req.max_tokens,
        system_prompt=req.system_prompt,
        activate=req.activate,
    )


@router.put("/api/llm/profiles/{profile_id}")
def update_llm_profile(profile_id: str, req: LlmProfileRequest) -> dict[str, Any]:
    res = llm_profiles.update_profile(
        profile_id,
        name=req.name,
        provider=req.provider,
        model=req.model,
        base_url=req.base_url,
        api_key=req.api_key,
        temperature=req.temperature,
        max_tokens=req.max_tokens,
        system_prompt=req.system_prompt,
        activate=req.activate,
    )
    if res is None:
        raise HTTPException(status_code=404, detail="未找到对应的大模型配置")
    return res


@router.post("/api/llm/profiles/{profile_id}/activate")
def activate_llm_profile(profile_id: str) -> dict[str, Any]:
    res = llm_profiles.activate_profile(profile_id)
    if res is None:
        raise HTTPException(status_code=404, detail="未找到对应的大模型配置")
    return res


@router.post("/api/llm/profiles/{profile_id}/duplicate")
def duplicate_llm_profile(profile_id: str) -> dict[str, Any]:
    res = llm_profiles.duplicate_profile(profile_id)
    if res is None:
        raise HTTPException(status_code=404, detail="未找到对应的大模型配置")
    return res


@router.delete("/api/llm/profiles/{profile_id}")
def delete_llm_profile(profile_id: str) -> dict[str, Any]:
    res = llm_profiles.delete_profile(profile_id)
    if res is None:
        raise HTTPException(status_code=404, detail="未找到对应的大模型配置")
    return res


def _resolve_llm_credentials(
    *,
    base_url: str,
    api_key: str,
    model: str = "",
    profile_id: str = "",
) -> tuple[str, str, str]:
    saved = llm_profiles.get_profile_secret(profile_id.strip()) if profile_id.strip() else None
    resolved_base = base_url.strip() or (str(saved.get("base_url") or "") if saved else "")
    resolved_key = api_key.strip() or (str(saved.get("api_key") or "") if saved else "")
    resolved_model = model.strip() or (str(saved.get("model") or "") if saved else "")
    if not resolved_key and not profile_id.strip():
        # 未指定 profile_id 时可回退到当前已保存的全局 llm_api_key
        resolved_key = decrypt_secret(settings_repo.get("llm_api_key") or "")
    if not resolved_base:
        resolved_base = (settings_repo.get("llm_base_url") or config.LLM_DEFAULTS["base_url"]).strip()
    return resolved_base, resolved_key, resolved_model


@router.post("/api/llm/models")
def fetch_llm_models(req: LlmModelsRequest) -> dict[str, Any]:
    base_url, api_key, _ = _resolve_llm_credentials(
        base_url=req.base_url,
        api_key=req.api_key,
        profile_id=req.profile_id,
    )
    try:
        return fetch_available_models(base_url, api_key)
    except Exception as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc


@router.post("/api/llm/test")
def test_llm_connection(req: LlmTestRequest) -> dict[str, Any]:
    base_url, api_key, model = _resolve_llm_credentials(
        base_url=req.base_url,
        api_key=req.api_key,
        model=req.model,
        profile_id=req.profile_id,
    )
    if not model:
        raise HTTPException(status_code=400, detail="请先填写或选择模型名称")
    return test_vlm_connectivity(
        base_url=base_url,
        api_key=api_key,
        model=model,
        check_vision=req.check_vision,
    )


@router.get("/api/settings/storage")
def get_cloud_storage_settings() -> dict[str, Any]:
    return {"ok": True, "storage": public_storage_config()}


@router.post("/api/settings/storage")
def update_cloud_storage_settings(req: CloudStorageSettingsRequest) -> dict[str, Any]:
    cfg = save_storage_config(req.model_dump(exclude={"configure_cors"}))
    invalidate_storage_client()
    cors_res: dict[str, Any] | None = None
    if req.configure_cors:
        client = get_object_storage(cfg)
        if client is not None:
            cors_res = client.ensure_cors_for_browser()
    return {"ok": True, "storage": public_storage_config(cfg), "cors": cors_res}


@router.post("/api/settings/storage/test")
def test_cloud_storage_settings(req: CloudStorageSettingsRequest | None = None) -> dict[str, Any]:
    merged = load_storage_config()
    if req is not None:
        patch = req.model_dump(exclude={"configure_cors"})
        for k, v in patch.items():
            if k == "access_key_secret":
                if v is not None:
                    s = str(v).strip()
                    if s and "*" not in s:
                        merged[k] = s
            elif v is not None:
                merged[k] = v
    if not (merged.get("endpoint") and merged.get("bucket") and merged.get("access_key_id") and merged.get("access_key_secret")):
        return {
            "ok": False,
            "error": "请先完整填写 Endpoint、Bucket、AccessKey ID 与 AccessKey Secret",
        }
    return S3ObjectStorage(merged).test_connection()
