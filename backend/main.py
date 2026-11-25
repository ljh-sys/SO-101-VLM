"""FastAPI backend for the SO-101 servo control console."""
from __future__ import annotations

import asyncio
import fcntl
import glob
import contextlib
import json
import logging
import os
import re
import shutil
import struct
import threading
import time
from pathlib import Path
from typing import Any, AsyncIterator

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

import teach
import agent
import kinematics
from servo_bus import POSITION_CENTER, ServoBus, ServoError, goal_speed_limit

BACKEND_DIR = Path(__file__).resolve().parent
ROOT = BACKEND_DIR.parent
FRONTEND_DIST = ROOT / "frontend" / "dist"
SETTINGS_PATH = BACKEND_DIR / "settings.json"

CAMERA_DEVICE_RE = re.compile(r"^/dev/video\d+$")
SERIAL_PORT_RE = re.compile(r"^/dev/(?:ttyUSB|ttyACM)\d+$")
CAMERA_GST = shutil.which("gst-launch-1.0")
_camera_lock = asyncio.Lock()
_camera_proc: asyncio.subprocess.Process | None = None

# 兼容迁移：若根目录存有旧 settings.json，自动移入 backend/
_OLD_SETTINGS_PATH = ROOT / "settings.json"
if _OLD_SETTINGS_PATH.is_file() and not SETTINGS_PATH.is_file():
    try:
        _OLD_SETTINGS_PATH.replace(SETTINGS_PATH)
    except OSError:
        pass

logger = logging.getLogger(__name__)


DEFAULT_SERIAL_PORT = "/dev/ttyUSB0"
DEFAULT_SERIAL_BAUD = 1_000_000

LLM_DEFAULTS: dict[str, Any] = {
    "provider": "anthropic",
    "model": "claude-sonnet-5-5",
    "base_url": "https://api.anthropic.com",
    "temperature": 0.7,
    "max_tokens": 4096,
    "system_prompt": "你是一个机械臂控制助手,负责理解用户指令并生成动作序列。",
    "enabled": True,
}

LLM_SETTING_KEYS = {
    "provider": "llm_provider",
    "model": "llm_model",
    "base_url": "llm_base_url",
    "api_key": "llm_api_key",
    "temperature": "llm_temperature",
    "max_tokens": "llm_max_tokens",
    "system_prompt": "llm_system_prompt",
    "enabled": "llm_enabled",
}


def _migrate_legacy_settings() -> None:
    if not SETTINGS_PATH.is_file():
        return
    try:
        data = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise TypeError("settings.json 顶层不是对象")
        if teach.get_setting("speed_percent") is None and "speed_percent" in data:
            percent = int(data["speed_percent"])
            if 1 <= percent <= 100:
                teach.set_setting("speed_percent", str(percent))
        if teach.get_setting("serial_port") is None:
            port = data.get("serial_port")
            if isinstance(port, str) and SERIAL_PORT_RE.fullmatch(port):
                teach.set_setting("serial_port", port)
        if teach.get_setting("serial_baud") is None:
            baud = int(data.get("serial_baud", DEFAULT_SERIAL_BAUD))
            if baud > 0:
                teach.set_setting("serial_baud", str(baud))
    except (OSError, ValueError, TypeError) as exc:
        logger.warning("迁移旧配置文件失败: %s", exc)
        return
    try:
        SETTINGS_PATH.replace(SETTINGS_PATH.with_name(SETTINGS_PATH.name + ".migrated"))
    except OSError as exc:
        logger.warning("旧配置文件重命名失败: %s", exc)


def _load_settings() -> dict[str, Any]:
    settings: dict[str, Any] = {
        "speed_percent": 100,
        "serial_port": DEFAULT_SERIAL_PORT,
        "serial_baud": DEFAULT_SERIAL_BAUD,
    }
    percent_raw = teach.get_setting("speed_percent")
    if percent_raw is not None:
        try:
            percent = int(percent_raw)
            if 1 <= percent <= 100:
                settings["speed_percent"] = percent
            else:
                logger.warning("SQLite speed_percent=%s 超出 1-100,使用 100", percent)
        except ValueError:
            logger.warning("SQLite speed_percent 非法: %s", percent_raw)

    port = teach.get_setting("serial_port")
    if port and SERIAL_PORT_RE.fullmatch(port):
        settings["serial_port"] = port
    elif port:
        logger.warning("SQLite serial_port 非法: %s", port)

    baud_raw = teach.get_setting("serial_baud")
    if baud_raw is not None:
        try:
            baud = int(baud_raw)
            if baud > 0:
                settings["serial_baud"] = baud
            else:
                logger.warning("SQLite serial_baud=%s 非法,使用 %s", baud, DEFAULT_SERIAL_BAUD)
        except ValueError:
            logger.warning("SQLite serial_baud 非法: %s", baud_raw)
    return settings


_migrate_legacy_settings()
_SETTINGS = _load_settings()


def _save_settings(speed_percent: int | None = None) -> None:
    with _lock:
        speed = speed_percent if speed_percent is not None else int(_state["speed_percent"])
        port = str(_state["serial_port"])
        baud = int(_state["serial_baud"])
    teach.set_setting("speed_percent", str(speed))
    teach.set_setting("serial_port", port)
    teach.set_setting("serial_baud", str(baud))


def _read_llm_config() -> dict[str, Any]:
    def read(name: str) -> str | None:
        return teach.get_setting(LLM_SETTING_KEYS[name])

    provider = read("provider") or LLM_DEFAULTS["provider"]
    model = read("model") or LLM_DEFAULTS["model"]
    base_url = read("base_url") or LLM_DEFAULTS["base_url"]
    system_prompt = read("system_prompt")
    if system_prompt is None:
        system_prompt = LLM_DEFAULTS["system_prompt"]

    try:
        temperature = float(read("temperature") or LLM_DEFAULTS["temperature"])
    except ValueError:
        temperature = float(LLM_DEFAULTS["temperature"])
    temperature = min(2.0, max(0.0, temperature))

    try:
        max_tokens = int(read("max_tokens") or LLM_DEFAULTS["max_tokens"])
    except ValueError:
        max_tokens = int(LLM_DEFAULTS["max_tokens"])
    if max_tokens <= 0:
        max_tokens = int(LLM_DEFAULTS["max_tokens"])

    enabled_raw = read("enabled")
    enabled = LLM_DEFAULTS["enabled"] if enabled_raw is None else enabled_raw == "1"

    return {
        "provider": provider,
        "model": model,
        "base_url": base_url,
        "temperature": temperature,
        "max_tokens": max_tokens,
        "system_prompt": system_prompt,
        "enabled": enabled,
        "api_key_set": bool(read("api_key")),
        "stored": read("provider") is not None,
    }


app = FastAPI(title="SO-101 Servo Console")
app.mount(
    "/assets",
    StaticFiles(directory=FRONTEND_DIST / "assets", check_dir=False),
    name="assets",
)

_state: dict[str, Any] = {
    "bus": None,
    "port": None,
    "baud": None,
    "ids": [],
    "servos": {},
    "teach_mode": False,
    "speed_percent": _SETTINGS["speed_percent"],
    "serial_port": _SETTINGS["serial_port"],
    "serial_baud": _SETTINGS["serial_baud"],
}
_lock = threading.RLock()
_poll_thread: threading.Thread | None = None
_poll_stop = threading.Event()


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
    cruise_height_z: float = Field(..., ge=-50.0, le=350.0)
    grasp_height_z: float = Field(..., ge=-50.0, le=350.0)
    step_size_mm: float = Field(20.0, ge=5.0, le=60.0)


class HeightCaptureRequest(BaseModel):
    target: str = Field(..., pattern="^(cruise|grasp)$")


class VerticalModeRequest(BaseModel):
    enable: bool


def _poll_loop() -> None:
    while not _poll_stop.is_set():
        bus: ServoBus | None = _state["bus"]
        ids: list[int] = _state["ids"]
        if bus is None or not bus.is_open:
            _poll_stop.wait(0.5)
            continue
        try:
            snapshot: dict[str, Any] = {}
            for sid in ids:
                reading = bus.read_status(sid)
                snapshot[str(sid)] = {
                    "position": reading.position,
                    "goal": reading.goal,
                    "temperature": reading.temperature,
                    "voltage": reading.voltage,
                    "speed": reading.speed,
                    "torque": reading.torque,
                    "moving": reading.moving,
                    "error": reading.error,
                }
        except Exception:
            logger.exception("状态轮询异常,已跳过本轮")
            _poll_stop.wait(0.5)
            continue
        with _lock:
            _state["servos"] = snapshot
        _poll_stop.wait(0.03)


def _start_polling() -> None:
    global _poll_thread
    _poll_stop.clear()
    if _poll_thread is None or not _poll_thread.is_alive():
        _poll_thread = threading.Thread(target=_poll_loop, daemon=True)
        _poll_thread.start()


def _stop_polling() -> None:
    _poll_stop.set()
    global _poll_thread
    if _poll_thread is not None:
        _poll_thread.join(timeout=2)
        _poll_thread = None


def _bus() -> ServoBus:
    bus: ServoBus | None = _state["bus"]
    if bus is None or not bus.is_open:
        raise HTTPException(status_code=409, detail="串口未连接")
    return bus


def _close_serial() -> None:
    _stop_polling()
    with _lock:
        bus: ServoBus | None = _state["bus"]
        _state.update({"bus": None, "port": None, "baud": None, "ids": [], "servos": {}})
    if bus is not None:
        with contextlib.suppress(Exception):
            bus.close()


def _open_serial(port: str, baud: int) -> list[int]:
    with _lock:
        old_bus: ServoBus | None = _state["bus"]
        speed_percent = _state["speed_percent"]
    if old_bus is not None and old_bus.is_open:
        with contextlib.suppress(Exception):
            old_bus.close()
    bus = ServoBus(port, baud)
    try:
        found = bus.scan(1, 20)
        bus.sync_set_goal_speed(found, goal_speed_limit(speed_percent))
    except Exception:
        with contextlib.suppress(Exception):
            bus.close()
        raise
    with _lock:
        _state.update({"bus": bus, "port": port, "baud": baud, "ids": found, "servos": {}})
    _start_polling()
    return found


app.include_router(
    teach.create_router(
        _bus,
        lambda: list(_state["ids"]),
        lambda: bool(_state["teach_mode"]),
        lambda: dict(_state["servos"]),
    )
)
app.include_router(
    agent.create_router(
        _bus,
        lambda: list(_state["ids"]),
        lambda: dict(_state["servos"]),
    )
)


def _spa_index() -> FileResponse:
    index = FRONTEND_DIST / "index.html"
    if not index.is_file():
        raise HTTPException(status_code=503, detail="前端未构建,请在 frontend 执行 npm run build")
    return FileResponse(index)


@app.get("/")
def index() -> FileResponse:
    return _spa_index()


@app.get("/teach")
def teach_page() -> FileResponse:
    return _spa_index()


@app.get("/favicon.svg")
def favicon() -> FileResponse:
    svg = FRONTEND_DIST / "favicon.svg"
    if svg.is_file():
        return FileResponse(svg, media_type="image/svg+xml")
    raise HTTPException(status_code=404)


@app.get("/settings")
def settings_page() -> FileResponse:
    return _spa_index()


@app.get("/camera")
def camera_page() -> FileResponse:
    return _spa_index()


@app.get("/agent")
def agent_page() -> FileResponse:
    return _spa_index()


@app.get("/api/settings")
def get_settings() -> dict[str, Any]:
    with _lock:
        percent = _state["speed_percent"]
        port = _state["serial_port"]
        baud = _state["serial_baud"]
    camera_device = teach.get_setting("camera_device") or ""
    camera_resolution = teach.get_setting("camera_resolution") or "640x480"
    camera_rotation_raw = teach.get_setting("camera_rotation") or "0"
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


@app.post("/api/settings/camera")
def update_camera_settings(req: CameraSettingsRequest) -> dict[str, Any]:
    if req.device and not CAMERA_DEVICE_RE.fullmatch(req.device):
        raise HTTPException(status_code=400, detail="相机设备格式错误")
    if not re.fullmatch(r"\d{3,4}x\d{3,4}", req.resolution):
        raise HTTPException(status_code=400, detail="分辨率格式错误")
    if req.rotation not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="旋转角度仅支持 0/90/180/270")
    try:
        teach.set_setting("camera_device", req.device)
        teach.set_setting("camera_resolution", req.resolution)
        teach.set_setting("camera_rotation", str(req.rotation))
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存相机配置失败: {exc}") from exc
    return {
        "ok": True,
        "camera_device": req.device,
        "camera_resolution": req.resolution,
        "camera_rotation": req.rotation,
    }


@app.post("/api/settings")
def update_settings(req: SpeedSettingsRequest) -> dict[str, Any]:
    _save_settings(req.speed_percent)
    with _lock:
        _state["speed_percent"] = req.speed_percent
        bus: ServoBus | None = _state["bus"]
    if bus is not None and bus.is_open:
        with _lock:
            ids = list(_state["ids"])
        bus.sync_set_goal_speed(ids, goal_speed_limit(req.speed_percent))
    return {
        "ok": True,
        "speed_percent": req.speed_percent,
        "goal_speed": goal_speed_limit(req.speed_percent),
        "serial_port": _state["serial_port"],
        "serial_baud": _state["serial_baud"],
    }


@app.post("/api/settings/serial")
def update_serial_settings(req: SerialSettingsRequest) -> dict[str, Any]:
    if not SERIAL_PORT_RE.fullmatch(req.port):
        raise HTTPException(
            status_code=400,
            detail="只支持外部串口 /dev/ttyUSB* 或 /dev/ttyACM*",
        )
    with _lock:
        _state["serial_port"] = req.port
        _state["serial_baud"] = req.baud
    try:
        _save_settings()
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"保存串口配置失败: {exc}") from exc
    return {"ok": True, "serial_port": req.port, "serial_baud": req.baud}


@app.get("/api/settings/heights")
def get_height_settings() -> dict[str, Any]:
    cruise_raw = teach.get_setting("cruise_height_z")
    grasp_raw = teach.get_setting("grasp_height_z")
    step_raw = teach.get_setting("step_size_mm")

    cruise_z = float(cruise_raw) if cruise_raw is not None else 65.0
    grasp_z = float(grasp_raw) if grasp_raw is not None else 5.0
    step_size = float(step_raw) if step_raw is not None else 20.0

    with _lock:
        servos = dict(_state["servos"])
    ticks: dict[int, int] = {}
    for sid_str, s in servos.items():
        if s.get("position") is not None:
            ticks[int(sid_str)] = s["position"]
    current_xyz = kinematics.estimate_cartesian_position(ticks) if ticks else (0.0, 0.0, 0.0)

    return {
        "ok": True,
        "cruise_height_z": cruise_z,
        "grasp_height_z": grasp_z,
        "step_size_mm": step_size,
        "current_z": current_xyz[2],
        "current_xyz": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
    }


@app.post("/api/settings/heights")
def save_height_settings(req: HeightsSettingsRequest) -> dict[str, Any]:
    teach.set_setting("cruise_height_z", str(req.cruise_height_z))
    teach.set_setting("grasp_height_z", str(req.grasp_height_z))
    teach.set_setting("step_size_mm", str(req.step_size_mm))
    return {
        "ok": True,
        "cruise_height_z": req.cruise_height_z,
        "grasp_height_z": req.grasp_height_z,
        "step_size_mm": req.step_size_mm,
    }


@app.post("/api/settings/heights/capture")
def capture_height_setting(req: HeightCaptureRequest) -> dict[str, Any]:
    with _lock:
        servos = dict(_state["servos"])
    ticks: dict[int, int] = {}
    for sid_str, s in servos.items():
        if s.get("position") is not None:
            ticks[int(sid_str)] = s["position"]
    if not ticks:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，无法捕获高度")

    current_xyz = kinematics.estimate_cartesian_position(ticks)
    curr_z = current_xyz[2]

    if req.target == "cruise":
        teach.set_setting("cruise_height_z", str(curr_z))
    else:
        teach.set_setting("grasp_height_z", str(curr_z))

    cruise_raw = teach.get_setting("cruise_height_z")
    grasp_raw = teach.get_setting("grasp_height_z")
    step_raw = teach.get_setting("step_size_mm")

    return {
        "ok": True,
        "captured_target": req.target,
        "captured_z": curr_z,
        "cruise_height_z": float(cruise_raw) if cruise_raw is not None else 65.0,
        "grasp_height_z": float(grasp_raw) if grasp_raw is not None else 5.0,
        "step_size_mm": float(step_raw) if step_raw is not None else 20.0,
    }


@app.get("/api/settings/vertical/samples")
def get_vertical_teach_samples() -> dict[str, Any]:
    samples = teach.get_vertical_samples()
    calib = teach.get_vertical_calib()
    with _lock:
        servos = dict(_state["servos"])
        is_mode = bool(_state.get("vertical_teach_mode", False))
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


@app.post("/api/settings/vertical/mode")
def set_vertical_teach_mode(req: VerticalModeRequest) -> dict[str, Any]:
    bus = _bus()
    with _lock:
        _state["vertical_teach_mode"] = req.enable
        ids = list(_state["ids"])
    target_ids = [sid for sid in [2, 3, 4, 5] if sid in ids]
    for sid in target_ids:
        try:
            bus.set_torque(sid, not req.enable)
        except Exception:
            pass
    return {"ok": True, "teach_mode": req.enable}


@app.post("/api/settings/vertical/capture")
def capture_vertical_teach_sample() -> dict[str, Any]:
    with _lock:
        servos = dict(_state["servos"])
    t2 = servos.get("2", {}).get("position")
    t3 = servos.get("3", {}).get("position")
    t4 = servos.get("4", {}).get("position")
    t5 = servos.get("5", {}).get("position", 2048)

    if t2 is None or t3 is None or t4 is None:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认连接正常")

    sample = teach.add_vertical_sample(t2, t3, t4, t5)
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@app.delete("/api/settings/vertical/samples/{sample_id}")
def delete_vertical_teach_sample(sample_id: int) -> dict[str, Any]:
    teach.delete_vertical_sample(sample_id)
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@app.delete("/api/settings/vertical/samples")
def clear_vertical_teach_samples() -> dict[str, Any]:
    teach.clear_vertical_samples()
    kinematics.refresh_vertical_calib()
    return get_vertical_teach_samples()


@app.post("/api/settings/vertical/fit")
def fit_vertical_teach_model() -> dict[str, Any]:
    samples = teach.get_vertical_samples()
    if len(samples) < 3:
        raise HTTPException(status_code=400, detail="至少需要采集 3 个不同姿势点才能进行回归拟合学习")
    pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
    a, b, c, mae = teach.fit_vertical_model(pts)
    teach.save_vertical_calib(a, b, c, mae)
    kinematics.refresh_vertical_calib()
    bus = _bus()
    with _lock:
        _state["vertical_teach_mode"] = False
        ids = list(_state["ids"])
    for sid in [2, 3, 4, 5]:
        if sid in ids:
            try:
                bus.set_torque(sid, True)
            except Exception:
                pass
    return get_vertical_teach_samples()


@app.post("/api/settings/vertical/test")
def test_vertical_teach_compensation() -> dict[str, Any]:
    bus = _bus()
    with _lock:
        servos = dict(_state["servos"])
    t2 = servos.get("2", {}).get("position")
    t3 = servos.get("3", {}).get("position")
    if t2 is None or t3 is None:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置")

    for sid in [2, 3, 4, 5]:
        try:
            bus.set_torque(sid, True)
        except Exception:
            pass
    with _lock:
        _state["vertical_teach_mode"] = False

    t4_target = kinematics.compute_vertical_wrist_tick(t2, t3)
    target_pos = {4: t4_target, 5: 2048}
    bus.sync_set_goals(target_pos)
    return {
        "ok": True,
        "t2": t2,
        "t3": t3,
        "t4_target": t4_target,
        "t5_target": 2048,
    }


@app.get("/api/llm/config")
def get_llm_config() -> dict[str, Any]:
    return _read_llm_config()


@app.post("/api/llm/config")
def update_llm_config(req: LlmConfigRequest) -> dict[str, Any]:
    teach.set_setting("llm_provider", req.provider.strip())
    teach.set_setting("llm_model", req.model.strip())
    teach.set_setting("llm_base_url", req.base_url.strip())
    teach.set_setting("llm_temperature", str(req.temperature))
    teach.set_setting("llm_max_tokens", str(req.max_tokens))
    teach.set_setting("llm_system_prompt", req.system_prompt)
    teach.set_setting("llm_enabled", "1" if req.enabled else "0")
    if req.api_key.strip():
        teach.set_setting("llm_api_key", req.api_key.strip())
    return _read_llm_config()


@app.delete("/api/llm/config")
def reset_llm_config() -> dict[str, Any]:
    for key in LLM_SETTING_KEYS.values():
        teach.delete_setting(key)
    return _read_llm_config()


@app.get("/api/ports")
def list_ports() -> dict[str, Any]:
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return {"ports": ports}


VIDIOC_QUERYCAP = 0x80685600
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000


def _camera_device_name(path: str) -> str:
    try:
        return Path(f"/sys/class/video4linux/{Path(path).name}/name").read_text(
            encoding="utf-8"
        ).strip()
    except OSError:
        return ""


def _camera_capture_capable(path: str) -> bool:
    """排除 UVC 的 metadata 节点(如 /dev/video1),只保留可采集视频的设备。"""
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return False
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, VIDIOC_QUERYCAP, buf, True)
        capabilities = struct.unpack_from("<I", buf, 84)[0]
        device_caps = struct.unpack_from("<I", buf, 88)[0]
        effective = device_caps if capabilities & V4L2_CAP_DEVICE_CAPS else capabilities
        return bool(effective & V4L2_CAP_VIDEO_CAPTURE)
    except OSError:
        return True
    finally:
        os.close(fd)


def _check_camera_device(device: str) -> str:
    if not CAMERA_DEVICE_RE.fullmatch(device) or not Path(device).exists():
        raise HTTPException(status_code=404, detail=f"相机设备不存在: {device}")
    return device


def _camera_pipeline(
    device: str,
    width: int,
    height: int,
    fps: int,
    rotate: int,
) -> list[str]:
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer(gst-launch-1.0)")
    if rotate not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="rotate 仅支持 0/90/180/270")
    out_width, out_height = (height, width) if rotate in (90, 270) else (width, height)
    direction = {90: "1", 180: "2", 270: "3"}.get(rotate)
    cmd = [CAMERA_GST, "-q", "v4l2src", f"device={device}", "!", "videoconvert"]
    if direction is not None:
        cmd += ["!", "videoflip", f"video-direction={direction}"]
    cmd += [
        "!",
        "videoscale",
        "!",
        "videorate",
        "!",
        f"video/x-raw,width={out_width},height={out_height},framerate={fps}/1",
        "!",
        "jpegenc",
        "quality=85",
        "!",
        "multipartmux",
        "boundary=frame",
        "!",
        "fdsink",
        "fd=1",
    ]
    return cmd


@app.get("/api/camera/devices")
def camera_devices() -> dict[str, Any]:
    paths = sorted(
        glob.glob("/dev/video*"),
        key=lambda path: int(Path(path).name[5:]) if Path(path).name[5:].isdigit() else 0,
    )
    devices = [
        {"device": path, "name": _camera_device_name(path) or path}
        for path in paths
        if _camera_capture_capable(path)
    ]
    return {"devices": devices}


async def _stop_camera_proc(proc: asyncio.subprocess.Process) -> None:
    if proc.returncode is None:
        proc.terminate()
        try:
            await asyncio.wait_for(proc.wait(), timeout=2)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()


@app.get("/api/camera/stream")
async def camera_stream(
    request: Request,
    device: str = Query("/dev/video0"),
    width: int = Query(640, ge=160, le=1920),
    height: int = Query(480, ge=120, le=1080),
    fps: int = Query(30, ge=1, le=60),
    rotate: int = Query(180, ge=0, le=270),
) -> StreamingResponse:
    global _camera_proc
    _check_camera_device(device)
    cmd = _camera_pipeline(device, width, height, fps, rotate)
    async with _camera_lock:
        if _camera_proc is not None:
            await _stop_camera_proc(_camera_proc)
        try:
            proc = await asyncio.create_subprocess_exec(
                *cmd,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL,
            )
        except OSError as exc:
            _camera_proc = None
            raise HTTPException(status_code=503, detail=f"无法启动相机: {exc}") from exc
        _camera_proc = proc

    async def generate() -> AsyncIterator[bytes]:
        nonlocal proc
        assert proc.stdout is not None
        try:
            while True:
                if await request.is_disconnected():
                    break
                chunk = await asyncio.wait_for(proc.stdout.read(65536), timeout=5)
                if not chunk:
                    break
                yield chunk
        except (asyncio.TimeoutError, ConnectionError):
            pass
        finally:
            await _stop_camera_proc(proc)
            if _camera_proc is proc:
                _camera_proc = None

    return StreamingResponse(
        generate(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/api/status")
def status() -> dict[str, Any]:
    with _lock:
        return {
            "connected": _state["bus"] is not None and _state["bus"].is_open,
            "port": _state["port"],
            "baud": _state["baud"],
            "ids": _state["ids"],
            "servos": _state["servos"],
            "teach_mode": _state["teach_mode"],
        }


@app.post("/api/connect")
def connect(req: ConnectRequest) -> dict[str, Any]:
    try:
        found = _open_serial(req.port, req.baud)
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"无法打开串口: {exc}") from exc
    if not found:
        _close_serial()
        raise HTTPException(
            status_code=409,
            detail="串口已打开,但未发现舵机;请检查舵机供电、总线和转接板",
        )
    with _lock:
        _state["serial_port"] = req.port
        _state["serial_baud"] = req.baud
    try:
        _save_settings()
    except Exception as exc:
        logger.warning("保存串口配置失败: %s", exc)
    return {"ok": True, "ids": found}


@app.post("/api/disconnect")
def disconnect() -> dict[str, Any]:
    _close_serial()
    return {"ok": True}


@app.post("/api/scan")
def scan(req: ScanRequest) -> dict[str, Any]:
    bus = _bus()
    found = bus.scan(req.first, req.last)
    with _lock:
        _state["ids"] = found
    return {"found": found}


@app.post("/api/servo/{sid}/goal")
def set_goal(sid: int, req: GoalRequest) -> dict[str, Any]:
    bus = _bus()
    try:
        bus.set_goal(sid, req.position)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    return {"ok": True, "id": sid, "position": req.position}


@app.post("/api/teach_mode")
def set_teach_mode(req: TeachModeRequest) -> dict[str, Any]:
    """Enable teaching mode: release torque so the arm can be moved by hand."""
    bus = _bus()
    ids = list(_state["ids"])
    if not ids:
        raise HTTPException(status_code=409, detail="未发现舵机")
    try:
        if req.enable:
            for sid in ids:
                bus.set_torque(sid, False, ignore_status=True)
        else:
            # 退出示教前先把当前位置写为目标,避免恢复力矩时突然回弹到旧目标
            for sid in ids:
                reading = bus.read_status(sid)
                if reading.error or reading.position is None:
                    bus.set_torque(sid, False, ignore_status=True)
                    continue
                bus.set_goal(sid, reading.position)
                bus.set_torque(sid, True)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    with _lock:
        _state["teach_mode"] = req.enable
    return {"ok": True, "teach_mode": req.enable}


@app.post("/api/servo/{sid}/torque")
def set_torque(sid: int, req: TorqueRequest) -> dict[str, Any]:
    bus = _bus()
    try:
        if req.enable:
            reading = bus.read_status(sid)
            if reading.error:
                status = 502 if "serial I/O error" in reading.error else 409
                raise HTTPException(
                    status_code=status,
                    detail=f"舵机 {sid} 存在故障,请先恢复: {reading.error}",
                )
            if reading.position is None:
                raise HTTPException(status_code=502, detail=f"舵机 {sid} 位置读取失败")
            bus.set_goal(sid, reading.position)
        bus.set_torque(sid, req.enable, ignore_status=not req.enable)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    return {"ok": True, "id": sid, "torque": req.enable}


@app.post("/api/servo/{sid}/recover")
def recover_servo(sid: int) -> dict[str, Any]:
    """释放力矩并清除旧目标,避免保护解除后再次向旧目标驱动。"""
    bus = _bus()
    try:
        bus.set_torque(sid, False, ignore_status=True)
        time.sleep(0.8)
        reading = bus.read_status(sid)
        if reading.position is not None:
            bus.set_goal(sid, reading.position, ignore_status=True)
        bus.set_torque(sid, False, ignore_status=True)
        time.sleep(0.2)
        reading = bus.read_status(sid)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    if reading.error:
        status = 502 if "serial I/O error" in reading.error else 409
        raise HTTPException(
            status_code=status,
            detail=f"舵机 {sid} 故障未解除: {reading.error};请断电重启后重试",
        )
    return {
        "ok": True,
        "id": sid,
        "position": reading.position,
        "torque": reading.torque,
    }


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            with _lock:
                payload = {"type": "state", "servos": _state["servos"]}
            await ws.send_json(payload)
            await asyncio.sleep(0.04)
    except WebSocketDisconnect:
        return
    except Exception:
        return


@app.on_event("startup")
def _startup() -> None:
    with _lock:
        port = _state["serial_port"]
        baud = _state["serial_baud"]
    try:
        found = _open_serial(port, baud)
    except Exception as exc:
        logger.warning("自动连接 %s @ %s 失败: %s", port, baud, exc)
        return
    if not found:
        _close_serial()
        logger.warning("自动连接 %s @ %s 成功打开串口,但未发现舵机", port, baud)
        return
    logger.info("自动连接 %s @ %s 成功,发现舵机: %s", port, baud, found)


@app.on_event("shutdown")
def _shutdown() -> None:
    _stop_polling()
    with _lock:
        if _state["bus"] is not None:
            with contextlib.suppress(Exception):
                _state["bus"].close()
