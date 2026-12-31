"""串口与舵机控制路由。"""
from __future__ import annotations

import asyncio
import contextlib
import glob
import logging
import time
from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect

from so101 import kinematics
from so101.core import config
from so101.agent.state import state as agent_state
from so101.api.schemas import (
    ConnectRequest,
    GoalRequest,
    ScanRequest,
    TeachModeRequest,
    TorqueRequest,
)
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import ServoError

logger = logging.getLogger(__name__)

router = APIRouter(tags=["servo"])


@router.get("/api/ports")
def list_ports() -> dict[str, Any]:
    by_id = sorted(p for p in glob.glob("/dev/serial/by-id/*") if config.SERIAL_PORT_RE.fullmatch(p))
    raw_ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    ports = by_id + raw_ports
    port_details: list[dict[str, str]] = []
    for p in by_id:
        try:
            target = Path(p).resolve().name
        except OSError:
            target = ""
        label = f"{Path(p).name} ({target})" if target else Path(p).name
        port_details.append({"port": p, "label": label, "stable": "true"})
    for p in raw_ports:
        port_details.append({"port": p, "label": p, "stable": "false"})
    return {"ports": ports, "port_details": port_details}


@router.post("/api/diagnose")
def diagnose_serial(req: ConnectRequest) -> dict[str, Any]:
    """只读串口诊断：扫描舵机并强制关闭力矩（Torque_Enable=0），不上电抽动。"""
    if not config.SERIAL_PORT_RE.fullmatch(req.port):
        raise HTTPException(status_code=400, detail="只支持 /dev/ttyUSB*、/dev/ttyACM* 或 /dev/serial/by-id/*")
    try:
        res = runtime.diagnose_readonly(req.port, req.baud)
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"只读诊断失败: {exc}") from exc
    return {"ok": True, **res}


@router.post("/api/emergency-stop")
def emergency_stop() -> dict[str, Any]:
    """全局硬件急停：立即中断智能体与 ACT 策略闭环，并将已连接舵机冻结在当前位置（防卸力砸桌）。"""
    agent_state.request_abort()
    try:
        from so101.policy.runner import policy_runner

        policy_runner.request_stop()
    except Exception:
        pass
    frozen = runtime.freeze_in_place()
    return {
        "ok": True,
        "frozen": frozen,
        "message": "已触发全局急停并冻结当前位置" if frozen else "已下发全局急停信号",
    }


@router.get("/api/status")
def status() -> dict[str, Any]:
    return runtime.status_snapshot()


def _format_serial_open_error(port: str, exc: Exception) -> str:
    """将底层 pyserial / OS 串口异常转为简洁可读的中文提示。"""
    raw = str(exc)
    low = raw.lower()
    if "no such file or directory" in low or "errno 2" in low or isinstance(exc, FileNotFoundError):
        return f"未检测到串口 {port}，请检查 USB 线连接"
    if "permission denied" in low or "errno 13" in low or isinstance(exc, PermissionError):
        return f"无权访问串口 {port}，请检查串口权限 (dialout)"
    if "device or resource busy" in low or "errno 16" in low:
        return f"串口 {port} 正被其他程序占用，请关闭占用进程后重试"
    if "input/output error" in low or "errno 5" in low:
        return f"串口 {port} 通信异常，请重新插拔 USB 线后重试"
    return f"无法打开串口 {port}，请检查连接状态"


@router.post("/api/connect")
def connect(req: ConnectRequest) -> dict[str, Any]:
    try:
        found = runtime.open_serial(req.port, req.baud)
    except Exception as exc:
        logger.warning("打开串口 %s 失败: %s", req.port, exc)
        raise HTTPException(status_code=400, detail=_format_serial_open_error(req.port, exc)) from exc
    if not found:
        runtime.close_serial()
        raise HTTPException(
            status_code=409,
            detail="串口已打开，但未检测到舵机，请检查供电与总线接线",
        )
    with runtime.lock:
        runtime.state["serial_port"] = req.port
        runtime.state["serial_baud"] = req.baud
    try:
        runtime.save_persisted_settings()
    except Exception as exc:
        logger.warning("保存串口配置失败: %s", exc)
    return {"ok": True, "ids": found}


@router.post("/api/disconnect")
def disconnect() -> dict[str, Any]:
    runtime.close_serial()
    return {"ok": True}


@router.post("/api/scan")
def scan(req: ScanRequest) -> dict[str, Any]:
    bus = runtime.bus()
    found = bus.scan(req.first, req.last)
    with runtime.lock:
        runtime.state["ids"] = found
    return {"found": found}


@router.post("/api/servo/{sid}/goal")
def set_goal(sid: int, req: GoalRequest) -> dict[str, Any]:
    bus = runtime.bus()
    try:
        bus.set_goal(sid, req.position)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    return {"ok": True, "id": sid, "position": req.position}


@router.post("/api/teach_mode")
def set_teach_mode(req: TeachModeRequest) -> dict[str, Any]:
    """进入示教模式时释放力矩。"""
    bus = runtime.bus()
    ids = runtime.ids()
    if not ids:
        raise HTTPException(status_code=409, detail="未发现舵机")
    try:
        if req.enable:
            for sid in ids:
                bus.set_torque(sid, False, ignore_status=True)
        else:
            # 退出示教前按原始字节严格就地锁位（含 J5 多圈/负值/非位置模式与 J6 防堵转）：
            # 若任意关节（除 J5）当前真实物理位置已超出旧 EEPROM 限位（如换臂后手掰闭爪至 1151 < 旧限位 1414），
            # 先在断力矩态自动扩宽越界侧 EEPROM 限位再就地锁位，彻底消除上力矩瞬间自动弹开/猛弹
            from so101.hardware.runtime import ensure_servo_eeprom_covers_position

            lock_logs: list[str] = []
            for sid in ids:
                reading = bus.read_status(sid)
                if reading.error or reading.position is None:
                    bus.set_torque(sid, False, ignore_status=True)
                    lock_logs.append(f"J{sid}=ERR({reading.error})")
                    continue
                with contextlib.suppress(Exception):
                    ensure_servo_eeprom_covers_position(bus, sid, int(reading.position))
                if hasattr(bus, "lock_in_place"):
                    info = bus.lock_in_place(sid)
                    lock_logs.append(
                        f"J{sid}=raw:0x{info['raw']:04X}(signed:{info['signed']},mode:{info['mode']},goal:0x{info['goal_raw']:04X})"
                    )
                else:
                    bus.set_goal(sid, int(reading.position))
                    bus.set_torque(sid, True)
            logger.info("退出示教就地锁位: %s", " ".join(lock_logs))
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    with runtime.lock:
        runtime.state["teach_mode"] = req.enable
    return {"ok": True, "teach_mode": req.enable}


@router.post("/api/servo/{sid}/torque")
def set_torque(sid: int, req: TorqueRequest) -> dict[str, Any]:
    bus = runtime.bus()
    try:
        if req.enable:
            reading = bus.read_status(sid)
            if reading.error:
                status_code = 502 if "serial I/O error" in reading.error else 409
                raise HTTPException(
                    status_code=status_code,
                    detail=f"舵机 {sid} 存在故障,请先恢复: {reading.error}",
                )
            if reading.position is None:
                raise HTTPException(status_code=502, detail=f"舵机 {sid} 位置读取失败")
            if hasattr(bus, "lock_in_place"):
                bus.lock_in_place(sid)
                return {"ok": True, "id": sid, "torque": True}
            bus.set_goal(sid, reading.position)
        bus.set_torque(sid, req.enable, ignore_status=not req.enable)
    except ServoError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    return {"ok": True, "id": sid, "torque": req.enable}


@router.post("/api/servo/{sid}/recover")
def recover_servo(sid: int) -> dict[str, Any]:
    """释放力矩并清除旧目标,避免保护解除后再次向旧目标驱动。"""
    bus = runtime.bus()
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
        status_code = 502 if "serial I/O error" in reading.error else 409
        raise HTTPException(
            status_code=status_code,
            detail=f"舵机 {sid} 故障未解除: {reading.error};请断电重启后重试",
        )
    return {
        "ok": True,
        "id": sid,
        "position": reading.position,
        "torque": reading.torque,
    }


@router.websocket("/ws")
async def ws_endpoint(ws: WebSocket) -> None:
    from so101.core.auth import AUTH_COOKIE_NAME, is_allowed_ws_origin, verify_token_for_user
    from so101.repositories import user_repo

    if not is_allowed_ws_origin(ws.headers):
        await ws.close(code=4403)
        return
    token = (ws.cookies.get(AUTH_COOKIE_NAME) or "").strip()
    _, user = verify_token_for_user(token, user_repo, use_cache=True)
    if user is None:
        await ws.close(code=4401)
        return
    await ws.accept()
    last_sig: object = None
    last_sent_ts = 0.0
    try:
        while True:
            snapshot = runtime.status_snapshot()
            servos = snapshot["servos"]
            ticks = {
                int(sid): s["position"]
                for sid, s in servos.items()
                if s.get("position") is not None
            }
            telemetry_ok = any(servo.get("position") is not None for servo in servos.values())
            conn_flag = bool(snapshot["connected"] and telemetry_ok)
            sig = (
                conn_flag,
                tuple(
                    (
                        sid,
                        s.get("position"),
                        s.get("load"),
                        s.get("temperature"),
                        s.get("voltage"),
                        s.get("error"),
                    )
                    for sid, s in sorted(servos.items())
                ),
            )
            now_ws = time.monotonic()
            if sig != last_sig or (now_ws - last_sent_ts) >= 0.25:
                complete = all(sid in ticks for sid in range(1, 7))
                payload = {
                    "type": "state",
                    "connected": conn_flag,
                    "servos": servos,
                    "pose": kinematics.fk_ticks(ticks) if complete else None,
                }
                await ws.send_json(payload)
                last_sig = sig
                last_sent_ts = now_ws
            await asyncio.sleep(0.04)
    except WebSocketDisconnect:
        return
    except Exception:
        return
