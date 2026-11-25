"""Serial port, servo control, teaching mode, and live telemetry WebSocket routes."""
from __future__ import annotations

import asyncio
import glob
import logging
import time
from typing import Any

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect

import kinematics
from runtime import runtime
from schemas import (
    ConnectRequest,
    GoalRequest,
    ScanRequest,
    TeachModeRequest,
    TorqueRequest,
)
from servo_bus import ServoError

logger = logging.getLogger(__name__)

router = APIRouter(tags=["servo"])


@router.get("/api/ports")
def list_ports() -> dict[str, Any]:
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return {"ports": ports}


@router.get("/api/status")
def status() -> dict[str, Any]:
    return runtime.status_snapshot()


@router.post("/api/connect")
def connect(req: ConnectRequest) -> dict[str, Any]:
    try:
        found = runtime.open_serial(req.port, req.baud)
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"无法打开串口: {exc}") from exc
    if not found:
        runtime.close_serial()
        raise HTTPException(
            status_code=409,
            detail="串口已打开,但未发现舵机;请检查舵机供电、总线和转接板",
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
    """Enable teaching mode: release torque so the arm can be moved by hand."""
    bus = runtime.bus()
    ids = runtime.ids()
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
    await ws.accept()
    try:
        while True:
            snapshot = runtime.status_snapshot()
            servos = snapshot["servos"]
            ticks = {
                int(sid): s["position"]
                for sid, s in servos.items()
                if s.get("position") is not None
            }
            # 任一关节缺失时正解会退化为中心位姿态，宁可不下发也不展示错误位姿
            complete = all(sid in ticks for sid in range(1, 7))
            # 总线仍打开但所有舵机都读不到时，对界面而言等同于未连接
            telemetry_ok = any(servo.get("position") is not None for servo in servos.values())
            payload = {
                "type": "state",
                "connected": snapshot["connected"] and telemetry_ok,
                "servos": servos,
                "pose": kinematics.fk_ticks(ticks) if complete else None,
            }
            await ws.send_json(payload)
            await asyncio.sleep(0.04)
    except WebSocketDisconnect:
        return
    except Exception:
        return
