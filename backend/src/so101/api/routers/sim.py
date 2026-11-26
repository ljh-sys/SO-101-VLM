"""MuJoCo 物理仿真路由：状态、腕部/全局 MJPEG 流、抓球入杯演示与手动关节控制。"""
from __future__ import annotations

from typing import Any

from fastapi import APIRouter, HTTPException, Query
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel, Field

from so101.hardware.mujoco_sim import mujoco_sim

router = APIRouter(prefix="/api/sim", tags=["sim"])


class SimDemoStartRequest(BaseModel):
    randomize_ball: bool = False
    wrist_roll_deg: float = Field(-90.0, ge=-150.0, le=150.0)
    loop_demo: bool = True


class SimResetRequest(BaseModel):
    randomize_ball: bool = False
    wrist_roll_deg: float = Field(-90.0, ge=-150.0, le=150.0)


class SimJointsRequest(BaseModel):
    ticks: dict[int, int]


@router.get("/status")
def sim_status() -> dict[str, Any]:
    return mujoco_sim.status()


@router.get("/stream")
def sim_stream(
    camera: str = Query("wrist", pattern="^(wrist|overview)$"),
) -> StreamingResponse:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    return StreamingResponse(
        mujoco_sim.iter_mjpeg(camera),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


@router.get("/snapshot")
def sim_snapshot(
    camera: str = Query("wrist", pattern="^(wrist|overview)$"),
) -> Response:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    try:
        jpg = mujoco_sim.get_jpeg(camera=camera, timeout_s=3.5)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"获取仿真画面失败: {exc}") from exc
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.post("/demo/start")
def sim_demo_start(req: SimDemoStartRequest) -> dict[str, Any]:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    return mujoco_sim.start_demo(
        randomize_ball=req.randomize_ball,
        wrist_roll_deg=req.wrist_roll_deg,
        loop_demo=req.loop_demo,
    )


@router.post("/demo/stop")
def sim_demo_stop() -> dict[str, Any]:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    return mujoco_sim.stop_demo()


@router.post("/reset")
def sim_reset(req: SimResetRequest) -> dict[str, Any]:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    return mujoco_sim.reset(
        randomize_ball=req.randomize_ball,
        wrist_roll_deg=req.wrist_roll_deg,
    )


@router.post("/joints")
def sim_joints(req: SimJointsRequest) -> dict[str, Any]:
    if not mujoco_sim.available:
        raise HTTPException(status_code=503, detail="MuJoCo 物理仿真不可用")
    return mujoco_sim.set_target_ticks(req.ticks)
