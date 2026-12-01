"""ACT 策略模型列表与真机闭环控制路由。"""
from __future__ import annotations

from typing import Any

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

from so101.policy.registry import inspect_model, list_local_models
from so101.policy.runner import PolicyRunSpec, policy_runner

router = APIRouter(prefix="/api/policies", tags=["policies"])


class PolicyStartRequest(BaseModel):
    fps: int = Field(default=30, ge=10, le=30)
    n_action_steps: int = Field(default=25, ge=5, le=50)
    max_duration_s: float = Field(default=20.0, ge=3.0, le=60.0)
    speed_scale: float = Field(default=0.85, ge=0.3, le=1.0)
    auto_scan_start: bool = True
    stop_on_hold: bool = True


@router.get("")
def get_policies() -> dict[str, Any]:
    return {
        "ok": True,
        "models": list_local_models(),
        "runner": policy_runner.snapshot(),
    }


@router.get("/status")
def get_policy_status() -> dict[str, Any]:
    return {
        "ok": True,
        "runner": policy_runner.snapshot(),
    }


@router.post("/stop")
def stop_policy() -> dict[str, Any]:
    policy_runner.request_stop()
    return {"ok": True, "message": "已下发 ACT 策略停止信号"}


@router.get("/{model_id}")
def get_policy_detail(model_id: str) -> dict[str, Any]:
    try:
        return {"ok": True, "model": inspect_model(model_id)}
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/{model_id}/start")
def start_policy(model_id: str, req: PolicyStartRequest) -> dict[str, Any]:
    try:
        return policy_runner.start(
            PolicyRunSpec(
                model_id=model_id,
                fps=req.fps,
                n_action_steps=req.n_action_steps,
                max_duration_s=req.max_duration_s,
                speed_scale=req.speed_scale,
                auto_scan_start=req.auto_scan_start,
                stop_on_hold=req.stop_on_hold,
            )
        )
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except RuntimeError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
