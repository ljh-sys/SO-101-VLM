"""ACT 策略模型列表、.zip 上传至 OSS、删除与真机闭环控制路由。"""
from __future__ import annotations

import shutil
import tempfile
from pathlib import Path
from typing import Any

from fastapi import APIRouter, File, Form, HTTPException, UploadFile
from pydantic import BaseModel, Field
from starlette.concurrency import run_in_threadpool

from so101.core.app_config import get_app_config
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.policy.registry import delete_model, inspect_model, list_local_models, upload_model_zip
from so101.policy.runner import PolicyRunSpec, policy_runner
from so101.storage import ObjectStorageError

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


@router.post("/upload")
async def upload_policy(
    file: UploadFile = File(...),
    model_id: str | None = Form(default=None),
    name: str | None = Form(default=None),
) -> dict[str, Any]:
    """上传训练好的 ACT 模型 .zip 压缩包，校验后直传云端 OSS 并注册到数据库。"""
    filename = file.filename or "model.zip"
    if not filename.lower().endswith(".zip"):
        raise HTTPException(status_code=400, detail="请上传 .zip 格式的模型压缩包")
    max_upload_mb = max(16, int(get_app_config().policy.max_upload_mb))
    max_upload_bytes = max_upload_mb * 1024 * 1024
    with tempfile.TemporaryDirectory(prefix="so101_upload_") as tmp:
        tmp_zip = Path(tmp) / "upload.zip"
        try:
            written = 0
            with tmp_zip.open("wb") as out:
                while True:
                    chunk = await file.read(1024 * 1024)
                    if not chunk:
                        break
                    written += len(chunk)
                    if written > max_upload_bytes:
                        raise HTTPException(
                            status_code=413,
                            detail=f"模型压缩包超过体积上限 ({max_upload_mb} MB)，请精简后重试",
                        )
                    out.write(chunk)
            if written == 0:
                raise HTTPException(status_code=400, detail="上传文件为空")
            req_uid = get_current_user_id()
            req_uname = get_current_username()
            model = await run_in_threadpool(
                run_in_user_context,
                req_uid,
                req_uname,
                upload_model_zip,
                tmp_zip,
                filename=filename,
                model_id=model_id,
                name=name,
            )
            policy_runner.invalidate_model_cache(str(model["id"]))
            return {"ok": True, "model": model}
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        finally:
            await file.close()


@router.get("/{model_id}")
def get_policy_detail(model_id: str) -> dict[str, Any]:
    try:
        return {"ok": True, "model": inspect_model(model_id)}
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.delete("/{model_id}")
def remove_policy(model_id: str) -> dict[str, Any]:
    snap = policy_runner.snapshot()
    if snap.get("running") and snap.get("model_id") == model_id:
        raise HTTPException(status_code=409, detail="该策略正在运行中，请先停止后再删除")
    try:
        delete_model(model_id)
        policy_runner.invalidate_model_cache(model_id)
        return {"ok": True}
    except PermissionError as exc:
        raise HTTPException(status_code=403, detail=str(exc)) from exc
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except ObjectStorageError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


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
    except ObjectStorageError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc
    except RuntimeError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
