"""LeRobot v2.1 数据集管理、智能体数采流水线、MP4 回看、质检、开环回放与导出路由。"""
from __future__ import annotations

import threading
import uuid
from typing import Any

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, RedirectResponse, Response
from pydantic import BaseModel, Field
from starlette.background import BackgroundTask

from so101.agent.state import state as agent_state
from so101.core.app_config import get_app_config
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.dataset.recorder import dataset_collector
from so101.dataset.replay import replay_episode_open_loop
from so101.dataset.store import dataset_store
from so101.domain.agent import AgentRunSpec
from so101.hardware.camera_hub import load_camera_lock_config
from so101.hardware.runtime import runtime
from so101.services.agent_service import AgentService
from so101.storage import ObjectStorageError

_DS_CFG = get_app_config().dataset


class DatasetCreateRequest(BaseModel):
    name: str = Field(..., min_length=1, max_length=80)
    task: str = Field(..., min_length=1, max_length=300)
    slug: str | None = Field(default=None, max_length=64)
    target_episodes: int = Field(default=_DS_CFG.default_target_episodes, ge=1, le=10000)
    only_clean_success: bool = _DS_CFG.only_clean_success
    auto_return_scan: bool = _DS_CFG.auto_return_scan
    max_clean_steps: int = Field(default=_DS_CFG.max_clean_steps, ge=2, le=20)
    fps: int = Field(default=_DS_CFG.fps, ge=10, le=60)


class DatasetUpdateRequest(BaseModel):
    name: str | None = Field(default=None, min_length=1, max_length=80)
    task: str | None = Field(default=None, min_length=1, max_length=300)
    target_episodes: int | None = Field(default=None, ge=1, le=10000)
    only_clean_success: bool | None = None
    auto_return_scan: bool | None = None
    max_clean_steps: int | None = Field(default=None, ge=2, le=20)


class CollectStartRequest(BaseModel):
    dry_run: bool = False
    max_motion_s: float = Field(default=45.0, ge=10.0, le=180.0)


def create_router(agent_service: AgentService) -> APIRouter:
    router = APIRouter(prefix="/api/datasets", tags=["datasets"])

    @router.get("")
    def list_datasets() -> dict[str, Any]:
        return {
            "ok": True,
            "datasets": dataset_store.list_datasets(),
            "collector": dataset_collector.snapshot(),
            "camera_lock": load_camera_lock_config(),
        }

    @router.post("")
    def create_dataset(req: DatasetCreateRequest) -> dict[str, Any]:
        try:
            ds = dataset_store.create_dataset(
                name=req.name,
                task=req.task,
                slug=req.slug,
                target_episodes=req.target_episodes,
                only_clean_success=req.only_clean_success,
                auto_return_scan=req.auto_return_scan,
                max_clean_steps=req.max_clean_steps,
                fps=req.fps,
            )
            return {"ok": True, "dataset": ds}
        except FileExistsError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.get("/collect/status")
    def get_collect_status() -> dict[str, Any]:
        return {
            "ok": True,
            "collector": dataset_collector.snapshot(),
            "agent": agent_service.status(),
            "camera_lock": load_camera_lock_config(),
        }

    @router.post("/collect/stop")
    def stop_collect() -> dict[str, Any]:
        agent_service.stop()
        return {"ok": True, "message": "已下发急停中断信号，本次未完成轨迹将被自动丢弃"}

    @router.get("/{slug}")
    def get_dataset_detail(slug: str) -> dict[str, Any]:
        try:
            ds = dataset_store.get_dataset(slug)
            return {
                "ok": True,
                "dataset": ds,
                "camera_lock": load_camera_lock_config(),
            }
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @router.patch("/{slug}")
    def update_dataset(slug: str, req: DatasetUpdateRequest) -> dict[str, Any]:
        try:
            ds = dataset_store.update_dataset(
                slug,
                name=req.name,
                task=req.task,
                target_episodes=req.target_episodes,
                only_clean_success=req.only_clean_success,
                auto_return_scan=req.auto_return_scan,
                max_clean_steps=req.max_clean_steps,
            )
            return {"ok": True, "dataset": ds}
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @router.delete("/{slug}")
    def delete_dataset(slug: str) -> dict[str, Any]:
        snap = dataset_collector.snapshot()
        if snap.get("active") and snap.get("slug") == slug:
            raise HTTPException(status_code=409, detail="该数据集正在采集中，请先停止采集再删除")
        try:
            dataset_store.delete_dataset(slug)
            return {"ok": True}
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @router.post("/{slug}/collect/start")
    def start_collect_episode(slug: str, req: CollectStartRequest) -> dict[str, Any]:
        try:
            ds = dataset_store.get_dataset(slug)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        # 若上一条采集刚触发急停正在收尾，短暂等待工作线程释放录制锁
        if agent_state.running and agent_state.abort_event.is_set():
            agent_state.wait_idle(3.0)

        session_id = uuid.uuid4().hex[:12]
        try:
            hook = dataset_collector.begin_session(
                slug=slug,
                session_id=session_id,
                fps=int(ds["fps"]),
                dry_run=req.dry_run,
                only_clean_success=bool(ds["only_clean_success"]),
                max_clean_steps=int(ds["max_clean_steps"]),
                auto_return_scan=bool(ds["auto_return_scan"]),
                store=dataset_store,
            )
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

        spec = AgentRunSpec(
            instruction=str(ds["task"]),
            max_motion_s=req.max_motion_s,
            dry_run=req.dry_run,
            camera_view="wrist_eye_in_hand",
        )
        try:
            res = agent_service.start(spec, recorder_hook=hook, session_id=session_id)
        except Exception as exc:
            dataset_collector.finish_session(
                {"outcome": "error", "reason": f"启动智能体失败: {exc}", "episode": None}
            )
            raise
        return {"ok": True, "session_id": res["session_id"], "slug": slug}

    @router.get("/{slug}/episodes/{episode_index}/video")
    def stream_episode_video(slug: str, episode_index: int) -> Response:
        try:
            target = dataset_store.get_episode_video_target(slug, episode_index)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

        if target["mode"] == "url":
            return RedirectResponse(
                url=str(target["url"]),
                status_code=307,
                headers={"Cache-Control": "no-store"},
            )
        return FileResponse(
            target["path"],
            media_type="video/mp4",
            filename=f"{slug}_episode_{episode_index:06d}.mp4",
            headers={"Cache-Control": "no-store"},
        )

    @router.delete("/{slug}/episodes/{episode_index}")
    def delete_episode(slug: str, episode_index: int) -> dict[str, Any]:
        snap = dataset_collector.snapshot()
        if snap.get("active") and snap.get("slug") == slug:
            raise HTTPException(status_code=409, detail="正在采集该数据集，请等待当前条完成后再删除")
        try:
            ds = dataset_store.delete_episode(slug, episode_index)
            return {"ok": True, "dataset": ds}
        except (FileNotFoundError, IndexError) as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @router.post("/{slug}/episodes/{episode_index}/replay")
    def replay_episode(slug: str, episode_index: int) -> dict[str, Any]:
        if dataset_collector.snapshot().get("active") or agent_state.running:
            raise HTTPException(status_code=409, detail="机械臂正忙（智能体或数采运行中），无法执行开环回放")
        if dataset_collector.is_replaying():
            raise HTTPException(status_code=409, detail="已有回放任务正在执行")
        bus = runtime.bus()
        ticks = runtime.get_servo_ticks()
        if len(ticks) < 6:
            raise HTTPException(status_code=409, detail="未读取到 6 轴实时位置，请检查串口连接")
        try:
            dataset_store.read_episode_trajectory(slug, episode_index)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        agent_state.abort_event.clear()
        dataset_collector.set_replay_state(
            True,
            {"slug": slug, "episode_index": episode_index, "status": "running", "message": "正在执行真机开环回放..."},
        )

        def _worker() -> None:
            try:
                res = replay_episode_open_loop(
                    slug,
                    episode_index,
                    bus=bus,
                    current_ticks=ticks,
                    abort_fn=agent_state.abort_event.is_set,
                    store=dataset_store,
                )
                dataset_collector.set_replay_state(
                    False,
                    {
                        "slug": slug,
                        "episode_index": episode_index,
                        "status": "done" if res.get("ok") else "failed",
                        "message": res.get("message", ""),
                    },
                )
            except Exception as exc:
                dataset_collector.set_replay_state(
                    False,
                    {
                        "slug": slug,
                        "episode_index": episode_index,
                        "status": "error",
                        "message": f"开环回放异常: {exc}",
                    },
                )

        req_uid = get_current_user_id()
        req_uname = get_current_username()
        threading.Thread(
            target=run_in_user_context,
            args=(req_uid, req_uname, _worker),
            daemon=True,
            name=f"replay-{slug}-{episode_index}",
        ).start()
        return {"ok": True, "message": f"已启动 Episode #{episode_index:03d} 真机开环回放"}

    @router.post("/{slug}/validate")
    def validate_dataset(slug: str) -> dict[str, Any]:
        try:
            return dataset_store.validate_dataset(slug)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.get("/{slug}/export")
    def export_dataset(slug: str) -> FileResponse:
        try:
            archive_path = dataset_store.build_export_tar_gz(slug)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        return FileResponse(
            archive_path,
            media_type="application/gzip",
            filename=f"{slug}_lerobot_v2.1.tar.gz",
            headers={"Cache-Control": "no-store"},
            background=BackgroundTask(archive_path.unlink, missing_ok=True),
        )

    return router
