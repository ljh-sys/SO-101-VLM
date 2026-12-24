"""LeRobot v2.1 数据集管理、智能体数采流水线、MP4 回看、质检、开环回放与导出路由。"""
from __future__ import annotations

import threading
import uuid
from typing import Any

from pathlib import Path
import shutil
import tempfile

from fastapi import APIRouter, File, HTTPException, Query, UploadFile
from fastapi.responses import FileResponse, RedirectResponse, Response
from pydantic import BaseModel, Field
from starlette.background import BackgroundTask
from starlette.concurrency import run_in_threadpool

from so101.agent.state import state as agent_state
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.dataset.recorder import dataset_collector
from so101.dataset.replay import replay_episode_open_loop
from so101.dataset.schema import DEFAULT_FPS
from so101.dataset.store import dataset_store
from so101.domain.agent import AgentRunSpec
from so101.hardware.camera_hub import load_camera_lock_config
from so101.hardware.runtime import runtime
from so101.services.agent_service import AgentService
from so101.storage import ObjectStorageError


class DatasetCreateRequest(BaseModel):
    name: str = Field(..., min_length=1, max_length=80)
    task: str = Field(..., min_length=1, max_length=300)
    scene_tag: str = Field(default="", max_length=16)
    slug: str | None = Field(default=None, max_length=64)
    target_episodes: int = Field(default=50, ge=1, le=10000)
    auto_return_scan: bool = True
    fps: int = Field(default=DEFAULT_FPS, ge=10, le=60)


class DatasetUpdateRequest(BaseModel):
    name: str | None = Field(default=None, min_length=1, max_length=80)
    task: str | None = Field(default=None, min_length=1, max_length=300)
    scene_tag: str | None = Field(default=None, max_length=16)
    target_episodes: int | None = Field(default=None, ge=1, le=10000)
    auto_return_scan: bool | None = None


class CollectStartRequest(BaseModel):
    dry_run: bool = False
    max_motion_s: float = Field(default=45.0, ge=10.0, le=180.0)


def create_router(agent_service: AgentService) -> APIRouter:
    router = APIRouter(prefix="/api/datasets", tags=["datasets"])

    @router.get("")
    def list_datasets(
        include_detail: bool = Query(default=False),
        active_slug: str | None = Query(default=None),
    ) -> dict[str, Any]:
        datasets = dataset_store.list_datasets()
        payload: dict[str, Any] = {
            "ok": True,
            "datasets": datasets,
            "collector": dataset_collector.snapshot(),
            "camera_lock": load_camera_lock_config(),
        }
        if include_detail:
            target_slug: str | None = None
            if active_slug and any(d["slug"] == active_slug for d in datasets):
                target_slug = active_slug
            elif datasets:
                target_slug = str(datasets[0]["slug"])
            if target_slug:
                try:
                    payload["active_dataset"] = dataset_store.get_dataset(target_slug)
                except (FileNotFoundError, ValueError):
                    payload["active_dataset"] = None
            else:
                payload["active_dataset"] = None
        return payload

    @router.post("")
    def create_dataset(req: DatasetCreateRequest) -> dict[str, Any]:
        try:
            ds = dataset_store.create_dataset(
                name=req.name,
                task=req.task,
                scene_tag=req.scene_tag,
                slug=req.slug,
                target_episodes=req.target_episodes,
                auto_return_scan=req.auto_return_scan,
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
                scene_tag=req.scene_tag,
                target_episodes=req.target_episodes,
                auto_return_scan=req.auto_return_scan,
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
        if dataset_collector.has_pending_saves(slug):
            raise HTTPException(status_code=409, detail="该数据集尚有轨迹正在后台编码上传，请稍候几秒完成后再操作")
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
            ds = dataset_store.get_dataset_meta(slug)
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
                auto_return_scan=True,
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
    def stream_episode_video(
        slug: str,
        episode_index: int,
        track: str = Query(default="processed", pattern="^(processed|raw)$"),
    ) -> Response:
        try:
            target = dataset_store.get_episode_video_target(slug, episode_index, track=track)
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
        suffix = "_raw" if track == "raw" else ""
        return FileResponse(
            target["path"],
            media_type="video/mp4",
            filename=f"{slug}_episode_{episode_index:06d}{suffix}.mp4",
            headers={"Cache-Control": "no-store"},
        )

    @router.delete("/{slug}/episodes/{episode_index}")
    def delete_episode(slug: str, episode_index: int) -> dict[str, Any]:
        snap = dataset_collector.snapshot()
        if snap.get("active") and snap.get("slug") == slug:
            raise HTTPException(status_code=409, detail="正在采集该数据集，请等待当前条完成后再删除")
        if dataset_collector.has_pending_saves(slug):
            raise HTTPException(status_code=409, detail="该数据集尚有轨迹正在后台编码上传，请稍候几秒完成后再操作")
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
        if dataset_collector.has_pending_saves(slug):
            if not dataset_collector.wait_pending_saves(slug, timeout_s=30.0):
                raise HTTPException(status_code=409, detail="该数据集尚有轨迹正在后台入库，请稍候片刻重试")
        try:
            return dataset_store.validate_dataset(slug)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.post("/{slug}/global-video")
    async def upload_global_video(slug: str, file: UploadFile = File(...)) -> dict[str, Any]:
        orig_name = (file.filename or "overview.mp4").strip()
        suffix = Path(orig_name).suffix.lower() or ".mp4"
        allowed_ext = {".mp4", ".mov", ".m4v", ".webm", ".mkv", ".avi"}
        if suffix not in allowed_ext:
            raise HTTPException(
                status_code=400,
                detail=f"不支持的视频格式 {suffix}（支持 mp4/mov/webm/mkv/avi）",
            )
        max_bytes = 500 * 1024 * 1024
        tmp_dir = Path(tempfile.mkdtemp(prefix="so101_upload_global_"))
        tmp_src = tmp_dir / f"upload{suffix}"
        total = 0
        try:
            with open(tmp_src, "wb") as out_fh:
                while True:
                    chunk = await file.read(1024 * 1024)
                    if not chunk:
                        break
                    total += len(chunk)
                    if total > max_bytes:
                        raise HTTPException(status_code=413, detail="全局视角视频不能超过 500 MB")
                    out_fh.write(chunk)
            if total == 0:
                raise HTTPException(status_code=400, detail="上传的视频文件为空")
            ds = await run_in_threadpool(dataset_store.upload_global_video, slug, tmp_src)
            return {"ok": True, "dataset": ds}
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=500, detail=f"全局视角视频处理失败: {exc}") from exc
        finally:
            await file.close()
            shutil.rmtree(tmp_dir, ignore_errors=True)

    @router.get("/{slug}/global-video")
    def stream_global_video(slug: str) -> Response:
        try:
            target = dataset_store.get_global_video_target(slug)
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
            filename=f"{slug}_global.mp4",
            headers={"Cache-Control": "no-store"},
        )

    @router.delete("/{slug}/global-video")
    def delete_global_video(slug: str) -> dict[str, Any]:
        try:
            ds = dataset_store.delete_global_video(slug)
            return {"ok": True, "dataset": ds}
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.get("/{slug}/export")
    def export_dataset(slug: str, version: str = "v2.1") -> FileResponse:
        fmt = "v3.0" if version.strip().lower() in ("v3.0", "3.0", "v30") else "v2.1"
        if dataset_collector.has_pending_saves(slug):
            if not dataset_collector.wait_pending_saves(slug, timeout_s=30.0):
                raise HTTPException(status_code=409, detail="该数据集尚有轨迹正在后台入库，请稍候片刻重试")
        try:
            archive_path = dataset_store.build_export_tar_gz(slug, version=version)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except ObjectStorageError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        return FileResponse(
            archive_path,
            media_type="application/gzip",
            filename=f"{slug}_lerobot_{fmt}.tar.gz",
            headers={"Cache-Control": "no-store"},
            background=BackgroundTask(archive_path.unlink, missing_ok=True),
        )

    return router
