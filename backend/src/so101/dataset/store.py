"""LeRobot Dataset v2.1 仓库管理：PostgreSQL 结构化元数据 + S3/OSS 对象存储（保留显式本地目录模式供单元测试）。

辅助能力已按职责拆分至：
- `media.py`：视频转码、Parquet 序列化与 LeRobot 元数据文件生成
- `quality.py`：数据集格式校验、轨迹体检告警与 v2.1/v3.0 归档导出
"""
from __future__ import annotations

import json
import logging
import shutil
import tempfile
from concurrent.futures import ThreadPoolExecutor
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from so101.core.auth import DEFAULT_PRIMARY_USER_ID, get_current_user_id
from so101.dataset.media import (
    normalize_uploaded_video_to_mp4,
    DATASET_VIDEO_CRF,
    DATASET_VIDEO_PRESET,
    RAW_VIDEO_PRESET,
    _SLUG_RE,
    _decode_rgb_frame,
    _encode_mp4_from_jpegs,
    _export_calibration_snapshot,
    _get_ffmpeg_exe,
    _parquet_schema,
    _render_dataset_readme,
    _render_lerobot_meta_files,
    _slugify,
    _table_to_parquet_bytes,
    _utc_now_iso,
    _vector_stats,
)
from so101.dataset.quality import (
    build_export_tar_gz_store,
    inspect_episode_trajectory_warnings,
    validate_dataset_store,
)
from so101.dataset.schema import (
    CAMERA_KEY,
    CHUNKS_SIZE,
    DATASETS_ROOT,
    DEFAULT_FPS,
    DEPTH_CAMERA_KEY,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    JOINT_NAMES,
    LEROBOT_CODEBASE_VERSION,
    GLOBAL_VIDEO_DIR,
    GLOBAL_VIDEO_FILENAME,
    RAW_VIDEO_KEY,
    ROBOT_TYPE,
    RecordedFrame,
    build_lerobot_info,
    compute_actions,
    normalize_scene_tag,
)
from so101.repositories import DatasetRepository, dataset_repo, settings_repo
from so101.storage import ObjectStorageError, get_object_storage, load_storage_config

logger = logging.getLogger(__name__)


class DatasetStore:
    """线程安全的 LeRobot Dataset v2.1 仓库管理器（生产环境默认 PostgreSQL + 云端 OSS/S3）。"""

    def __init__(
        self,
        root: Path | None = None,
        *,
        repo: DatasetRepository | None = None,
        storage: Any | None = None,
    ) -> None:
        self._explicit_local = root is not None and repo is None and storage is None
        self._root = Path(root) if root is not None else DATASETS_ROOT
        self._registry_root = self._root / ".registry"
        self._repo = repo
        self._storage_override = storage
        self._lock = threading.RLock()

    @property
    def root(self) -> Path:
        return self._root

    def _use_db(self) -> bool:
        return not self._explicit_local

    def _db_repo(self) -> DatasetRepository:
        return self._repo if self._repo is not None else dataset_repo

    def _cloud(self) -> Any | None:
        if self._explicit_local:
            return None
        if self._storage_override is not None:
            return self._storage_override
        return get_object_storage()

    def _require_cloud(self) -> Any:
        cli = self._cloud()
        if cli is None:
            raise ObjectStorageError("云端存储未启用，请先前往「设置 → 云端存储」配置并启用 OSS/S3")
        return cli

    def _ensure_local_roots(self) -> None:
        self._root.mkdir(parents=True, exist_ok=True)
        self._registry_root.mkdir(parents=True, exist_ok=True)

    def _validate_slug(self, slug: str) -> str:
        if not slug or not _SLUG_RE.fullmatch(slug):
            raise ValueError(f"非法数据集标识: {slug!r}（仅允许字母/数字/下划线/短横线）")
        return slug

    def dataset_dir(self, slug: str) -> Path:
        return self._root / self._validate_slug(slug)

    def dataset_prefix(self, slug: str) -> str:
        clean = self._validate_slug(slug)
        uid = get_current_user_id()
        if uid and uid != DEFAULT_PRIMARY_USER_ID:
            return f"users/{uid}/datasets/{clean}"
        return f"datasets/{clean}"

    def _registry_path(self, slug: str) -> Path:
        return self._registry_root / f"{self._validate_slug(slug)}.json"

    def _episode_chunk(self, episode_index: int) -> int:
        return episode_index // CHUNKS_SIZE

    def episode_parquet_path(self, slug: str, episode_index: int) -> Path:
        chunk = self._episode_chunk(episode_index)
        return self.dataset_dir(slug) / "data" / f"chunk-{chunk:03d}" / f"episode_{episode_index:06d}.parquet"

    def episode_video_path(self, slug: str, episode_index: int) -> Path:
        chunk = self._episode_chunk(episode_index)
        return (
            self.dataset_dir(slug)
            / "videos"
            / f"chunk-{chunk:03d}"
            / CAMERA_KEY
            / f"episode_{episode_index:06d}.mp4"
        )

    def episode_parquet_rel(self, slug: str, episode_index: int) -> str:
        chunk = self._episode_chunk(episode_index)
        return f"{self.dataset_prefix(slug)}/data/chunk-{chunk:03d}/episode_{episode_index:06d}.parquet"

    def episode_video_rel(self, slug: str, episode_index: int) -> str:
        chunk = self._episode_chunk(episode_index)
        return f"{self.dataset_prefix(slug)}/videos/chunk-{chunk:03d}/{CAMERA_KEY}/episode_{episode_index:06d}.mp4"

    def episode_depth_video_path(self, slug: str, episode_index: int) -> Path:
        chunk = self._episode_chunk(episode_index)
        return (
            self.dataset_dir(slug)
            / "videos"
            / f"chunk-{chunk:03d}"
            / DEPTH_CAMERA_KEY
            / f"episode_{episode_index:06d}.mp4"
        )

    def episode_raw_video_path(self, slug: str, episode_index: int) -> Path:
        chunk = self._episode_chunk(episode_index)
        return (
            self.dataset_dir(slug)
            / "videos"
            / f"chunk-{chunk:03d}"
            / RAW_VIDEO_KEY
            / f"episode_{episode_index:06d}.mp4"
        )

    def episode_raw_video_rel(self, slug: str, episode_index: int) -> str:
        chunk = self._episode_chunk(episode_index)
        return f"{self.dataset_prefix(slug)}/videos/chunk-{chunk:03d}/{RAW_VIDEO_KEY}/episode_{episode_index:06d}.mp4"


    def global_video_rel(self, slug: str) -> str:
        return f"{self.dataset_prefix(slug)}/videos/{GLOBAL_VIDEO_DIR}/{GLOBAL_VIDEO_FILENAME}"

    def global_video_path(self, slug: str) -> Path:
        return self.dataset_dir(slug) / "videos" / GLOBAL_VIDEO_DIR / GLOBAL_VIDEO_FILENAME
    def episode_depth_video_rel(self, slug: str, episode_index: int) -> str:
        chunk = self._episode_chunk(episode_index)
        return f"{self.dataset_prefix(slug)}/videos/chunk-{chunk:03d}/{DEPTH_CAMERA_KEY}/episode_{episode_index:06d}.mp4"

    def _read_registry(
        self,
        slug: str,
        *,
        include_episodes: bool = True,
        include_stats: bool = True,
    ) -> dict[str, Any]:
        clean = self._validate_slug(slug)
        if self._use_db():
            repo = self._db_repo()
            try:
                reg = repo.get(clean, include_episodes=include_episodes, include_stats=include_stats)
            except TypeError:
                reg = repo.get(clean)
            if reg is None:
                raise FileNotFoundError(f"数据集 {clean} 不存在")
            return reg
        p = self._registry_path(clean)
        if not p.is_file():
            raise FileNotFoundError(f"数据集 {clean} 不存在")
        return json.loads(p.read_text(encoding="utf-8"))

    def _write_registry(self, slug: str, reg: dict[str, Any]) -> None:
        clean = self._validate_slug(slug)
        if self._use_db():
            self._db_repo().upsert_dataset(reg)
            return
        self._ensure_local_roots()
        p = self._registry_path(clean)
        tmp = p.with_suffix(".tmp.json")
        tmp.write_text(json.dumps(reg, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(p)

    def _sync_lerobot_meta(self, slug: str, reg: dict[str, Any]) -> None:
        files = _render_lerobot_meta_files(slug, reg)
        if self._use_db():
            cli = self._require_cloud()
            prefix = self.dataset_prefix(slug)
            items = list(files.items())
            if len(items) > 1:
                with ThreadPoolExecutor(max_workers=min(6, len(items))) as pool:
                    futs = [pool.submit(cli.put_text, f"{prefix}/{rel}", content) for rel, content in items]
                    for fut in futs:
                        fut.result()
            else:
                for rel, content in items:
                    cli.put_text(f"{prefix}/{rel}", content)
            return
        ds_dir = self.dataset_dir(slug)
        for rel, content in files.items():
            target = ds_dir / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content, encoding="utf-8")

    def _display_path(self, reg: dict[str, Any], *, cloud_cli: Any | None = None, cloud_resolved: bool = False) -> str:
        if self._use_db():
            prefix = str(reg.get("storage_prefix") or self.dataset_prefix(reg["slug"]))
            cli = cloud_cli if cloud_resolved else self._cloud()
            if cli is not None:
                return f"oss://{cli.bucket}/{cli.full_key(prefix)}"
            cfg = load_storage_config()
            bucket = cfg.get("bucket") or "oss"
            return f"oss://{bucket}/{prefix}"
        return str(self.dataset_dir(reg["slug"]))

    @staticmethod
    def _episode_raw_duration_s(e: dict[str, Any], fps: int) -> float:
        raw_d = float(e.get("raw_duration_s") or 0.0)
        if raw_d > 0.0:
            return round(raw_d, 2)
        return round(int(e.get("length", 0)) / max(fps, 1), 2)

    def _public_summary(
        self,
        reg: dict[str, Any],
        *,
        include_episodes: bool = False,
        cloud_cli: Any | None = None,
        cloud_resolved: bool = False,
    ) -> dict[str, Any]:
        eps = reg.get("episodes", [])
        fps = int(reg.get("fps", DEFAULT_FPS))
        agg = reg.get("_agg")
        if isinstance(agg, dict) and not include_episodes:
            total_episodes = int(agg.get("total_episodes", 0))
            total_frames = int(agg.get("total_frames", 0))
            total_raw_duration_s = round(float(agg.get("total_raw_duration_s", 0.0)), 1)
        else:
            total_episodes = len(eps)
            total_frames = sum(int(e.get("length", 0)) for e in eps)
            total_raw_duration_s = round(sum(self._episode_raw_duration_s(e, fps) for e in eps), 1)
        out: dict[str, Any] = {
            "slug": reg["slug"],
            "name": reg["name"],
            "task": reg["task"],
            "scene_tag": str(reg.get("scene_tag") or ""),
            "fps": fps,
            "target_episodes": int(reg.get("target_episodes", 50)),
            "auto_return_scan": bool(reg.get("auto_return_scan", True)),
            "total_episodes": total_episodes,
            "total_frames": total_frames,
            "total_duration_s": round(total_frames / max(fps, 1), 1),
            "total_raw_duration_s": total_raw_duration_s,
            "created_at": reg.get("created_at", ""),
            "updated_at": reg.get("updated_at", ""),
            "has_global_video": bool(reg.get("global_video_key")),
            "global_video_url": f"/api/datasets/{reg['slug']}/global-video",
            "path": self._display_path(reg, cloud_cli=cloud_cli, cloud_resolved=cloud_resolved),
            "storage_backend": "oss" if self._use_db() else "local",
            "codebase_version": LEROBOT_CODEBASE_VERSION,
        }
        if include_episodes:
            out["episodes"] = [
                {
                    "episode_index": int(e["episode_index"]),
                    "length": int(e["length"]),
                    "duration_s": round(int(e["length"]) / max(fps, 1), 2),
                    "raw_duration_s": self._episode_raw_duration_s(e, fps),
                    "session_id": e.get("session_id", ""),
                    "steps": int(e.get("steps", 0)),
                    "summary": e.get("summary", ""),
                    "created_at": e.get("created_at", ""),
                    "video_url": f"/api/datasets/{reg['slug']}/episodes/{int(e['episode_index'])}/video?track=processed",
                    "raw_video_url": f"/api/datasets/{reg['slug']}/episodes/{int(e['episode_index'])}/video?track=raw",
                    "has_raw_video": bool(e.get("raw_video_key")),
                }
                for e in eps
            ]
        return out

    def list_datasets(self) -> list[dict[str, Any]]:
        if self._use_db():
            repo = self._db_repo()
            regs = repo.list_summaries() if hasattr(repo, "list_summaries") else repo.list_all()
            cli = self._cloud()
            return [
                self._public_summary(reg, include_episodes=False, cloud_cli=cli, cloud_resolved=True)
                for reg in regs
            ]
        with self._lock:
            self._ensure_local_roots()
            items: list[dict[str, Any]] = []
            for p in sorted(self._registry_root.glob("*.json")):
                try:
                    reg = json.loads(p.read_text(encoding="utf-8"))
                    items.append(self._public_summary(reg, include_episodes=False))
                except Exception as exc:
                    logger.warning("读取数据集元数据失败 (%s): %s", p.name, exc)
            items.sort(key=lambda x: x.get("updated_at", ""), reverse=True)
            return items

    def get_dataset_meta(self, slug: str) -> dict[str, Any]:
        """仅读取数据集基础元信息（不拉取 Episode 列表），用于启动采集等毫秒级场景。"""
        if self._use_db():
            reg = self._read_registry(slug, include_episodes=False, include_stats=False)
            return self._public_summary(reg, include_episodes=False)
        with self._lock:
            reg = self._read_registry(slug, include_episodes=False, include_stats=False)
            return self._public_summary(reg, include_episodes=False)

    def get_dataset(self, slug: str) -> dict[str, Any]:
        if self._use_db():
            reg = self._read_registry(slug, include_episodes=True, include_stats=False)
            return self._public_summary(reg, include_episodes=True)
        with self._lock:
            reg = self._read_registry(slug, include_episodes=True, include_stats=False)
            return self._public_summary(reg, include_episodes=True)

    def create_dataset(
        self,
        *,
        name: str,
        task: str,
        scene_tag: str = "",
        slug: str | None = None,
        target_episodes: int = 50,
        auto_return_scan: bool = True,
        fps: int = DEFAULT_FPS,
    ) -> dict[str, Any]:
        clean_name = name.strip()
        clean_task = task.strip()
        clean_scene_tag = normalize_scene_tag(scene_tag)
        if not clean_name:
            raise ValueError("数据集名称不能为空")
        if not clean_task:
            raise ValueError("固定任务指令不能为空")
        final_slug = self._validate_slug(slug.strip()) if slug and slug.strip() else _slugify(clean_name)

        with self._lock:
            if self._use_db():
                self._require_cloud()
                exists = self._db_repo().exists(final_slug)
            else:
                self._ensure_local_roots()
                exists = self._registry_path(final_slug).exists()

            if exists:
                if not slug:
                    final_slug = f"{final_slug[:50]}_{int(time.time()) % 100000}"
                else:
                    raise FileExistsError(f"数据集标识 {final_slug} 已存在")

            now = _utc_now_iso()
            reg: dict[str, Any] = {
                "slug": final_slug,
                "name": clean_name,
                "task": clean_task,
                "scene_tag": clean_scene_tag,
                "fps": max(10, min(60, int(fps))),
                "target_episodes": max(1, min(10000, int(target_episodes))),
                "auto_return_scan": bool(auto_return_scan),
                "storage_backend": "oss" if self._use_db() else "local",
                "storage_prefix": self.dataset_prefix(final_slug),
                "created_at": now,
                "updated_at": now,
                "episodes": [],
            }
            if not self._use_db():
                ds_dir = self.dataset_dir(final_slug)
                (ds_dir / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
                (ds_dir / "videos" / "chunk-000" / CAMERA_KEY).mkdir(parents=True, exist_ok=True)
            self._sync_lerobot_meta(final_slug, reg)
            self._write_registry(final_slug, reg)
            return self._public_summary(reg, include_episodes=True)

    def update_dataset(
        self,
        slug: str,
        *,
        name: str | None = None,
        task: str | None = None,
        scene_tag: str | None = None,
        target_episodes: int | None = None,
        auto_return_scan: bool | None = None,
    ) -> dict[str, Any]:
        clean_scene_tag = normalize_scene_tag(scene_tag) if scene_tag is not None else None
        with self._lock:
            reg = self._read_registry(slug)
            if name is not None and name.strip():
                reg["name"] = name.strip()
            if task is not None and task.strip():
                reg["task"] = task.strip()
            if clean_scene_tag is not None:
                reg["scene_tag"] = clean_scene_tag
            if target_episodes is not None:
                reg["target_episodes"] = max(1, min(10000, int(target_episodes)))
            if auto_return_scan is not None:
                reg["auto_return_scan"] = bool(auto_return_scan)
            reg["updated_at"] = _utc_now_iso()
            self._sync_lerobot_meta(slug, reg)
            self._write_registry(slug, reg)
            return self._public_summary(reg, include_episodes=True)

    def delete_dataset(self, slug: str) -> None:
        with self._lock:
            clean = self._validate_slug(slug)
            if self._use_db():
                if not self._db_repo().exists(clean):
                    raise FileNotFoundError(f"数据集 {clean} 不存在")
                cli = self._cloud()
                if cli is not None:
                    cli.delete_prefix(self.dataset_prefix(clean))
                self._db_repo().delete(clean)
                return
            reg_p = self._registry_path(clean)
            ds_dir = self.dataset_dir(clean)
            if not reg_p.exists() and not ds_dir.exists():
                raise FileNotFoundError(f"数据集 {clean} 不存在")
            if reg_p.exists():
                reg_p.unlink()
            if ds_dir.exists():
                shutil.rmtree(ds_dir)

    def commit_episode(
        self,
        slug: str,
        frames: list[RecordedFrame],
        *,
        raw_jpegs: list[bytes] | None = None,
        session_id: str = "",
        steps: int = 0,
        summary: str = "",
    ) -> dict[str, Any]:
        """将通过门禁审核的成功 Episode 原子写入标准 LeRobot v2.1 Parquet + MP4 + Meta。"""
        if not frames:
            raise ValueError("无法入库空帧列表")

        with self._lock:
            reg = self._read_registry(slug)
            fps = int(reg.get("fps", DEFAULT_FPS))
            eps: list[dict[str, Any]] = list(reg.get("episodes", []))
            ep_idx = len(eps)
            global_start = sum(int(e["length"]) for e in eps)
            n = len(frames)

            states = [f.state for f in frames]
            g_goals = [f.gripper_goal_pct for f in frames]
            actions = compute_actions(states, g_goals)

            timestamps = [np.float32(i / float(fps)) for i in range(n)]
            frame_indices = list(range(n))
            episode_indices = [ep_idx] * n
            global_indices = list(range(global_start, global_start + n))
            task_indices = [0] * n

            table = pa.table(
                {
                    "observation.state": pa.array(
                        [[np.float32(x) for x in row] for row in states],
                        type=pa.list_(pa.float32(), 6),
                    ),
                    "action": pa.array(
                        [[np.float32(x) for x in row] for row in actions],
                        type=pa.list_(pa.float32(), 6),
                    ),
                    "timestamp": pa.array(timestamps, type=pa.float32()),
                    "frame_index": pa.array(frame_indices, type=pa.int64()),
                    "episode_index": pa.array(episode_indices, type=pa.int64()),
                    "index": pa.array(global_indices, type=pa.int64()),
                    "task_index": pa.array(task_indices, type=pa.int64()),
                },
                schema=_parquet_schema(),
            )

            pq_rel = self.episode_parquet_rel(slug, ep_idx)
            vid_rel = self.episode_video_rel(slug, ep_idx)
            raw_vid_rel = self.episode_raw_video_rel(slug, ep_idx)
            valid_raw_jpegs = [b for b in (raw_jpegs or []) if b]
            clean_duration_s = round(n / max(fps, 1), 2)
            raw_duration_s = (
                round(len(valid_raw_jpegs) / max(fps, 1), 2) if valid_raw_jpegs else clean_duration_s
            )

            proc_jpegs = [f.jpeg_bytes for f in frames]
            if self._use_db():
                cli = self._require_cloud()
                pq_bytes = _table_to_parquet_bytes(table)
                with tempfile.TemporaryDirectory(prefix="so101_ep_") as tmp_dir:
                    tmp_mp4 = Path(tmp_dir) / f"episode_{ep_idx:06d}.mp4"
                    tmp_raw_mp4 = Path(tmp_dir) / f"episode_{ep_idx:06d}_raw.mp4"

                    uploaded_keys: list[str] = []
                    upload_lock = threading.Lock()

                    def _do_pq() -> str:
                        res_k = cli.put_bytes(pq_rel, pq_bytes, content_type="application/octet-stream")
                        with upload_lock:
                            uploaded_keys.append(pq_rel)
                        return res_k

                    def _do_proc() -> dict[str, Any]:
                        stats = _encode_mp4_from_jpegs(
                            proc_jpegs,
                            tmp_mp4,
                            fps=fps,
                            width=IMAGE_WIDTH,
                            height=IMAGE_HEIGHT,
                            preset=DATASET_VIDEO_PRESET,
                            compute_stats=True,
                        )
                        cli.put_file(vid_rel, tmp_mp4, content_type="video/mp4")
                        with upload_lock:
                            uploaded_keys.append(vid_rel)
                        return stats

                    def _do_raw() -> bool:
                        _encode_mp4_from_jpegs(
                            valid_raw_jpegs,
                            tmp_raw_mp4,
                            fps=fps,
                            width=IMAGE_WIDTH,
                            height=IMAGE_HEIGHT,
                            preset=RAW_VIDEO_PRESET,
                            compute_stats=False,
                        )
                        cli.put_file(raw_vid_rel, tmp_raw_mp4, content_type="video/mp4")
                        with upload_lock:
                            uploaded_keys.append(raw_vid_rel)
                        return True

                    with ThreadPoolExecutor(max_workers=3) as pool:
                        fut_pq = pool.submit(_do_pq)
                        fut_proc = pool.submit(_do_proc)
                        fut_raw = pool.submit(_do_raw) if valid_raw_jpegs else None
                        try:
                            img_stats = fut_proc.result()
                            fut_pq.result()
                            if fut_raw is not None:
                                try:
                                    fut_raw.result()
                                except Exception as raw_exc:
                                    logger.warning("原始视频编码/上传失败，回退拷贝处理后视频: %s", raw_exc)
                                    cli.copy_object(vid_rel, raw_vid_rel)
                                    with upload_lock:
                                        uploaded_keys.append(raw_vid_rel)
                                    raw_duration_s = clean_duration_s
                            else:
                                cli.copy_object(vid_rel, raw_vid_rel)
                                with upload_lock:
                                    uploaded_keys.append(raw_vid_rel)
                        except Exception:
                            # 等待其余并行上传收尾后尽力清理孤儿云端对象，避免残留脏 parquet/mp4
                            for f in (fut_pq, fut_proc, fut_raw):
                                if f is None or f.done():
                                    continue
                                try:
                                    f.result()
                                except Exception:
                                    pass
                            with upload_lock:
                                to_clean = list(dict.fromkeys(uploaded_keys))
                            for orphan_rel in to_clean:
                                try:
                                    cli.delete(orphan_rel)
                                except Exception as del_exc:
                                    logger.debug("清理孤儿云端对象失败 (%s): %s", orphan_rel, del_exc)
                            raise
            else:
                video_path = self.episode_video_path(slug, ep_idx)
                raw_video_path = self.episode_raw_video_path(slug, ep_idx)
                raw_video_path.parent.mkdir(parents=True, exist_ok=True)
                parquet_path = self.episode_parquet_path(slug, ep_idx)
                parquet_path.parent.mkdir(parents=True, exist_ok=True)

                def _do_proc_local() -> dict[str, Any]:
                    return _encode_mp4_from_jpegs(
                        proc_jpegs,
                        video_path,
                        fps=fps,
                        width=IMAGE_WIDTH,
                        height=IMAGE_HEIGHT,
                        preset=DATASET_VIDEO_PRESET,
                        compute_stats=True,
                    )

                def _do_raw_local() -> bool:
                    _encode_mp4_from_jpegs(
                        valid_raw_jpegs,
                        raw_video_path,
                        fps=fps,
                        width=IMAGE_WIDTH,
                        height=IMAGE_HEIGHT,
                        preset=RAW_VIDEO_PRESET,
                        compute_stats=False,
                    )
                    return True

                with ThreadPoolExecutor(max_workers=2) as pool:
                    fut_proc = pool.submit(_do_proc_local)
                    fut_raw = pool.submit(_do_raw_local) if valid_raw_jpegs else None
                    tmp_pq = parquet_path.with_suffix(".tmp.parquet")
                    pq.write_table(table, tmp_pq)
                    tmp_pq.replace(parquet_path)

                    img_stats = fut_proc.result()
                    if fut_raw is not None:
                        try:
                            fut_raw.result()
                        except Exception as raw_exc:
                            logger.warning("原始视频本地编码失败，回退拷贝处理后视频: %s", raw_exc)
                            shutil.copy2(video_path, raw_video_path)
                            raw_duration_s = clean_duration_s
                    else:
                        shutil.copy2(video_path, raw_video_path)

            states_np = np.asarray(states, dtype=np.float32)
            actions_np = np.asarray(actions, dtype=np.float32)
            ep_stats = {
                "observation.state": _vector_stats(states_np),
                "action": _vector_stats(actions_np),
                CAMERA_KEY: img_stats,
                "timestamp": _vector_stats(np.asarray(timestamps, dtype=np.float32)),
                "frame_index": _vector_stats(np.asarray(frame_indices, dtype=np.int64)),
                "episode_index": _vector_stats(np.asarray(episode_indices, dtype=np.int64)),
                "index": _vector_stats(np.asarray(global_indices, dtype=np.int64)),
                "task_index": _vector_stats(np.asarray(task_indices, dtype=np.int64)),
            }

            ep_entry: dict[str, Any] = {
                "episode_index": ep_idx,
                "length": n,
                "session_id": session_id,
                "steps": int(steps),
                "summary": summary,
                "parquet_key": pq_rel,
                "video_key": vid_rel,
                "raw_video_key": raw_vid_rel,
                "raw_duration_s": raw_duration_s,
                "created_at": _utc_now_iso(),
                "stats": ep_stats,
            }
            eps.append(ep_entry)
            reg["episodes"] = eps
            reg["updated_at"] = _utc_now_iso()
            self._sync_lerobot_meta(slug, reg)
            self._write_registry(slug, reg)

            return {
                "episode_index": ep_idx,
                "length": n,
                "duration_s": clean_duration_s,
                "raw_duration_s": raw_duration_s,
                "video_url": f"/api/datasets/{slug}/episodes/{ep_idx}/video?track=processed",
                "raw_video_url": f"/api/datasets/{slug}/episodes/{ep_idx}/video?track=raw",
                "has_raw_video": True,
                "has_depth": False,
            }

    def delete_episode(self, slug: str, episode_index: int) -> dict[str, Any]:
        """删除单条 Episode 并无缝重排后续索引（保证 LeRobot index 严格连续）。"""
        with self._lock:
            reg = self._read_registry(slug)
            eps: list[dict[str, Any]] = list(reg.get("episodes", []))
            if episode_index < 0 or episode_index >= len(eps):
                raise IndexError(f"Episode #{episode_index} 不存在")

            use_db = self._use_db()
            cli = self._require_cloud() if use_db else None

            if use_db:
                cli.delete(self.episode_parquet_rel(slug, episode_index))
                cli.delete(self.episode_video_rel(slug, episode_index))
                old_raw_rel = self.episode_raw_video_rel(slug, episode_index)
                if cli.exists(old_raw_rel):
                    cli.delete(old_raw_rel)
                old_d_rel = self.episode_depth_video_rel(slug, episode_index)
                if cli.exists(old_d_rel):
                    cli.delete(old_d_rel)
            else:
                self.episode_parquet_path(slug, episode_index).unlink(missing_ok=True)
                self.episode_video_path(slug, episode_index).unlink(missing_ok=True)
                self.episode_raw_video_path(slug, episode_index).unlink(missing_ok=True)
                self.episode_depth_video_path(slug, episode_index).unlink(missing_ok=True)

            running_index = sum(int(e["length"]) for e in eps[:episode_index])
            new_eps = list(eps[:episode_index])
            for old_idx in range(episode_index + 1, len(eps)):
                new_idx = old_idx - 1
                entry = dict(eps[old_idx])
                length = int(entry["length"])
                new_ep_col = pa.array([new_idx] * length, type=pa.int64())
                new_global_col = pa.array(list(range(running_index, running_index + length)), type=pa.int64())

                if use_db:
                    old_pq_rel = self.episode_parquet_rel(slug, old_idx)
                    new_pq_rel = self.episode_parquet_rel(slug, new_idx)
                    if cli.exists(old_pq_rel):
                        raw = cli.get_bytes(old_pq_rel)
                        tbl = pq.read_table(pa.BufferReader(raw))
                        tbl = tbl.set_column(tbl.schema.get_field_index("episode_index"), "episode_index", new_ep_col)
                        tbl = tbl.set_column(tbl.schema.get_field_index("index"), "index", new_global_col)
                        cli.put_bytes(new_pq_rel, _table_to_parquet_bytes(tbl))
                        if old_pq_rel != new_pq_rel:
                            cli.delete(old_pq_rel)

                    old_vid_rel = self.episode_video_rel(slug, old_idx)
                    new_vid_rel = self.episode_video_rel(slug, new_idx)
                    if old_vid_rel != new_vid_rel and cli.exists(old_vid_rel):
                        cli.copy_object(old_vid_rel, new_vid_rel)
                        cli.delete(old_vid_rel)

                    old_raw_rel = self.episode_raw_video_rel(slug, old_idx)
                    new_raw_rel = self.episode_raw_video_rel(slug, new_idx)
                    if old_raw_rel != new_raw_rel and cli.exists(old_raw_rel):
                        cli.copy_object(old_raw_rel, new_raw_rel)
                        cli.delete(old_raw_rel)
                    if entry.get("raw_video_key"):
                        entry["raw_video_key"] = new_raw_rel

                    old_d_rel = self.episode_depth_video_rel(slug, old_idx)
                    new_d_rel = self.episode_depth_video_rel(slug, new_idx)
                    if old_d_rel != new_d_rel and cli.exists(old_d_rel):
                        cli.copy_object(old_d_rel, new_d_rel)
                        cli.delete(old_d_rel)
                    if entry.get("depth_video_key"):
                        entry["depth_video_key"] = new_d_rel

                    entry["parquet_key"] = new_pq_rel
                    entry["video_key"] = new_vid_rel
                else:
                    old_pq = self.episode_parquet_path(slug, old_idx)
                    new_pq = self.episode_parquet_path(slug, new_idx)
                    new_pq.parent.mkdir(parents=True, exist_ok=True)
                    if old_pq.is_file():
                        tbl = pq.read_table(old_pq)
                        tbl = tbl.set_column(tbl.schema.get_field_index("episode_index"), "episode_index", new_ep_col)
                        tbl = tbl.set_column(tbl.schema.get_field_index("index"), "index", new_global_col)
                        tmp_pq = new_pq.with_suffix(".tmp.parquet")
                        pq.write_table(tbl, tmp_pq)
                        tmp_pq.replace(new_pq)
                        if old_pq != new_pq:
                            old_pq.unlink(missing_ok=True)

                    old_vid = self.episode_video_path(slug, old_idx)
                    new_vid = self.episode_video_path(slug, new_idx)
                    new_vid.parent.mkdir(parents=True, exist_ok=True)
                    if old_vid.is_file() and old_vid != new_vid:
                        old_vid.replace(new_vid)

                    old_rvid = self.episode_raw_video_path(slug, old_idx)
                    new_rvid = self.episode_raw_video_path(slug, new_idx)
                    new_rvid.parent.mkdir(parents=True, exist_ok=True)
                    if old_rvid.is_file() and old_rvid != new_rvid:
                        old_rvid.replace(new_rvid)
                    if entry.get("raw_video_key"):
                        entry["raw_video_key"] = self.episode_raw_video_rel(slug, new_idx)

                    old_dvid = self.episode_depth_video_path(slug, old_idx)
                    new_dvid = self.episode_depth_video_path(slug, new_idx)
                    new_dvid.parent.mkdir(parents=True, exist_ok=True)
                    if old_dvid.is_file() and old_dvid != new_dvid:
                        old_dvid.replace(new_dvid)
                    if entry.get("depth_video_key"):
                        entry["depth_video_key"] = self.episode_depth_video_rel(slug, new_idx)

                entry["episode_index"] = new_idx
                if isinstance(entry.get("stats"), dict):
                    entry["stats"] = dict(entry["stats"])
                    entry["stats"]["episode_index"] = _vector_stats(np.asarray([new_idx] * length, dtype=np.int64))
                    entry["stats"]["index"] = _vector_stats(
                        np.asarray(list(range(running_index, running_index + length)), dtype=np.int64)
                    )
                new_eps.append(entry)
                running_index += length

            reg["episodes"] = new_eps
            reg["updated_at"] = _utc_now_iso()
            self._sync_lerobot_meta(slug, reg)
            self._write_registry(slug, reg)
            return self._public_summary(reg, include_episodes=True)

    def get_episode_video_target(
        self,
        slug: str,
        episode_index: int,
        *,
        track: str = "processed",
    ) -> dict[str, Any]:
        """返回视频播放目标：支持 track='processed'（处理后）与 track='raw'（原始视频）。"""
        clean = self._validate_slug(slug)
        norm_track = (track or "processed").strip().lower()
        if norm_track not in ("processed", "raw"):
            raise ValueError(f"不支持的视频轨类型: {track}（仅支持 processed 或 raw）")
        if self._use_db():
            if episode_index < 0:
                raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
            repo = self._db_repo()
            if hasattr(repo, "get_episode"):
                ep = repo.get_episode(clean, episode_index)
                if ep is None:
                    raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
            else:
                reg = self._read_registry(clean, include_episodes=True, include_stats=False)
                eps = reg.get("episodes", [])
                if episode_index >= len(eps):
                    raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
            cli = self._require_cloud()
            if norm_track == "raw":
                vid_rel = self.episode_raw_video_rel(clean, episode_index)
                if not cli.exists(vid_rel):
                    # 兜底：若极少数旧记录尚未迁移，平滑回退到处理后视频
                    fallback_rel = self.episode_video_rel(clean, episode_index)
                    if not cli.exists(fallback_rel):
                        raise FileNotFoundError(f"云端未找到 Episode #{episode_index} 原始视频文件")
                    vid_rel = fallback_rel
            else:
                vid_rel = self.episode_video_rel(clean, episode_index)
                if not cli.exists(vid_rel):
                    raise FileNotFoundError(f"云端未找到 Episode #{episode_index} 视频文件")
            url = cli.presign_get_url(vid_rel)
            return {"mode": "url", "url": url}
        if norm_track == "raw":
            vid_path = self.episode_raw_video_path(clean, episode_index)
            if not vid_path.is_file():
                fallback_path = self.episode_video_path(clean, episode_index)
                if not fallback_path.is_file():
                    raise FileNotFoundError(f"Episode #{episode_index} 原始视频不存在")
                vid_path = fallback_path
        else:
            vid_path = self.episode_video_path(clean, episode_index)
            if not vid_path.is_file():
                raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
        return {"mode": "file", "path": vid_path}

    def upload_global_video(self, slug: str, src_path: Path) -> dict[str, Any]:
        """上传并规范化数据集的全局视角视频（仅用于展示，绝不进入 ACT 训练集）。"""
        clean = self._validate_slug(slug)
        with self._lock:
            reg = self._read_registry(clean)
            with tempfile.TemporaryDirectory(prefix=f"so101_global_{clean}_") as tmp_dir_str:
                out_mp4 = Path(tmp_dir_str) / GLOBAL_VIDEO_FILENAME
                normalize_uploaded_video_to_mp4(src_path, out_mp4)
                if self._use_db():
                    cli = self._require_cloud()
                    rel = self.global_video_rel(clean)
                    cli.put_file(rel, out_mp4, content_type="video/mp4")
                    reg["global_video_key"] = rel
                else:
                    dst = self.global_video_path(clean)
                    dst.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(out_mp4, dst)
                    reg["global_video_key"] = f"videos/{GLOBAL_VIDEO_DIR}/{GLOBAL_VIDEO_FILENAME}"
            reg["updated_at"] = _utc_now_iso()
            self._write_registry(clean, reg)
            return self._public_summary(reg, include_episodes=True)

    def delete_global_video(self, slug: str) -> dict[str, Any]:
        """删除数据集的全局视角视频。"""
        clean = self._validate_slug(slug)
        with self._lock:
            reg = self._read_registry(clean)
            if self._use_db():
                cli = self._require_cloud()
                rel = str(reg.get("global_video_key") or "") or self.global_video_rel(clean)
                try:
                    cli.delete(rel)
                except Exception:
                    pass
            else:
                self.global_video_path(clean).unlink(missing_ok=True)
            reg["global_video_key"] = ""
            reg["updated_at"] = _utc_now_iso()
            self._write_registry(clean, reg)
            return self._public_summary(reg, include_episodes=True)

    def get_global_video_target(self, slug: str) -> dict[str, Any]:
        """返回全局视角视频播放目标（OSS 临时签名链接或本地文件）。"""
        clean = self._validate_slug(slug)
        reg = self._read_registry(clean)
        if self._use_db():
            cli = self._require_cloud()
            rel = str(reg.get("global_video_key") or "") or self.global_video_rel(clean)
            if not cli.exists(rel):
                raise FileNotFoundError("该数据集尚未上传全局视角视频")
            return {"mode": "url", "url": cli.presign_get_url(rel)}
        vid_path = self.global_video_path(clean)
        if not vid_path.is_file():
            raise FileNotFoundError("该数据集尚未上传全局视角视频")
        return {"mode": "file", "path": vid_path}

    def read_episode_trajectory(self, slug: str, episode_index: int) -> dict[str, Any]:
        """读取指定 Episode 的 state / action 序列与 fps（供真机开环 Replay 与抽检）。"""
        with self._lock:
            reg = self._read_registry(slug)
            fps = int(reg.get("fps", DEFAULT_FPS))
            if self._use_db():
                cli = self._require_cloud()
                pq_rel = self.episode_parquet_rel(slug, episode_index)
                raw = cli.get_bytes(pq_rel)
                tbl = pq.read_table(pa.BufferReader(raw))
            else:
                pq_path = self.episode_parquet_path(slug, episode_index)
                if not pq_path.is_file():
                    raise FileNotFoundError(f"未找到 Episode #{episode_index} 轨迹文件")
                tbl = pq.read_table(pq_path)
            states = tbl.column("observation.state").to_pylist()
            actions = tbl.column("action").to_pylist()
            timestamps = tbl.column("timestamp").to_pylist()
            return {
                "slug": slug,
                "episode_index": episode_index,
                "fps": fps,
                "length": len(states),
                "states": states,
                "actions": actions,
                "timestamps": timestamps,
            }

    def validate_dataset(self, slug: str) -> dict[str, Any]:
        """对指定数据集执行 LeRobot v2.1 格式完整性校验与轨迹体检，返回结构化质检报告。"""
        return validate_dataset_store(self, slug)

    def build_export_tar_gz(self, slug: str, *, version: str = "v2.1") -> Path:
        """将数据集按指定 LeRobot 格式（v2.1 或 v3.0）打包为一次性临时 .tar.gz（调用方下载后自动清理）。"""
        return build_export_tar_gz_store(self, slug, version=version)


dataset_store = DatasetStore()
