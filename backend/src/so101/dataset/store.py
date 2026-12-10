"""LeRobot Dataset v2.1 仓库管理：PostgreSQL 结构化元数据 + S3/OSS 对象存储（保留显式本地目录模式供单元测试）。

辅助能力已按职责拆分至：
- `media.py`：视频转码、Parquet 序列化与 LeRobot 元数据文件生成
- `quality.py`：数据集格式校验、轨迹体检告警与 v2.1/v3.0 归档导出
"""
from __future__ import annotations

import json
import logging
import shutil
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from so101.core.auth import DEFAULT_PRIMARY_USER_ID, get_current_user_id
from so101.dataset.media import (
    DATASET_VIDEO_CRF,
    DATASET_VIDEO_PRESET,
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
    ROBOT_TYPE,
    RecordedFrame,
    build_lerobot_info,
    compute_actions,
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

    def episode_depth_video_rel(self, slug: str, episode_index: int) -> str:
        chunk = self._episode_chunk(episode_index)
        return f"{self.dataset_prefix(slug)}/videos/chunk-{chunk:03d}/{DEPTH_CAMERA_KEY}/episode_{episode_index:06d}.mp4"

    def _read_registry(self, slug: str) -> dict[str, Any]:
        clean = self._validate_slug(slug)
        if self._use_db():
            reg = self._db_repo().get(clean)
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
            for rel, content in files.items():
                cli.put_text(f"{prefix}/{rel}", content)
            return
        ds_dir = self.dataset_dir(slug)
        for rel, content in files.items():
            target = ds_dir / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content, encoding="utf-8")

    def _display_path(self, reg: dict[str, Any]) -> str:
        if self._use_db():
            prefix = str(reg.get("storage_prefix") or self.dataset_prefix(reg["slug"]))
            cli = self._cloud()
            if cli is not None:
                return f"oss://{cli.bucket}/{cli.full_key(prefix)}"
            cfg = load_storage_config()
            bucket = cfg.get("bucket") or "oss"
            return f"oss://{bucket}/{prefix}"
        return str(self.dataset_dir(reg["slug"]))

    def _public_summary(self, reg: dict[str, Any], *, include_episodes: bool = False) -> dict[str, Any]:
        eps = reg.get("episodes", [])
        fps = int(reg.get("fps", DEFAULT_FPS))
        total_frames = sum(int(e.get("length", 0)) for e in eps)
        out: dict[str, Any] = {
            "slug": reg["slug"],
            "name": reg["name"],
            "task": reg["task"],
            "fps": fps,
            "target_episodes": int(reg.get("target_episodes", 50)),
            "only_clean_success": bool(reg.get("only_clean_success", True)),
            "auto_return_scan": bool(reg.get("auto_return_scan", True)),
            "max_clean_steps": int(reg.get("max_clean_steps", 8)),
            "total_episodes": len(eps),
            "total_frames": total_frames,
            "total_duration_s": round(total_frames / max(fps, 1), 1),
            "created_at": reg.get("created_at", ""),
            "updated_at": reg.get("updated_at", ""),
            "path": self._display_path(reg),
            "storage_backend": "oss" if self._use_db() else "local",
            "codebase_version": LEROBOT_CODEBASE_VERSION,
        }
        if include_episodes:
            out["episodes"] = [
                {
                    "episode_index": int(e["episode_index"]),
                    "length": int(e["length"]),
                    "duration_s": round(int(e["length"]) / max(fps, 1), 2),
                    "session_id": e.get("session_id", ""),
                    "steps": int(e.get("steps", 0)),
                    "summary": e.get("summary", ""),
                    "created_at": e.get("created_at", ""),
                    "video_url": f"/api/datasets/{reg['slug']}/episodes/{int(e['episode_index'])}/video",
                }
                for e in eps
            ]
        return out

    def list_datasets(self) -> list[dict[str, Any]]:
        with self._lock:
            if self._use_db():
                return [
                    self._public_summary(reg, include_episodes=False)
                    for reg in self._db_repo().list_all()
                ]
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

    def get_dataset(self, slug: str) -> dict[str, Any]:
        with self._lock:
            reg = self._read_registry(slug)
            return self._public_summary(reg, include_episodes=True)

    def create_dataset(
        self,
        *,
        name: str,
        task: str,
        slug: str | None = None,
        target_episodes: int = 50,
        only_clean_success: bool = True,
        auto_return_scan: bool = True,
        max_clean_steps: int = 8,
        fps: int = DEFAULT_FPS,
    ) -> dict[str, Any]:
        clean_name = name.strip()
        clean_task = task.strip()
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
                "fps": max(10, min(60, int(fps))),
                "target_episodes": max(1, min(10000, int(target_episodes))),
                "only_clean_success": bool(only_clean_success),
                "auto_return_scan": bool(auto_return_scan),
                "max_clean_steps": max(2, min(20, int(max_clean_steps))),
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
        target_episodes: int | None = None,
        only_clean_success: bool | None = None,
        auto_return_scan: bool | None = None,
        max_clean_steps: int | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            reg = self._read_registry(slug)
            if name is not None and name.strip():
                reg["name"] = name.strip()
            if task is not None and task.strip():
                reg["task"] = task.strip()
            if target_episodes is not None:
                reg["target_episodes"] = max(1, min(10000, int(target_episodes)))
            if only_clean_success is not None:
                reg["only_clean_success"] = bool(only_clean_success)
            if auto_return_scan is not None:
                reg["auto_return_scan"] = bool(auto_return_scan)
            if max_clean_steps is not None:
                reg["max_clean_steps"] = max(2, min(20, int(max_clean_steps)))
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

            if self._use_db():
                cli = self._require_cloud()
                with tempfile.TemporaryDirectory(prefix="so101_ep_") as tmp_dir:
                    tmp_mp4 = Path(tmp_dir) / f"episode_{ep_idx:06d}.mp4"
                    img_stats = _encode_mp4_from_jpegs(
                        [f.jpeg_bytes for f in frames],
                        tmp_mp4,
                        fps=fps,
                        width=IMAGE_WIDTH,
                        height=IMAGE_HEIGHT,
                    )
                    cli.put_file(vid_rel, tmp_mp4, content_type="video/mp4")
                cli.put_bytes(pq_rel, _table_to_parquet_bytes(table), content_type="application/octet-stream")
            else:
                video_path = self.episode_video_path(slug, ep_idx)
                img_stats = _encode_mp4_from_jpegs(
                    [f.jpeg_bytes for f in frames],
                    video_path,
                    fps=fps,
                    width=IMAGE_WIDTH,
                    height=IMAGE_HEIGHT,
                )
                parquet_path = self.episode_parquet_path(slug, ep_idx)
                parquet_path.parent.mkdir(parents=True, exist_ok=True)
                tmp_pq = parquet_path.with_suffix(".tmp.parquet")
                pq.write_table(table, tmp_pq)
                tmp_pq.replace(parquet_path)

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
                "duration_s": round(n / max(fps, 1), 2),
                "video_url": f"/api/datasets/{slug}/episodes/{ep_idx}/video",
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
                old_d_rel = self.episode_depth_video_rel(slug, episode_index)
                if cli.exists(old_d_rel):
                    cli.delete(old_d_rel)
            else:
                self.episode_parquet_path(slug, episode_index).unlink(missing_ok=True)
                self.episode_video_path(slug, episode_index).unlink(missing_ok=True)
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

    def get_episode_video_target(self, slug: str, episode_index: int) -> dict[str, Any]:
        """返回视频播放目标：云端模式返回签名直链 URL，本地测试模式返回文件路径。"""
        clean = self._validate_slug(slug)
        if self._use_db():
            reg = self._read_registry(clean)
            eps = reg.get("episodes", [])
            if episode_index < 0 or episode_index >= len(eps):
                raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
            cli = self._require_cloud()
            vid_rel = self.episode_video_rel(clean, episode_index)
            if not cli.exists(vid_rel):
                raise FileNotFoundError(f"云端未找到 Episode #{episode_index} 视频文件")
            url = cli.presign_get_url(vid_rel)
            return {"mode": "url", "url": url}
        vid_path = self.episode_video_path(clean, episode_index)
        if not vid_path.is_file():
            raise FileNotFoundError(f"Episode #{episode_index} 视频不存在")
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
