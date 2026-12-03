"""LeRobot Dataset v2.1 仓库管理：PostgreSQL 结构化元数据 + S3/OSS 对象存储（保留显式本地目录模式供单元测试）。"""
from __future__ import annotations

import io
import json
import logging
import re
import shutil
import subprocess
import tarfile
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image

from so101.dataset.schema import (
    CAMERA_KEY,
    CHUNKS_SIZE,
    DEPTH_CAMERA_KEY,
    DATASETS_ROOT,
    DEFAULT_FPS,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    JOINT_NAMES,
    LEROBOT_CODEBASE_VERSION,
    ROBOT_TYPE,
    RecordedFrame,
    build_lerobot_info,
    compute_actions,
)
from so101.core.auth import DEFAULT_PRIMARY_USER_ID, get_current_user_id
from so101.repositories import DatasetRepository, dataset_repo, settings_repo
from so101.storage import ObjectStorageError, get_object_storage, load_storage_config

logger = logging.getLogger(__name__)

# 数采视频编码参数（对齐 LeRobot 官方标准并略高画质）：
# - 保持 640x480 + libx264 + yuv420p + 1s GOP（兼容现有 ACT ResNet-18 输入、训练随机抽帧与浏览器直播）；
# - 由原先 veryfast + crf=20 调优为 medium + crf=27（高于 LeRobot 默认 crf=30），体积缩减约 60%~75%，
#   滤除无意义的摄像头传感高频噪点，边缘/颜色几何信息无损，不影响 ACT 策略训练精度。
DATASET_VIDEO_PRESET = "medium"
DATASET_VIDEO_CRF = 27

_SLUG_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$")


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S")


def _slugify(name: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_-]+", "_", name.strip()).strip("_-")
    if not cleaned:
        cleaned = f"so101_act_{int(time.time())}"
    if not cleaned[0].isalnum():
        cleaned = "d_" + cleaned
    return cleaned[:64]


def _get_ffmpeg_exe() -> str:
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    import imageio_ffmpeg

    return imageio_ffmpeg.get_ffmpeg_exe()


def _decode_rgb_frame(jpeg_bytes: bytes, width: int, height: int) -> np.ndarray:
    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        rgb = img.convert("RGB")
        if rgb.size != (width, height):
            rgb = rgb.resize((width, height), Image.Resampling.BILINEAR)
        return np.asarray(rgb, dtype=np.uint8)


def _encode_mp4_from_jpegs(
    jpeg_frames: list[bytes],
    out_path: Path,
    *,
    fps: int = DEFAULT_FPS,
    width: int = IMAGE_WIDTH,
    height: int = IMAGE_HEIGHT,
    crf: int = DATASET_VIDEO_CRF,
    preset: str = DATASET_VIDEO_PRESET,
) -> dict[str, Any]:
    """将 JPEG 序列编码为标准 H.264 yuv420p MP4，并顺带计算 LeRobot 图像统计量 (3,1,1)。"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg_exe = _get_ffmpeg_exe()
    tmp_out = out_path.with_suffix(".tmp.mp4")

    cmd = [
        ffmpeg_exe,
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-vcodec",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{width}x{height}",
        "-r",
        str(int(fps)),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-preset",
        str(preset),
        "-crf",
        str(int(crf)),
        "-g",
        str(int(fps)),
        "-movflags",
        "+faststart",
        str(tmp_out),
    ]

    n = len(jpeg_frames)
    stat_step = max(1, n // 64)
    sampled_pixels: list[np.ndarray] = []

    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    stderr_out = b""
    try:
        assert proc.stdin is not None
        for idx, jpg in enumerate(jpeg_frames):
            arr = _decode_rgb_frame(jpg, width, height)
            proc.stdin.write(arr.tobytes())
            if idx % stat_step == 0 or idx == n - 1:
                sampled_pixels.append(arr[::4, ::4, :].astype(np.float32) / 255.0)
        proc.stdin.close()
        stderr_out = proc.stderr.read() if proc.stderr is not None else b""
        rc = proc.wait(timeout=60)
        if rc != 0:
            raise RuntimeError(f"ffmpeg 编码 MP4 失败 (code={rc}): {stderr_out.decode('utf-8', 'replace')}")
        tmp_out.replace(out_path)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
        if tmp_out.exists():
            tmp_out.unlink(missing_ok=True)
        raise

    stack = np.stack(sampled_pixels, axis=0)
    c_min = stack.min(axis=(0, 1, 2))
    c_max = stack.max(axis=(0, 1, 2))
    c_mean = stack.mean(axis=(0, 1, 2))
    c_std = stack.std(axis=(0, 1, 2))

    def _to_311(v: np.ndarray) -> list[list[list[float]]]:
        return [[[round(float(x), 6)]] for x in v.tolist()]

    return {
        "min": _to_311(c_min),
        "max": _to_311(c_max),
        "mean": _to_311(c_mean),
        "std": _to_311(c_std),
        "count": [len(sampled_pixels)],
    }


def _vector_stats(arr: np.ndarray) -> dict[str, Any]:
    if arr.ndim == 1:
        arr = arr[:, None]
    return {
        "min": [round(float(x), 6) for x in arr.min(axis=0).tolist()],
        "max": [round(float(x), 6) for x in arr.max(axis=0).tolist()],
        "mean": [round(float(x), 6) for x in arr.mean(axis=0).tolist()],
        "std": [round(float(x), 6) for x in arr.std(axis=0).tolist()],
        "count": [int(arr.shape[0])],
    }


def _parquet_schema() -> pa.Schema:
    return pa.schema(
        [
            pa.field("observation.state", pa.list_(pa.float32(), 6)),
            pa.field("action", pa.list_(pa.float32(), 6)),
            pa.field("timestamp", pa.float32()),
            pa.field("frame_index", pa.int64()),
            pa.field("episode_index", pa.int64()),
            pa.field("index", pa.int64()),
            pa.field("task_index", pa.int64()),
        ]
    )


def _table_to_parquet_bytes(table: pa.Table) -> bytes:
    sink = pa.BufferOutputStream()
    pq.write_table(table, sink)
    return sink.getvalue().to_pybytes()


def _export_calibration_snapshot() -> dict[str, Any]:
    snapshot: dict[str, Any] = {
        "captured_at": _utc_now_iso(),
        "robot_type": ROBOT_TYPE,
        "joint_names": list(JOINT_NAMES),
        "units": {
            "shoulder_pan..wrist_roll": "deg (URDF calibrated)",
            "gripper": "percent [0=closed, 100=open]",
        },
    }
    for key in (
        "arm_view_calibration",
        "end_effector_calibration_json",
        "handeye_calibration_json",
        "camera_lock_controls_json",
    ):
        raw = settings_repo.get(key)
        if raw:
            try:
                snapshot[key] = json.loads(raw)
            except Exception:
                snapshot[key] = raw
    return snapshot


def _render_dataset_readme(slug: str, reg: dict[str, Any]) -> str:
    eps = reg.get("episodes", [])
    total_frames = sum(int(e.get("length", 0)) for e in eps)
    fps = int(reg.get("fps", DEFAULT_FPS))
    lines = [
        f"# {reg['name']} ({slug})",
        "",
        f"- **Format**: LeRobot Dataset `{LEROBOT_CODEBASE_VERSION}` (ACT ready)",
        f"- **Robot**: `{ROBOT_TYPE}` (6-DOF: `{', '.join(JOINT_NAMES)}`)",
        f"- **Task**: `{reg['task']}`",
        f"- **Camera**: Single wrist RGB (`{CAMERA_KEY}`, `{IMAGE_WIDTH}x{IMAGE_HEIGHT}` @ `{fps}fps`, H.264 `yuv420p`)",
        f"- **Episodes**: `{len(eps)}` (`{total_frames}` frames, `{total_frames / max(fps, 1):.1f}s` active motion)",
        f"- **Updated**: `{reg['updated_at']}`",
        "",
        "## Training with LeRobot ACT",
        "```bash",
        "lerobot-train \\",
        f"  --dataset.repo_id=local/{slug} \\",
        f"  --dataset.root=./{slug} \\",
        "  --policy.type=act \\",
        "  --policy.device=cuda",
        "```",
        "",
        "## Notes",
        "- VLM thinking pauses are gated out; only active motion & grasp execution frames are recorded at 30 Hz.",
        "- `observation.state` & `action`: J1..J5 in calibrated degrees (`deg`), J6 gripper in `[0, 100]`%.",
        "- Gripper `action` preserves commanded closing/holding force target to ensure firm grasps.",
        "- Calibration snapshot is included in `calibration_snapshot.json`.",
        "",
    ]
    return "\n".join(lines)


def _render_lerobot_meta_files(slug: str, reg: dict[str, Any]) -> dict[str, str]:
    """生成完整 LeRobot v2.1 meta + calibration_snapshot + README 文本映射（相对数据集根路径）。"""
    eps = reg.get("episodes", [])
    fps = int(reg.get("fps", DEFAULT_FPS))
    task_text = str(reg["task"])
    total_frames = sum(int(e["length"]) for e in eps)

    info = build_lerobot_info(
        total_episodes=len(eps),
        total_frames=total_frames,
        total_tasks=1,
        fps=fps,
        width=IMAGE_WIDTH,
        height=IMAGE_HEIGHT,
        include_depth=bool(reg.get("has_depth") or any(e.get("depth_video_key") for e in eps)),
    )
    ep_lines = [
        json.dumps(
            {
                "episode_index": int(e["episode_index"]),
                "tasks": [task_text],
                "length": int(e["length"]),
            },
            ensure_ascii=False,
        )
        for e in eps
    ]
    stats_lines = [
        json.dumps(
            {
                "episode_index": int(e["episode_index"]),
                "stats": e["stats"],
            },
            ensure_ascii=False,
        )
        for e in eps
        if "stats" in e
    ]
    return {
        "meta/info.json": json.dumps(info, ensure_ascii=False, indent=2),
        "meta/tasks.jsonl": json.dumps({"task_index": 0, "task": task_text}, ensure_ascii=False) + "\n",
        "meta/episodes.jsonl": ("\n".join(ep_lines) + "\n") if ep_lines else "",
        "meta/episodes_stats.jsonl": ("\n".join(stats_lines) + "\n") if stats_lines else "",
        "calibration_snapshot.json": json.dumps(_export_calibration_snapshot(), ensure_ascii=False, indent=2),
        "README.md": _render_dataset_readme(slug, reg),
    }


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
            has_depth_frames = all(bool(f.depth_jpeg_bytes) for f in frames)
            depth_vid_rel = self.episode_depth_video_rel(slug, ep_idx) if has_depth_frames else None
            depth_stats: dict[str, Any] | None = None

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
                    if has_depth_frames and depth_vid_rel is not None:
                        tmp_d_mp4 = Path(tmp_dir) / f"episode_{ep_idx:06d}_depth.mp4"
                        depth_stats = _encode_mp4_from_jpegs(
                            [f.depth_jpeg_bytes for f in frames if f.depth_jpeg_bytes is not None],
                            tmp_d_mp4,
                            fps=fps,
                            width=IMAGE_WIDTH,
                            height=IMAGE_HEIGHT,
                        )
                        cli.put_file(depth_vid_rel, tmp_d_mp4, content_type="video/mp4")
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
                if has_depth_frames:
                    depth_video_path = self.episode_depth_video_path(slug, ep_idx)
                    depth_video_path.parent.mkdir(parents=True, exist_ok=True)
                    depth_stats = _encode_mp4_from_jpegs(
                        [f.depth_jpeg_bytes for f in frames if f.depth_jpeg_bytes is not None],
                        depth_video_path,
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
            if depth_stats is not None:
                ep_stats[DEPTH_CAMERA_KEY] = depth_stats
                reg["has_depth"] = True

            ep_entry: dict[str, Any] = {
                "episode_index": ep_idx,
                "length": n,
                "session_id": session_id,
                "steps": int(steps),
                "summary": summary,
                "parquet_key": pq_rel,
                "video_key": vid_rel,
                **({"depth_video_key": depth_vid_rel} if depth_vid_rel is not None else {}),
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
                "has_depth": bool(has_depth_frames),
                **({"depth_video_key": depth_vid_rel} if depth_vid_rel is not None else {}),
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
        """自动化体检：校验 LeRobot v2.1 元数据、Parquet 数值合法性、索引连续性与 MP4 完整性。"""
        with self._lock:
            reg = self._read_registry(slug)
            use_db = self._use_db()
            cli = self._require_cloud() if use_db else None
            prefix = self.dataset_prefix(slug)
            ds_dir = self.dataset_dir(slug)
            meta_dir = ds_dir / "meta"
            issues: list[str] = []
            warnings: list[str] = []

            for req_file in ("info.json", "tasks.jsonl", "episodes.jsonl", "episodes_stats.jsonl"):
                ok = cli.exists(f"{prefix}/meta/{req_file}") if use_db else (meta_dir / req_file).is_file()
                if not ok:
                    issues.append(f"缺少元数据文件 meta/{req_file}")

            info: dict[str, Any] = {}
            try:
                info_raw = (
                    cli.get_text(f"{prefix}/meta/info.json")
                    if use_db
                    else (meta_dir / "info.json").read_text(encoding="utf-8")
                )
                info = json.loads(info_raw)
                if info.get("codebase_version") != LEROBOT_CODEBASE_VERSION:
                    warnings.append(f"codebase_version={info.get('codebase_version')} 与期望 v2.1 不一致")
            except FileNotFoundError:
                pass
            except Exception as exc:
                issues.append(f"meta/info.json 解析失败: {exc}")

            eps = reg.get("episodes", [])
            if not eps:
                warnings.append("数据集当前为 0 条 Episode，请先采集至少 1 条成功任务")

            expected_global_idx = 0
            checked_frames = 0
            required_cols = {
                "observation.state",
                "action",
                "timestamp",
                "frame_index",
                "episode_index",
                "index",
                "task_index",
            }
            for idx, entry in enumerate(eps):
                if use_db:
                    pq_rel = self.episode_parquet_rel(slug, idx)
                    vid_rel = self.episode_video_rel(slug, idx)
                    pq_head = cli.head(pq_rel)
                    vid_head = cli.head(vid_rel)
                    if pq_head is None:
                        issues.append(f"Episode #{idx:03d} 缺少 Parquet 文件")
                        continue
                    if vid_head is None or int(vid_head.get("size", 0)) < 1024:
                        issues.append(f"Episode #{idx:03d} 缺少有效 MP4 视频文件")
                else:
                    pq_p = self.episode_parquet_path(slug, idx)
                    vid_p = self.episode_video_path(slug, idx)
                    if not pq_p.is_file():
                        issues.append(f"Episode #{idx:03d} 缺少 Parquet 文件")
                        continue
                    if not vid_p.is_file() or vid_p.stat().st_size < 1024:
                        issues.append(f"Episode #{idx:03d} 缺少有效 MP4 视频文件")

                try:
                    if use_db:
                        raw = cli.get_bytes(self.episode_parquet_rel(slug, idx))
                        tbl = pq.read_table(pa.BufferReader(raw))
                    else:
                        tbl = pq.read_table(self.episode_parquet_path(slug, idx))
                    cols = set(tbl.column_names)
                    missing = required_cols - cols
                    if missing:
                        issues.append(f"Episode #{idx:03d} 缺少字段: {sorted(missing)}")
                        continue
                    n = tbl.num_rows
                    if n != int(entry["length"]):
                        issues.append(f"Episode #{idx:03d} 行数 {n} 与元数据 {entry['length']} 不一致")
                    if n < 15:
                        warnings.append(f"Episode #{idx:03d} 帧数偏短 ({n} 帧)")

                    states_np = np.asarray(tbl.column("observation.state").to_pylist(), dtype=np.float32)
                    actions_np = np.asarray(tbl.column("action").to_pylist(), dtype=np.float32)
                    ts_np = np.asarray(tbl.column("timestamp").to_pylist(), dtype=np.float32)
                    g_idx_list = tbl.column("index").to_pylist()
                    ep_idx_list = tbl.column("episode_index").to_pylist()

                    if states_np.shape != (n, 6) or actions_np.shape != (n, 6):
                        issues.append(f"Episode #{idx:03d} state/action 维度非法")
                    if not np.isfinite(states_np).all() or not np.isfinite(actions_np).all():
                        issues.append(f"Episode #{idx:03d} 含 NaN/Inf 非法数值")
                    if n > 1 and np.any(np.diff(ts_np) <= 0):
                        issues.append(f"Episode #{idx:03d} 时间戳非严格递增")
                    if any(x != idx for x in ep_idx_list):
                        issues.append(f"Episode #{idx:03d} episode_index 列不一致")
                    expected_range = list(range(expected_global_idx, expected_global_idx + n))
                    if g_idx_list != expected_range:
                        issues.append(f"Episode #{idx:03d} 全局 index 不连续")
                    expected_global_idx += n
                    checked_frames += n
                except Exception as exc:
                    issues.append(f"Episode #{idx:03d} Parquet 读取失败: {exc}")

            if info and int(info.get("total_frames", -1)) != checked_frames:
                issues.append(f"info.json total_frames={info.get('total_frames')} 与实测 {checked_frames} 不一致")

            return {
                "ok": len(issues) == 0,
                "slug": slug,
                "checked_episodes": len(eps),
                "checked_frames": checked_frames,
                "issues": issues,
                "warnings": warnings,
                "checked_at": _utc_now_iso(),
            }

    def build_export_tar_gz(self, slug: str, *, version: str = "v2.1") -> Path:
        """将数据集按指定 LeRobot 格式（v2.1 或 v3.0）打包为一次性临时 .tar.gz（调用方下载后自动清理）。"""
        fmt = version.strip().lower()
        if fmt in ("v2.1", "2.1", "v21"):
            fmt = "v2.1"
        elif fmt in ("v3.0", "3.0", "v30"):
            fmt = "v3.0"
        else:
            raise ValueError(f"不支持的导出格式版本: {version}（仅支持 v2.1 或 v3.0）")

        with self._lock:
            reg = self._read_registry(slug)
            export_dir = Path(tempfile.gettempdir()) / "so101_dataset_exports"
            export_dir.mkdir(parents=True, exist_ok=True)
            archive_path = export_dir / f"{slug}_{int(time.time() * 1000)}_lerobot_{fmt}.tar.gz"
            tmp_archive = archive_path.with_suffix(".tmp.tar.gz")

            if fmt == "v3.0":
                from so101.dataset.export_v30 import build_v30_dataset_tree

                eps = reg.get("episodes", [])
                if not eps:
                    raise ValueError("数据集当前为 0 条 Episode，请先采集至少 1 条轨迹再导出 v3.0")

                use_db = self._use_db()
                cli = self._require_cloud() if use_db else None
                prefix = self.dataset_prefix(slug)
                with tempfile.TemporaryDirectory(prefix=f"so101_v30_{slug}_") as tmp_dir_str:
                    tmp_root = Path(tmp_dir_str)
                    src_dir = tmp_root / "src"
                    out_dir = tmp_root / slug
                    src_dir.mkdir(parents=True, exist_ok=True)

                    if use_db:
                        assert cli is not None
                        info_raw = cli.get_text(f"{prefix}/meta/info.json")
                        info_v21 = json.loads(info_raw)
                        ep_pqs: list[Path] = []
                        ep_vids: list[Path] = []
                        for idx in range(len(eps)):
                            pq_local = src_dir / f"ep_{idx:06d}.parquet"
                            vid_local = src_dir / f"ep_{idx:06d}.mp4"
                            pq_local.write_bytes(cli.get_bytes(self.episode_parquet_rel(slug, idx)))
                            vid_local.write_bytes(cli.get_bytes(self.episode_video_rel(slug, idx)))
                            ep_pqs.append(pq_local)
                            ep_vids.append(vid_local)
                    else:
                        ds_dir = self.dataset_dir(slug)
                        info_path = ds_dir / "meta" / "info.json"
                        if not info_path.is_file():
                            raise FileNotFoundError(f"缺少元数据文件: {info_path}")
                        info_v21 = json.loads(info_path.read_text(encoding="utf-8"))
                        ep_pqs = [self.episode_parquet_path(slug, idx) for idx in range(len(eps))]
                        ep_vids = [self.episode_video_path(slug, idx) for idx in range(len(eps))]

                    build_v30_dataset_tree(
                        out_root=out_dir,
                        info_v21=info_v21,
                        task_text=str(reg.get("task", "")),
                        episode_entries=eps,
                        episode_parquets=ep_pqs,
                        episode_videos=ep_vids,
                        ffmpeg_exe=_get_ffmpeg_exe(),
                    )
                    with tarfile.open(tmp_archive, "w:gz") as tar:
                        tar.add(out_dir, arcname=slug)

                tmp_archive.replace(archive_path)
                return archive_path

            if self._use_db():
                cli = self._require_cloud()
                prefix = self.dataset_prefix(slug)
                objs = cli.list_objects(prefix)
                if not objs:
                    raise FileNotFoundError(f"云端数据集 {slug} 不存在任何文件")
                with tarfile.open(tmp_archive, "w:gz") as tar:
                    for obj in objs:
                        rel_path = str(obj["rel_path"])
                        inner = rel_path[len(prefix) + 1 :] if rel_path.startswith(prefix + "/") else rel_path
                        data = cli.get_bytes(rel_path)
                        ti = tarfile.TarInfo(name=f"{slug}/{inner}")
                        ti.size = len(data)
                        ti.mtime = int(time.time())
                        tar.addfile(ti, io.BytesIO(data))
            else:
                ds_dir = self.dataset_dir(slug)
                if not ds_dir.is_dir():
                    raise FileNotFoundError(f"数据集目录不存在: {ds_dir}")
                with tarfile.open(tmp_archive, "w:gz") as tar:
                    tar.add(ds_dir, arcname=slug)

            tmp_archive.replace(archive_path)
            return archive_path


dataset_store = DatasetStore()
