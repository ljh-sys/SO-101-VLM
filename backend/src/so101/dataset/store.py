"""LeRobot Dataset v2.1 本地存储、Parquet/MP4 写入、删除重排、体检与打包导出。"""
from __future__ import annotations

import io
import json
import logging
import math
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
    DATASETS_ROOT,
    DEFAULT_FPS,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    JOINT_NAMES,
    LEROBOT_CODEBASE_VERSION,
    REGISTRY_ROOT,
    ROBOT_TYPE,
    RecordedFrame,
    build_lerobot_info,
    compute_actions,
)
from so101.repositories import settings_repo

logger = logging.getLogger(__name__)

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
        "veryfast",
        "-crf",
        "20",
        "-g",
        str(int(fps)),
        "-movflags",
        "+faststart",
        str(tmp_out),
    ]

    n = len(jpeg_frames)
    # 最多均匀抽 64 帧计算图像归一化统计量，兼顾速度与精度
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

    stack = np.stack(sampled_pixels, axis=0)  # (S, H', W', 3)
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
    """计算 (N, D) 或 (N,) 数值特征的 LeRobot stats。"""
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


def _export_calibration_snapshot() -> dict[str, Any]:
    """导出当前标定参数快照，随数据集一并交付。"""
    snapshot: dict[str, Any] = {
        "captured_at": _utc_now_iso(),
        "robot_type": ROBOT_TYPE,
        "joint_names": list(JOINT_NAMES),
        "units": {
            "shoulder_pan..wrist_roll": "deg (URDF calibrated)",
            "gripper": "percent [0=closed, 100=open]",
        },
    }
    for key in ("arm_view_calibration", "end_effector_calibration_json", "handeye_calibration_json", "camera_lock_controls_json"):
        raw = settings_repo.get(key)
        if raw:
            try:
                snapshot[key] = json.loads(raw)
            except Exception:
                snapshot[key] = raw
    return snapshot


class DatasetStore:
    """线程安全的 LeRobot Dataset v2.1 本地仓库管理器。"""

    def __init__(self, root: Path | None = None) -> None:
        self._root = Path(root) if root is not None else DATASETS_ROOT
        self._registry_root = self._root / ".registry"
        self._lock = threading.RLock()

    @property
    def root(self) -> Path:
        return self._root

    def _ensure_roots(self) -> None:
        self._root.mkdir(parents=True, exist_ok=True)
        self._registry_root.mkdir(parents=True, exist_ok=True)

    def _validate_slug(self, slug: str) -> str:
        if not slug or not _SLUG_RE.fullmatch(slug):
            raise ValueError(f"非法数据集标识: {slug!r}（仅允许字母/数字/下划线/短横线）")
        return slug

    def dataset_dir(self, slug: str) -> Path:
        return self._root / self._validate_slug(slug)

    def _registry_path(self, slug: str) -> Path:
        return self._registry_root / f"{self._validate_slug(slug)}.json"

    def _read_registry(self, slug: str) -> dict[str, Any]:
        p = self._registry_path(slug)
        if not p.is_file():
            raise FileNotFoundError(f"数据集 {slug} 不存在")
        return json.loads(p.read_text(encoding="utf-8"))

    def _write_registry(self, slug: str, reg: dict[str, Any]) -> None:
        self._ensure_roots()
        p = self._registry_path(slug)
        tmp = p.with_suffix(".tmp.json")
        tmp.write_text(json.dumps(reg, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(p)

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

    def _write_dataset_readme(self, slug: str, reg: dict[str, Any]) -> None:
        ds_dir = self.dataset_dir(slug)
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
        (ds_dir / "README.md").write_text("\n".join(lines), encoding="utf-8")

    def _sync_lerobot_meta(self, slug: str, reg: dict[str, Any]) -> None:
        """根据 registry 重写全部 LeRobot v2.1 meta 文件，确保完全自洽。"""
        ds_dir = self.dataset_dir(slug)
        meta_dir = ds_dir / "meta"
        meta_dir.mkdir(parents=True, exist_ok=True)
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
        )
        (meta_dir / "info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
        (meta_dir / "tasks.jsonl").write_text(
            json.dumps({"task_index": 0, "task": task_text}, ensure_ascii=False) + "\n",
            encoding="utf-8",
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
        (meta_dir / "episodes.jsonl").write_text(
            ("\n".join(ep_lines) + "\n") if ep_lines else "",
            encoding="utf-8",
        )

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
        (meta_dir / "episodes_stats.jsonl").write_text(
            ("\n".join(stats_lines) + "\n") if stats_lines else "",
            encoding="utf-8",
        )

        (ds_dir / "calibration_snapshot.json").write_text(
            json.dumps(_export_calibration_snapshot(), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        self._write_dataset_readme(slug, reg)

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
            "path": str(self.dataset_dir(reg["slug"])),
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
            self._ensure_roots()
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
            self._ensure_roots()
            if self._registry_path(final_slug).exists():
                # 若自动生成同名，追加时间戳防冲突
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
                "created_at": now,
                "updated_at": now,
                "episodes": [],
            }
            ds_dir = self.dataset_dir(final_slug)
            (ds_dir / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
            (ds_dir / "videos" / "chunk-000" / CAMERA_KEY).mkdir(parents=True, exist_ok=True)
            self._write_registry(final_slug, reg)
            self._sync_lerobot_meta(final_slug, reg)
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
            self._write_registry(slug, reg)
            self._sync_lerobot_meta(slug, reg)
            return self._public_summary(reg, include_episodes=True)

    def delete_dataset(self, slug: str) -> None:
        with self._lock:
            self._validate_slug(slug)
            reg_p = self._registry_path(slug)
            ds_dir = self.dataset_dir(slug)
            if not reg_p.exists() and not ds_dir.exists():
                raise FileNotFoundError(f"数据集 {slug} 不存在")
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
        """将通过门禁审核的成功 Episode 原子落盘为标准 LeRobot v2.1 Parquet + MP4 + Meta。"""
        if not frames:
            raise ValueError("无法入库空帧列表")

        with self._lock:
            reg = self._read_registry(slug)
            fps = int(reg.get("fps", DEFAULT_FPS))
            eps: list[dict[str, Any]] = reg.get("episodes", [])
            ep_idx = len(eps)
            global_start = sum(int(e["length"]) for e in eps)
            n = len(frames)

            states = [f.state for f in frames]
            g_goals = [f.gripper_goal_pct for f in frames]
            actions = compute_actions(states, g_goals)

            # 严格等间隔时间戳（与 30fps 视频帧一一对应）
            timestamps = [np.float32(i / float(fps)) for i in range(n)]
            frame_indices = list(range(n))
            episode_indices = [ep_idx] * n
            global_indices = list(range(global_start, global_start + n))
            task_indices = [0] * n

            # 1. 编码标准 H.264 MP4 并计算图像统计量
            video_path = self.episode_video_path(slug, ep_idx)
            img_stats = _encode_mp4_from_jpegs(
                [f.jpeg_bytes for f in frames],
                video_path,
                fps=fps,
                width=IMAGE_WIDTH,
                height=IMAGE_HEIGHT,
            )

            # 2. 写入标准 LeRobot Parquet
            parquet_path = self.episode_parquet_path(slug, ep_idx)
            parquet_path.parent.mkdir(parents=True, exist_ok=True)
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
            tmp_pq = parquet_path.with_suffix(".tmp.parquet")
            pq.write_table(table, tmp_pq)
            tmp_pq.replace(parquet_path)

            # 3. 计算 episode_stats（LeRobot v2.1 ACT 归一化必需）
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
                "created_at": _utc_now_iso(),
                "stats": ep_stats,
            }
            eps.append(ep_entry)
            reg["episodes"] = eps
            reg["updated_at"] = _utc_now_iso()
            self._write_registry(slug, reg)
            self._sync_lerobot_meta(slug, reg)

            return {
                "episode_index": ep_idx,
                "length": n,
                "duration_s": round(n / max(fps, 1), 2),
                "video_url": f"/api/datasets/{slug}/episodes/{ep_idx}/video",
            }

    def delete_episode(self, slug: str, episode_index: int) -> dict[str, Any]:
        """删除单条 Episode 并无缝重排后续索引（保证 LeRobot index 严格连续）。"""
        with self._lock:
            reg = self._read_registry(slug)
            eps: list[dict[str, Any]] = list(reg.get("episodes", []))
            if episode_index < 0 or episode_index >= len(eps):
                raise IndexError(f"Episode #{episode_index} 不存在")

            # 先删除目标文件
            pq_target = self.episode_parquet_path(slug, episode_index)
            vid_target = self.episode_video_path(slug, episode_index)
            pq_target.unlink(missing_ok=True)
            vid_target.unlink(missing_ok=True)

            # 后续 Episode 顺序前移 1 位并重写 Parquet 内的 episode_index / index 列
            running_index = sum(int(e["length"]) for e in eps[:episode_index])
            new_eps = list(eps[:episode_index])
            for old_idx in range(episode_index + 1, len(eps)):
                new_idx = old_idx - 1
                entry = dict(eps[old_idx])
                length = int(entry["length"])

                old_pq = self.episode_parquet_path(slug, old_idx)
                new_pq = self.episode_parquet_path(slug, new_idx)
                new_pq.parent.mkdir(parents=True, exist_ok=True)
                if old_pq.is_file():
                    tbl = pq.read_table(old_pq)
                    new_ep_col = pa.array([new_idx] * length, type=pa.int64())
                    new_global_col = pa.array(list(range(running_index, running_index + length)), type=pa.int64())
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
            self._write_registry(slug, reg)
            self._sync_lerobot_meta(slug, reg)
            return self._public_summary(reg, include_episodes=True)

    def read_episode_trajectory(self, slug: str, episode_index: int) -> dict[str, Any]:
        """读取指定 Episode 的 state / action 序列与 fps（供真机开环 Replay 与抽检）。"""
        with self._lock:
            reg = self._read_registry(slug)
            fps = int(reg.get("fps", DEFAULT_FPS))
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
            ds_dir = self.dataset_dir(slug)
            meta_dir = ds_dir / "meta"
            issues: list[str] = []
            warnings: list[str] = []

            for req_file in ("info.json", "tasks.jsonl", "episodes.jsonl", "episodes_stats.jsonl"):
                if not (meta_dir / req_file).is_file():
                    issues.append(f"缺少元数据文件 meta/{req_file}")

            info: dict[str, Any] = {}
            if (meta_dir / "info.json").is_file():
                try:
                    info = json.loads((meta_dir / "info.json").read_text(encoding="utf-8"))
                    if info.get("codebase_version") != LEROBOT_CODEBASE_VERSION:
                        warnings.append(f"codebase_version={info.get('codebase_version')} 与期望 v2.1 不一致")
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
                pq_p = self.episode_parquet_path(slug, idx)
                vid_p = self.episode_video_path(slug, idx)
                if not pq_p.is_file():
                    issues.append(f"Episode #{idx:03d} 缺少 Parquet 文件")
                    continue
                if not vid_p.is_file() or vid_p.stat().st_size < 1024:
                    issues.append(f"Episode #{idx:03d} 缺少有效 MP4 视频文件")

                try:
                    tbl = pq.read_table(pq_p)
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

    def build_export_tar_gz(self, slug: str) -> Path:
        """将纯 LeRobot v2.1 目录打包为临时 .tar.gz 归档文件以供下载交付。"""
        with self._lock:
            self._read_registry(slug)
            ds_dir = self.dataset_dir(slug)
            if not ds_dir.is_dir():
                raise FileNotFoundError(f"数据集目录不存在: {ds_dir}")
            export_dir = Path(tempfile.gettempdir()) / "so101_dataset_exports"
            export_dir.mkdir(parents=True, exist_ok=True)
            archive_path = export_dir / f"{slug}_lerobot_v2.1.tar.gz"
            tmp_archive = archive_path.with_suffix(".tmp.tar.gz")
            with tarfile.open(tmp_archive, "w:gz") as tar:
                tar.add(ds_dir, arcname=slug)
            tmp_archive.replace(archive_path)
            return archive_path


dataset_store = DatasetStore()
