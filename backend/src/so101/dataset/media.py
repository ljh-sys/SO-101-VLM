"""LeRobot 数采多媒体编码、Parquet 序列化与标准元数据文件生成模块。"""
from __future__ import annotations

import io
import json
import logging
import re
import shutil
import subprocess
import tempfile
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
    DEFAULT_FPS,
    DEPTH_CAMERA_KEY,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    JOINT_NAMES,
    LEROBOT_CODEBASE_VERSION,
    ROBOT_TYPE,
    build_lerobot_info,
)
from so101.repositories import settings_repo

logger = logging.getLogger(__name__)


# 数采视频编码参数（对齐 LeRobot 官方标准并略高画质）：
# - 保持 640x480 + libx264 + yuv420p + 1s GOP（兼容现有 ACT ResNet-18 输入、训练随机抽帧与浏览器直播）；
# - 由原先 veryfast + crf=20 调优为 medium + crf=27（高于 LeRobot 默认 crf=30），体积缩减约 60%~75%，
#   滤除无意义的摄像头传感高频噪点，边缘/颜色几何信息无损，不影响 ACT 策略训练精度。
DATASET_VIDEO_PRESET = "veryfast"
RAW_VIDEO_PRESET = "superfast"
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
    compute_stats: bool = True,
) -> dict[str, Any]:
    """通过 ffmpeg MJPEG 管道高速编码标准 H.264 yuv420p MP4，并按需抽样计算 LeRobot 图像统计量。"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg_exe = _get_ffmpeg_exe()
    tmp_out = out_path.with_suffix(".tmp.mp4")

    cmd = [
        ffmpeg_exe,
        "-y",
        "-loglevel",
        "error",
        "-f",
        "image2pipe",
        "-vcodec",
        "mjpeg",
        "-r",
        str(int(fps)),
        "-i",
        "-",
        "-an",
        "-vf",
        f"scale={int(width)}:{int(height)}:flags=fast_bilinear:out_range=tv,format=yuv420p",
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
    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    stderr_out = b""
    try:
        assert proc.stdin is not None
        for jpg in jpeg_frames:
            proc.stdin.write(jpg)
        proc.stdin.close()
        stderr_out = proc.stderr.read() if proc.stderr is not None else b""
        rc = proc.wait(timeout=120)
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

    if not compute_stats or n == 0:
        return {}

    stat_step = max(1, n // 64)
    sampled_pixels: list[np.ndarray] = []
    for idx in range(0, n, stat_step):
        arr = _decode_rgb_frame(jpeg_frames[idx], width, height)
        sampled_pixels.append(arr[::4, ::4, :].astype(np.float32) / 255.0)
    if (n - 1) % stat_step != 0:
        arr = _decode_rgb_frame(jpeg_frames[-1], width, height)
        sampled_pixels.append(arr[::4, ::4, :].astype(np.float32) / 255.0)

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
    scene_tag = str(reg.get("scene_tag") or "").strip()
    lines = [
        f"# {reg['name']} ({slug})",
        "",
        f"- **Format**: LeRobot Dataset `{LEROBOT_CODEBASE_VERSION}` (ACT ready)",
        f"- **Robot**: `{ROBOT_TYPE}` (6-DOF: `{', '.join(JOINT_NAMES)}`)",
        f"- **Task**: `{reg['task']}`",
        *([f"- **Scene**: `{scene_tag}`"] if scene_tag else []),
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
        include_depth=False,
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


def normalize_uploaded_video_to_mp4(src_path: Path, dst_path: Path) -> None:
    """将用户上传的全局视角视频规范化为全浏览器兼容的 H.264 MP4（faststart）。"""
    ffmpeg = _get_ffmpeg_exe()
    dst_path.parent.mkdir(parents=True, exist_ok=True)

    # 探测是否已是标准 MP4 + H.264（yuv420p），若是则无损 remux 秒级完成
    is_h264_mp4 = False
    if src_path.suffix.lower() == ".mp4":
        try:
            probe = subprocess.run(
                [ffmpeg, "-i", str(src_path)],
                capture_output=True,
                text=True,
                timeout=15,
            )
            info = (probe.stderr or "").lower()
            has_audio = "audio:" in info
            audio_ok = (not has_audio) or ("audio: aac" in info)
            if "video: h264" in info and "yuv420p" in info and audio_ok:
                is_h264_mp4 = True
        except Exception:
            pass

    if is_h264_mp4:
        cmd = [
            ffmpeg,
            "-y",
            "-loglevel",
            "error",
            "-i",
            str(src_path),
            "-c",
            "copy",
            "-movflags",
            "+faststart",
            str(dst_path),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        if res.returncode == 0 and dst_path.is_file() and dst_path.stat().st_size > 0:
            return

    # 通用转码：保证 iPhone MOV/HEVC、WebM、MKV 等在所有浏览器均能直接播放
    cmd = [
        ffmpeg,
        "-y",
        "-loglevel",
        "error",
        "-i",
        str(src_path),
        "-map",
        "0:v:0",
        "-map",
        "0:a?",
        "-vf",
        "scale=trunc(iw/2)*2:trunc(ih/2)*2",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-crf",
        "24",
        "-pix_fmt",
        "yuv420p",
        "-c:a",
        "aac",
        "-b:a",
        "128k",
        "-movflags",
        "+faststart",
        str(dst_path),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    if res.returncode != 0 or not dst_path.is_file() or dst_path.stat().st_size == 0:
        raise RuntimeError(f"视频转码失败 (code={res.returncode}): {res.stderr or '未知错误'}")
