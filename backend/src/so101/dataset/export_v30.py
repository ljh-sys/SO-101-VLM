"""LeRobot v3.0 导出转换器：将单条存储（v2.1）实时无损打包为标准 v3.0 分片格式。"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from so101.dataset.schema import CAMERA_KEY, CHUNKS_SIZE, DEFAULT_FPS, IMAGE_HEIGHT, IMAGE_WIDTH, ROBOT_TYPE

LEROBOT_V30_VERSION = "v3.0"
DEFAULT_DATA_FILES_SIZE_MB = 100
DEFAULT_VIDEO_FILES_SIZE_MB = 500

_DURATION_RE = re.compile(r"Duration:\s*(\d+):(\d+):(\d+(?:\.\d+)?)")


def _probe_mp4_duration_s(mp4_path: Path, ffmpeg_exe: str, fallback_s: float) -> float:
    """探测单段 MP4 真实封装时长（秒），用于精确计算拼接视频中的 from_timestamp / to_timestamp。"""
    ffprobe_exe = shutil.which("ffprobe")
    if ffprobe_exe:
        try:
            res = subprocess.run(
                [
                    ffprobe_exe,
                    "-v",
                    "error",
                    "-show_entries",
                    "format=duration",
                    "-of",
                    "default=noprint_wrappers=1:nokey=1",
                    str(mp4_path),
                ],
                capture_output=True,
                text=True,
                timeout=15,
            )
            if res.returncode == 0 and res.stdout.strip():
                val = float(res.stdout.strip())
                if val > 0:
                    return val
        except Exception:
            pass

    try:
        res = subprocess.run(
            [ffmpeg_exe, "-i", str(mp4_path)],
            capture_output=True,
            text=True,
            timeout=15,
        )
        m = _DURATION_RE.search(res.stderr or "")
        if m:
            hh, mm, ss = int(m.group(1)), int(m.group(2)), float(m.group(3))
            val = hh * 3600.0 + mm * 60.0 + ss
            if val > 0:
                return val
    except Exception:
        pass

    return float(fallback_s)


def _concat_mp4s_lossless(mp4_paths: list[Path], out_path: Path, ffmpeg_exe: str) -> None:
    """无损拼接多段同编码 MP4（-c copy，不重新编码、秒级完成）。"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if len(mp4_paths) == 1:
        shutil.copy2(mp4_paths[0], out_path)
        return

    list_file = out_path.with_suffix(".concat.txt")
    lines = []
    for p in mp4_paths:
        escaped = str(p.resolve()).replace("'", "'\\''")
        lines.append(f"file '{escaped}'")
    list_file.write_text("\n".join(lines) + "\n", encoding="utf-8")
    try:
        res = subprocess.run(
            [
                ffmpeg_exe,
                "-y",
                "-loglevel",
                "error",
                "-f",
                "concat",
                "-safe",
                "0",
                "-i",
                str(list_file),
                "-c",
                "copy",
                "-movflags",
                "+faststart",
                str(out_path),
            ],
            capture_output=True,
            text=True,
            timeout=120,
        )
        if res.returncode != 0:
            raise RuntimeError(f"ffmpeg 拼接 v3.0 视频失败 (code={res.returncode}): {res.stderr}")
    finally:
        list_file.unlink(missing_ok=True)


def _aggregate_stats(per_ep_stats: list[dict[str, Any]]) -> dict[str, Any]:
    """按 LeRobot 官方并行方差公式聚合全部 Episode 的全局特征统计量（meta/stats.json）。"""
    if not per_ep_stats:
        return {}
    feature_keys: list[str] = []
    for st in per_ep_stats:
        for k in st:
            if k not in feature_keys:
                feature_keys.append(k)

    aggregated: dict[str, Any] = {}
    for feat in feature_keys:
        items = [st[feat] for st in per_ep_stats if isinstance(st.get(feat), dict)]
        if not items:
            continue
        counts = [max(1, int(it["count"][0])) for it in items]
        total_n = int(sum(counts))
        mins = [np.asarray(it["min"], dtype=np.float64) for it in items]
        maxs = [np.asarray(it["max"], dtype=np.float64) for it in items]
        means = [np.asarray(it["mean"], dtype=np.float64) for it in items]
        stds = [np.asarray(it["std"], dtype=np.float64) for it in items]

        g_min = np.minimum.reduce(mins)
        g_max = np.maximum.reduce(maxs)
        g_mean = sum(m * n for m, n in zip(means, counts)) / float(total_n)
        g_var = sum(((s ** 2) + ((m - g_mean) ** 2)) * n for s, m, n in zip(stds, means, counts)) / float(total_n)
        g_std = np.sqrt(np.maximum(0.0, g_var))

        aggregated[feat] = {
            "min": np.round(g_min, 6).tolist(),
            "max": np.round(g_max, 6).tolist(),
            "mean": np.round(g_mean, 6).tolist(),
            "std": np.round(g_std, 6).tolist(),
            "count": [total_n],
        }
    return aggregated


def _write_tasks_parquet(tasks: list[tuple[int, str]], out_path: Path) -> None:
    """写出标准 LeRobot v3.0 meta/tasks.parquet（兼容 pandas.read_parquet 的 task 索引结构）。"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    task_indices = [int(idx) for idx, _ in tasks]
    task_names = [str(name) for _, name in tasks]

    table = pa.table(
        {
            "task_index": pa.array(task_indices, type=pa.int64()),
            "task": pa.array(task_names, type=pa.string()),
        }
    )
    pandas_meta = {
        "index_columns": ["task"],
        "column_indexes": [
            {
                "name": None,
                "field_name": None,
                "pandas_type": "unicode",
                "numpy_type": "object",
                "metadata": {"encoding": "UTF-8"},
            }
        ],
        "columns": [
            {
                "name": "task_index",
                "field_name": "task_index",
                "pandas_type": "int64",
                "numpy_type": "int64",
                "metadata": None,
            },
            {
                "name": "task",
                "field_name": "task",
                "pandas_type": "unicode",
                "numpy_type": "object",
                "metadata": None,
            },
        ],
        "creator": {"library": "pyarrow", "version": pa.__version__},
        "pandas_version": "2.2.0",
    }
    schema = table.schema.with_metadata({b"pandas": json.dumps(pandas_meta).encode("utf-8")})
    pq.write_table(table.cast(schema), out_path)


def _flatten_episode_stats(stats: dict[str, Any]) -> dict[str, Any]:
    """将单条 Episode 统计字典展平为 v3.0 meta/episodes Parquet 列（stats/{feat}/{metric}）。"""
    flat: dict[str, Any] = {}
    for feat, metrics in stats.items():
        if not isinstance(metrics, dict):
            continue
        for metric_name, val in metrics.items():
            flat[f"stats/{feat}/{metric_name}"] = val
    return flat


def build_v30_dataset_tree(
    *,
    out_root: Path,
    info_v21: dict[str, Any],
    task_text: str,
    episode_entries: list[dict[str, Any]],
    episode_parquets: list[Path],
    episode_videos: list[Path],
    ffmpeg_exe: str,
    data_files_size_mb: int = DEFAULT_DATA_FILES_SIZE_MB,
    video_files_size_mb: int = DEFAULT_VIDEO_FILES_SIZE_MB,
) -> Path:
    """根据已准备好的单条 Parquet 与 MP4 文件构建完整标准 LeRobot v3.0 目录树。"""
    if len(episode_entries) != len(episode_parquets) or len(episode_entries) != len(episode_videos):
        raise ValueError("Episode 元数据、Parquet 与视频文件数量不一致")
    if not episode_entries:
        raise ValueError("数据集为空，至少需要 1 条 Episode 才能导出 LeRobot v3.0")

    fps = int(info_v21.get("fps", DEFAULT_FPS))
    robot_type = str(info_v21.get("robot_type", ROBOT_TYPE))
    chunks_size = int(info_v21.get("chunks_size", CHUNKS_SIZE))
    features = info_v21.get("features") or {}
    video_key = CAMERA_KEY
    for k, fmeta in features.items():
        if isinstance(fmeta, dict) and fmeta.get("dtype") == "video":
            video_key = str(k)
            break

    out_root.mkdir(parents=True, exist_ok=True)
    meta_dir = out_root / "meta"
    meta_dir.mkdir(parents=True, exist_ok=True)

    # 1. 分片合并数据 Parquet（默认单文件上限 100MB，普通规模全部落入 chunk-000/file-000.parquet）
    data_limit_bytes = max(1, int(data_files_size_mb)) * 1024 * 1024
    data_chunk_idx = 0
    data_file_idx = 0
    cur_data_tables: list[pa.Table] = []
    cur_data_bytes = 0
    ep_data_loc: list[tuple[int, int, int, int]] = []  # (chunk_idx, file_idx, from_idx, to_idx)
    global_frame_cursor = 0

    def _flush_data_shard() -> None:
        nonlocal data_chunk_idx, data_file_idx, cur_data_tables, cur_data_bytes
        if not cur_data_tables:
            return
        shard_path = out_root / f"data/chunk-{data_chunk_idx:03d}/file-{data_file_idx:03d}.parquet"
        shard_path.parent.mkdir(parents=True, exist_ok=True)
        merged = pa.concat_tables(cur_data_tables, promote_options="default")
        pq.write_table(merged, shard_path)
        cur_data_tables = []
        cur_data_bytes = 0
        data_file_idx += 1
        if data_file_idx >= chunks_size:
            data_chunk_idx += 1
            data_file_idx = 0

    for ep_pq in episode_parquets:
        sz = ep_pq.stat().st_size
        if cur_data_tables and (cur_data_bytes + sz > data_limit_bytes):
            _flush_data_shard()
        tbl = pq.read_table(ep_pq)
        n_rows = int(tbl.num_rows)
        ep_data_loc.append((data_chunk_idx, data_file_idx, global_frame_cursor, global_frame_cursor + n_rows))
        global_frame_cursor += n_rows
        cur_data_tables.append(tbl)
        cur_data_bytes += sz
    _flush_data_shard()

    # 2. 分片无损拼接视频 MP4（默认单文件上限 500MB），精确记录每条 Episode 的时间戳边界
    video_limit_bytes = max(1, int(video_files_size_mb)) * 1024 * 1024
    vid_chunk_idx = 0
    vid_file_idx = 0
    cur_vid_paths: list[Path] = []
    cur_vid_bytes = 0
    cur_vid_time = 0.0
    ep_vid_loc: list[tuple[int, int, float, float]] = []  # (chunk_idx, file_idx, from_ts, to_ts)

    def _flush_video_shard() -> None:
        nonlocal vid_chunk_idx, vid_file_idx, cur_vid_paths, cur_vid_bytes, cur_vid_time
        if not cur_vid_paths:
            return
        shard_path = out_root / f"videos/{video_key}/chunk-{vid_chunk_idx:03d}/file-{vid_file_idx:03d}.mp4"
        _concat_mp4s_lossless(cur_vid_paths, shard_path, ffmpeg_exe)
        cur_vid_paths = []
        cur_vid_bytes = 0
        cur_vid_time = 0.0
        vid_file_idx += 1
        if vid_file_idx >= chunks_size:
            vid_chunk_idx += 1
            vid_file_idx = 0

    for entry, ep_vid in zip(episode_entries, episode_videos):
        sz = ep_vid.stat().st_size
        if cur_vid_paths and (cur_vid_bytes + sz > video_limit_bytes):
            _flush_video_shard()
        ep_len = int(entry.get("length", 0))
        fallback_dur = ep_len / float(max(1, fps))
        dur = _probe_mp4_duration_s(ep_vid, ffmpeg_exe, fallback_dur)
        from_ts = round(cur_vid_time, 6)
        to_ts = round(cur_vid_time + dur, 6)
        ep_vid_loc.append((vid_chunk_idx, vid_file_idx, from_ts, to_ts))
        cur_vid_paths.append(ep_vid)
        cur_vid_bytes += sz
        cur_vid_time += dur
    _flush_video_shard()

    # 3. 写出 meta/tasks.parquet
    _write_tasks_parquet([(0, task_text)], meta_dir / "tasks.parquet")

    # 4. 聚合全局 meta/stats.json
    per_ep_stats = [
        entry.get("stats") for entry in episode_entries if isinstance(entry.get("stats"), dict) and entry.get("stats")
    ]
    global_stats = _aggregate_stats(per_ep_stats)
    (meta_dir / "stats.json").write_text(
        json.dumps(global_stats, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    # 5. 写出 meta/episodes/chunk-000/file-000.parquet
    ep_records: list[dict[str, Any]] = []
    for idx, entry in enumerate(episode_entries):
        d_chunk, d_file, d_from, d_to = ep_data_loc[idx]
        v_chunk, v_file, v_from, v_to = ep_vid_loc[idx]
        rec: dict[str, Any] = {
            "episode_index": int(idx),
            "tasks": [task_text],
            "length": int(entry.get("length", d_to - d_from)),
            "data/chunk_index": int(d_chunk),
            "data/file_index": int(d_file),
            "dataset_from_index": int(d_from),
            "dataset_to_index": int(d_to),
            f"videos/{video_key}/chunk_index": int(v_chunk),
            f"videos/{video_key}/file_index": int(v_file),
            f"videos/{video_key}/from_timestamp": float(v_from),
            f"videos/{video_key}/to_timestamp": float(v_to),
            "meta/episodes/chunk_index": 0,
            "meta/episodes/file_index": 0,
        }
        if isinstance(entry.get("stats"), dict):
            rec.update(_flatten_episode_stats(entry["stats"]))
        ep_records.append(rec)

    ep_meta_path = meta_dir / "episodes/chunk-000/file-000.parquet"
    ep_meta_path.parent.mkdir(parents=True, exist_ok=True)
    pq.write_table(pa.Table.from_pylist(ep_records), ep_meta_path)

    # 6. 写出标准 v3.0 meta/info.json
    info_v30: dict[str, Any] = {
        "codebase_version": LEROBOT_V30_VERSION,
        "robot_type": robot_type,
        "total_episodes": len(episode_entries),
        "total_frames": int(global_frame_cursor),
        "total_tasks": 1,
        "chunks_size": chunks_size,
        "data_files_size_in_mb": int(data_files_size_mb),
        "video_files_size_in_mb": int(video_files_size_mb),
        "fps": fps,
        "splits": {"train": f"0:{len(episode_entries)}"},
        "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
        "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
        "features": features,
    }
    if "features" not in info_v30 or not info_v30["features"]:
        # 兜底确保 info.json 含完整基础尺寸信息
        info_v30["features"] = {
            video_key: {
                "dtype": "video",
                "shape": [IMAGE_HEIGHT, IMAGE_WIDTH, 3],
                "names": ["height", "width", "channels"],
            }
        }
    (meta_dir / "info.json").write_text(
        json.dumps(info_v30, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return out_root
