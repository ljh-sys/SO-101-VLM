"""LeRobot 数据集质检（含非阻塞轨迹体检告警）与 v2.1 / v3.0 打包导出模块。"""
from __future__ import annotations

import io
import json
import tarfile
import tempfile
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from so101.dataset.media import _get_ffmpeg_exe, _utc_now_iso
from so101.dataset.schema import GLOBAL_VIDEO_DIR, LEROBOT_CODEBASE_VERSION, RAW_VIDEO_KEY

if TYPE_CHECKING:
    from so101.dataset.store import DatasetStore


def inspect_episode_trajectory_warnings(
    episode_index: int,
    states_np: np.ndarray,
    ts_np: np.ndarray,
) -> list[str]:
    """对单条 Episode 关节轨迹做 3 项非阻塞体检告警（绝不误伤正常导出与 ok 判定）：

    1. 静止死帧占比过高（>60%）：提示存在大量无意义发呆片段，容易拖累 ACT 收敛；
    2. 采样时间间隔断层抖动（单步 >3.5 倍中位周期且 >0.12s）：提示录制过程出现卡顿掉帧；
    3. 全程夹爪开合幅度过小（<3%）：提示疑似空采或未实际闭合抓物。
    """
    warnings: list[str] = []
    n = int(states_np.shape[0]) if states_np.ndim == 2 else 0
    if n < 10 or states_np.shape[1] < 6:
        return warnings

    # 1. 静止死帧占比检查
    diffs = np.abs(np.diff(states_np, axis=0))
    arm_still = np.max(diffs[:, :5], axis=1) < 0.15
    grip_still = diffs[:, 5] < 0.5
    idle_ratio = float(np.mean(arm_still & grip_still))
    if idle_ratio > 0.60:
        warnings.append(
            f"Episode #{episode_index:03d} 静止死帧占比偏高 ({idle_ratio * 100:.0f}% > 60%)，建议裁剪或重录以提升策略收敛效率"
        )

    # 2. 采样周期断层抖动检查
    if ts_np.size == n:
        dt = np.diff(ts_np.astype(np.float64))
        pos_dt = dt[dt > 0]
        if pos_dt.size >= 5:
            med_dt = float(np.median(pos_dt))
            max_dt = float(np.max(pos_dt))
            if med_dt > 0 and max_dt > max(0.12, med_dt * 3.5):
                warnings.append(
                    f"Episode #{episode_index:03d} 采样间隔出现卡顿抖动 (最大 {max_dt * 1000:.0f}ms，中位 {med_dt * 1000:.0f}ms)"
                )

    # 3. 夹爪有效开合幅度检查
    grip_span = float(np.ptp(states_np[:, 5]))
    if grip_span < 3.0:
        warnings.append(
            f"Episode #{episode_index:03d} 全程夹爪开合变化过小 ({grip_span:.1f}% < 3%)，请确认是否为空采或未闭合抓物"
        )

    return warnings


def validate_dataset_store(store: DatasetStore, slug: str) -> dict[str, Any]:
    """对指定数据集执行 LeRobot v2.1 格式完整性校验与轨迹体检，返回结构化质检报告。"""
    with store._lock:
        reg = store._read_registry(slug)
        use_db = store._use_db()
        cli = store._require_cloud() if use_db else None
        prefix = store.dataset_prefix(slug)
        ds_dir = store.dataset_dir(slug)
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
                pq_rel = store.episode_parquet_rel(slug, idx)
                vid_rel = store.episode_video_rel(slug, idx)
                pq_head = cli.head(pq_rel)
                vid_head = cli.head(vid_rel)
                if pq_head is None:
                    issues.append(f"Episode #{idx:03d} 缺少 Parquet 文件")
                    continue
                if vid_head is None or int(vid_head.get("size", 0)) < 1024:
                    issues.append(f"Episode #{idx:03d} 缺少有效 MP4 视频文件")
            else:
                pq_p = store.episode_parquet_path(slug, idx)
                vid_p = store.episode_video_path(slug, idx)
                if not pq_p.is_file():
                    issues.append(f"Episode #{idx:03d} 缺少 Parquet 文件")
                    continue
                if not vid_p.is_file() or vid_p.stat().st_size < 1024:
                    issues.append(f"Episode #{idx:03d} 缺少有效 MP4 视频文件")

            try:
                if use_db:
                    raw = cli.get_bytes(store.episode_parquet_rel(slug, idx))
                    tbl = pq.read_table(pa.BufferReader(raw))
                else:
                    tbl = pq.read_table(store.episode_parquet_path(slug, idx))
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
                warnings.extend(inspect_episode_trajectory_warnings(idx, states_np, ts_np))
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


def build_export_tar_gz_store(store: DatasetStore, slug: str, *, version: str = "v2.1") -> Path:
    """将数据集按指定 LeRobot 格式（v2.1 或 v3.0）打包为一次性临时 .tar.gz（调用方下载后自动清理）。"""
    fmt = version.strip().lower()
    if fmt in ("v2.1", "2.1", "v21"):
        fmt = "v2.1"
    elif fmt in ("v3.0", "3.0", "v30"):
        fmt = "v3.0"
    else:
        raise ValueError(f"不支持的导出格式版本: {version}（仅支持 v2.1 或 v3.0）")

    with store._lock:
        reg = store._read_registry(slug)
        export_dir = Path(tempfile.gettempdir()) / "so101_dataset_exports"
        export_dir.mkdir(parents=True, exist_ok=True)
        archive_path = export_dir / f"{slug}_{int(time.time() * 1000)}_lerobot_{fmt}.tar.gz"
        tmp_archive = archive_path.with_suffix(".tmp.tar.gz")

        if fmt == "v3.0":
            from so101.dataset.export_v30 import build_v30_dataset_tree

            eps = reg.get("episodes", [])
            if not eps:
                raise ValueError("数据集当前为 0 条 Episode，请先采集至少 1 条轨迹再导出 v3.0")

            use_db = store._use_db()
            cli = store._require_cloud() if use_db else None
            prefix = store.dataset_prefix(slug)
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
                        pq_local.write_bytes(cli.get_bytes(store.episode_parquet_rel(slug, idx)))
                        vid_local.write_bytes(cli.get_bytes(store.episode_video_rel(slug, idx)))
                        ep_pqs.append(pq_local)
                        ep_vids.append(vid_local)
                else:
                    ds_dir = store.dataset_dir(slug)
                    info_path = ds_dir / "meta" / "info.json"
                    if not info_path.is_file():
                        raise FileNotFoundError(f"缺少元数据文件: {info_path}")
                    info_v21 = json.loads(info_path.read_text(encoding="utf-8"))
                    ep_pqs = [store.episode_parquet_path(slug, idx) for idx in range(len(eps))]
                    ep_vids = [store.episode_video_path(slug, idx) for idx in range(len(eps))]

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

        raw_marker = f"/{RAW_VIDEO_KEY}/"
        global_marker = f"/{GLOBAL_VIDEO_DIR}/"
        if store._use_db():
            cli = store._require_cloud()
            prefix = store.dataset_prefix(slug)
            objs = cli.list_objects(prefix)
            if not objs:
                raise FileNotFoundError(f"云端数据集 {slug} 不存在任何文件")
            with tarfile.open(tmp_archive, "w:gz") as tar:
                for obj in objs:
                    rel_path = str(obj["rel_path"])
                    inner = rel_path[len(prefix) + 1 :] if rel_path.startswith(prefix + "/") else rel_path
                    # 导出数据包仅打包处理后的短训练视频，跳过展示用原始视频目录
                    if inner.startswith("videos/") and (raw_marker in f"/{inner}" or global_marker in f"/{inner}"):
                        continue
                    data = cli.get_bytes(rel_path)
                    ti = tarfile.TarInfo(name=f"{slug}/{inner}")
                    ti.size = len(data)
                    ti.mtime = int(time.time())
                    tar.addfile(ti, io.BytesIO(data))
        else:
            ds_dir = store.dataset_dir(slug)
            if not ds_dir.is_dir():
                raise FileNotFoundError(f"数据集目录不存在: {ds_dir}")

            def _exclude_raw_videos(ti: tarfile.TarInfo) -> tarfile.TarInfo | None:
                norm_name = ti.name.replace("\\", "/")
                if (
                    norm_name.endswith(f"/{RAW_VIDEO_KEY}")
                    or raw_marker in f"/{norm_name}"
                    or norm_name.endswith(f"/{GLOBAL_VIDEO_DIR}")
                    or global_marker in f"/{norm_name}"
                ):
                    return None
                return ti

            with tarfile.open(tmp_archive, "w:gz") as tar:
                tar.add(ds_dir, arcname=slug, filter=_exclude_raw_videos)

        tmp_archive.replace(archive_path)
        return archive_path
