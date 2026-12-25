"""智能体动作门控 30Hz 录制器与通用成功/数据完整性门禁。"""
from __future__ import annotations

import io
import json
import logging
import pickle
import queue
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from PIL import Image

from so101 import kinematics
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.dataset.schema import (
    DEFAULT_FPS,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    RecordedFrame,
    ticks_to_state_vec,
)
from so101.dataset.store import DatasetStore, dataset_store
from so101.domain.servo import POSITION_CENTER
from so101.hardware.camera_hub import camera_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo

logger = logging.getLogger(__name__)

# 会触发实体机械臂或夹爪运动的工具集合（VLM 推理思考期与 done 均不打开录帧门控）
MOTION_TOOLS: frozenset[str] = frozenset(
    {
        "hover_pixel",
        "descend_and_pick",
        "pick_pixel",
        "pick_xy",
        "place_pixel",
        "place_here",
        "move_relative",
        "move_to",
        "move_joints",
        "open_gripper",
        "close_gripper",
        "scan_tabletop",
        "go_home",
    }
)

MIN_EPISODE_FRAMES = 24  # 至少 0.8s 有效运动；不设最大帧数，长轨迹完整保留
# 静止帧抑制：夹爪/精读等待期间机械臂几乎不动，仅保留约 2 帧收尾，避免视频中间出现长停顿
STATIONARY_EPS_DEG = 0.2
STATIONARY_TAIL_S = 0.06
# 原始视频最大录制时长安全上限（秒）：全程 30Hz 不裁时长，防止异常长会话耗尽内存
RAW_MAX_SECONDS = 600


def _make_dry_run_jpeg(frame_idx: int) -> bytes:
    """Dry-Run 无物理相机时生成合法占位 JPEG，保证端到端测试可生成真实 MP4。"""
    c = (frame_idx * 5) % 180 + 40
    img = Image.new("RGB", (IMAGE_WIDTH, IMAGE_HEIGHT), color=(c, 90, 140))
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=80)
    return buf.getvalue()


@dataclass
class EpisodeAuditResult:
    accepted: bool
    reason: str
    warnings: list[str] = field(default_factory=list)


def audit_agent_episode(
    *,
    final_status: str,
    frames: list[RecordedFrame],
    min_frames: int = MIN_EPISODE_FRAMES,
    target_fps: int = DEFAULT_FPS,
    motion_elapsed_s: float = 0.0,
) -> EpisodeAuditResult:
    """通用成功与数据完整性门禁：拒绝失败、急停、异常、严重掉帧与损坏图像，不限制任务步数或轨迹长度。"""
    if final_status != "success":
        return EpisodeAuditResult(
            accepted=False,
            reason=f"任务未成功（status={final_status}），已自动丢弃，不录入数据集",
        )

    if len(frames) < min_frames:
        return EpisodeAuditResult(
            accepted=False,
            reason=f"有效运动帧数过少（{len(frames)} < {min_frames} 帧），疑似未实际执行抓取动作，已丢弃",
        )
    # 实测采样率门禁：若实际运动超过 2.0s 但采集帧率不足目标帧率的 60%，说明录帧卡顿严重（会导致快进畸变），直接拒绝入库
    if motion_elapsed_s >= 2.0 and target_fps > 0:
        actual_fps = len(frames) / float(motion_elapsed_s)
        min_accept_fps = float(target_fps) * 0.60
        if actual_fps < min_accept_fps:
            return EpisodeAuditResult(
                accepted=False,
                reason=(
                    f"录帧采样率过低（实测 {actual_fps:.1f}Hz < {min_accept_fps:.0f}Hz，"
                    f"运动 {motion_elapsed_s:.1f}s 仅录到 {len(frames)} 帧），已自动丢弃以防快进畸变污染 ACT 训练"
                ),
            )

    bad_jpegs = sum(1 for f in frames if not f.jpeg_bytes or len(f.jpeg_bytes) < 128)
    if bad_jpegs > 0:
        return EpisodeAuditResult(
            accepted=False,
            reason=f"检测到 {bad_jpegs} 帧无效/损坏图像，已自动丢弃",
        )

    return EpisodeAuditResult(accepted=True, reason="通过成功与数据完整性门禁")


class EpisodeRecorderHook:
    """挂载在单次 Agent 闭环运行上的 30Hz 动作门控录制会话。"""

    def __init__(
        self,
        *,
        slug: str,
        session_id: str,
        fps: int = DEFAULT_FPS,
        dry_run: bool = False,
        auto_return_scan: bool = True,
        store: DatasetStore | None = None,
        read_ticks_fallback: Callable[[], dict[int, int]] | None = None,
        on_phase_change: Callable[[str, int, str], None] | None = None,
    ) -> None:
        self.slug = slug
        self.session_id = session_id
        self.fps = max(10, min(60, int(fps)))
        self.dry_run = dry_run
        self.auto_return_scan = auto_return_scan
        self._store = store or dataset_store
        self._read_ticks_fallback = read_ticks_fallback
        self._on_phase_change = on_phase_change

        self._primary_camera = (settings_repo.get("camera_device") or "").strip()
        self._lock = threading.Lock()
        self._frames: list[RecordedFrame] = []
        self._raw_jpegs: list[bytes] = []
        self._last_raw_jpeg: bytes | None = None
        self._raw_capped_logged = False
        self._gate_open = False
        self._gate_close_at = 0.0
        self._active_motion_s = 0.0
        self._last_recorded_state: list[float] | None = None
        self._last_recorded_goal: float | None = None
        self._last_recorded_ts = 0.0
        self._last_motion_ts = 0.0
        self._active_tool = ""
        self._stop_ev = threading.Event()
        self._thread: threading.Thread | None = None
        self._finished = False
        self._last_camera_seq = -1
        self._recorded_initial_anchor = False

        self.phase: str = "preparing_scan"
        self.outcome: str = ""  # "", "committed", "discarded", "error"
        self.outcome_reason: str = ""
        self.committed_episode: dict[str, Any] | None = None

    def _set_phase(self, phase: str, detail: str = "") -> None:
        self.phase = phase
        if self._on_phase_change is not None:
            try:
                self._on_phase_change(phase, self.frame_count(), detail)
            except Exception:
                pass

    def frame_count(self) -> int:
        with self._lock:
            return len(self._frames)

    def start(self) -> None:
        """在扫描位就位后启动 30Hz 后台采样线程（默认处于等待 VLM 暂停门控态）。"""
        if not self.dry_run and self._primary_camera:
            try:
                camera_hub.latest_jpeg(self._primary_camera, ensure_running=True)
            except Exception as exc:
                logger.warning("数采预热相机失败: %s", exc)
        self._stop_ev.clear()
        self._set_phase("waiting_vlm", "扫描位就绪，等待智能体规划首步动作（VLM 思考期自动暂停录帧）")
        from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context

        req_uid = get_current_user_id()
        req_uname = get_current_username()
        self._thread = threading.Thread(
            target=run_in_user_context,
            args=(req_uid, req_uname, self._sample_loop),
            daemon=True,
            name=f"rec-{self.session_id}",
        )
        self._thread.start()

    def _sample_once(self) -> None:
        now = time.monotonic()
        # 1. 读 6 轴位置与夹爪目标
        ticks: dict[int, int] = {}
        g_goal_tick: int | None = None
        if self.dry_run:
            if self._read_ticks_fallback is not None:
                try:
                    ticks = self._read_ticks_fallback()
                except Exception:
                    ticks = {}
            if not ticks:
                ticks = {sid: POSITION_CENTER for sid in range(1, 7)}
        else:
            ticks, g_goal_tick = runtime.get_live_motion_snapshot()
            if len(ticks) < 6 and self._read_ticks_fallback is not None:
                try:
                    fb = self._read_ticks_fallback()
                    for k, v in fb.items():
                        ticks.setdefault(k, v)
                except Exception:
                    pass

        if len(ticks) < 6:
            return

        state_vec = ticks_to_state_vec(ticks)
        g_goal_pct: float | None = None
        if g_goal_tick is not None:
            g_goal_pct = round(float(kinematics.gripper_tick_to_pct(g_goal_tick)), 4)

        # 2. 零冲突抓最新腕部相机帧
        jpg: bytes | None = None
        if self.dry_run:
            jpg = _make_dry_run_jpeg(self.frame_count())
        else:
            seq, _, jpg = camera_hub.latest_jpeg(self._primary_camera, ensure_running=False, max_age_s=1.5)
            # 同一相机帧不重复写入，避免机械臂运动时因抽帧抖动产生视频冻结
            if jpg is None or seq == self._last_camera_seq:
                return
            self._last_camera_seq = seq

        if jpg is None:
            return

        # 录制阶段仅保存主腕部 RGB 视频轨，不再采集或持久化深度图视频
        with self._lock:
            if not self.dry_run and self._last_recorded_state is not None:
                # 仅当关节真实运动或夹爪目标变化时续录；静止等待超过短尾窗口后跳过，消除视频中间长停顿
                max_delta = max(
                    abs(float(a) - float(b)) for a, b in zip(state_vec, self._last_recorded_state)
                )
                goal_changed = (
                    (g_goal_pct is None) != (self._last_recorded_goal is None)
                    or (
                        g_goal_pct is not None
                        and self._last_recorded_goal is not None
                        and abs(float(g_goal_pct) - float(self._last_recorded_goal)) >= 0.5
                    )
                )
                moved = max_delta >= STATIONARY_EPS_DEG or goal_changed
                if not moved and (now - self._last_motion_ts) > STATIONARY_TAIL_S:
                    return
            else:
                moved = True
            if moved:
                self._last_motion_ts = now
            if moved and self._last_recorded_ts > 0.0:
                # 只累计连续运动时间；静止跳过的长间隔不计入有效运动时长，避免采样率门禁误判
                dt = now - self._last_recorded_ts
                if dt <= 0.25:
                    self._active_motion_s += dt
            self._frames.append(
                RecordedFrame(
                    timestamp_s=now,
                    state=state_vec,
                    gripper_goal_pct=g_goal_pct,
                    jpeg_bytes=jpg,
                )
            )
            self._last_recorded_state = list(state_vec)
            self._last_recorded_goal = g_goal_pct
            self._last_recorded_ts = now

    def _capture_raw_frame(self) -> None:
        """采集单帧原始视频（全程 30Hz 连续不裁时长；相机单拍未出新帧时复用上一帧引用保证 1:1 真实时间轴）。"""
        max_raw_frames = RAW_MAX_SECONDS * self.fps
        with self._lock:
            if len(self._raw_jpegs) >= max_raw_frames:
                if not self._raw_capped_logged:
                    self._raw_capped_logged = True
                    logger.warning("原始视频已达最大时长上限 %ds（%d 帧），后续原始帧跳过", RAW_MAX_SECONDS, max_raw_frames)
                return
            raw_idx = len(self._raw_jpegs)
        jpg: bytes | None = None
        if self.dry_run:
            jpg = _make_dry_run_jpeg(raw_idx)
        elif self._primary_camera:
            _, _, latest = camera_hub.latest_jpeg(self._primary_camera, ensure_running=False, max_age_s=1.5)
            if latest is not None:
                jpg = latest
        with self._lock:
            if jpg is not None:
                self._last_raw_jpeg = jpg
            frame_ref = self._last_raw_jpeg
            if frame_ref is not None and len(self._raw_jpegs) < max_raw_frames:
                self._raw_jpegs.append(frame_ref)

    def _sample_loop(self) -> None:
        period = 1.0 / float(self.fps)
        next_tick = time.monotonic()
        while not self._stop_ev.is_set():
            now = time.monotonic()
            # 1. 原始视频轨：全程 30Hz 连续采样（含 VLM 思考停顿、动作与回扫描位，仅压缩画质不裁时长）
            try:
                self._capture_raw_frame()
            except Exception as exc:
                logger.warning("30Hz 原始视频采样异常（已跳过本帧）: %s", exc)
            # 2. 处理后视频轨：维持动作门控 + 静止帧抑制，用于 ACT 训练
            with self._lock:
                should_record = self._gate_open or (self._gate_close_at > 0.0 and now <= self._gate_close_at)
            if should_record:
                try:
                    self._sample_once()
                except Exception as exc:
                    logger.warning("30Hz 录帧采样异常（已跳过本帧）: %s", exc)
            next_tick += period
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                self._stop_ev.wait(sleep_s)
            else:
                next_tick = time.monotonic()

    def on_tool_start(self, tool_name: str) -> None:
        """物理运动工具开始时打开录帧门控；首次运动前补录 4 帧（~0.13s）扫描位起始锚点。"""
        if tool_name not in MOTION_TOOLS:
            return
        if not self._recorded_initial_anchor:
            self._recorded_initial_anchor = True
            for _ in range(4):
                try:
                    self._sample_once()
                except Exception:
                    pass
                time.sleep(1.0 / float(self.fps))
        with self._lock:
            self._active_tool = tool_name
            self._gate_open = True
            self._gate_close_at = 0.0
        self._set_phase("recording_motion", f"正在录制 `{tool_name}` 运动轨迹")

    def on_tool_end(self, tool_name: str, move_s: float = 0.0) -> None:
        """物理工具结束，保留 0.15s 收尾衔接帧后暂停录制，自动跳过下一轮 VLM 思考延迟。"""
        if tool_name not in MOTION_TOOLS:
            return
        # Dry-Run 工具瞬间返回，补足最小虚拟平滑运动帧数（便于无硬件完整联调验证）
        if self.dry_run and move_s > 0.0:
            sim_frames = max(12, min(45, int(round(move_s * self.fps))))
            for _ in range(sim_frames):
                self._sample_once()
                self._capture_raw_frame()
        with self._lock:
            self._gate_open = False
            self._gate_close_at = time.monotonic() + 0.15
            self._active_tool = ""
        self._set_phase("waiting_vlm", "VLM 决策中（已自动暂停录帧，剔除发呆静止帧）")

    def finish(
        self,
        *,
        final_status: str,
        final_summary: str,
        steps: list[dict[str, Any]],
        async_commit: bool = False,
    ) -> dict[str, Any]:
        """会话结束：停止采样线程 → 直接编码保存入库（仅在任务失败或无有效帧时丢弃）。"""
        if self._finished:
            return {
                "outcome": self.outcome,
                "reason": self.outcome_reason,
                "episode": self.committed_episode,
            }
        self._finished = True
        # 等待最多 0.16s 收尾帧落稳
        with self._lock:
            tail_rem = max(0.0, self._gate_close_at - time.monotonic())
        if tail_rem > 0.0 and final_status == "success":
            time.sleep(min(0.18, tail_rem))
        self._stop_ev.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

        with self._lock:
            frames = list(self._frames)
            self._frames.clear()
            raw_jpegs = list(self._raw_jpegs)
            self._raw_jpegs.clear()
            motion_elapsed_s = 0.0 if self.dry_run else max(self._active_motion_s, 0.0)

        if final_status != "success":
            reason = "任务未完成，本条轨迹已自动丢弃"
            self.outcome = "discarded"
            self.outcome_reason = reason
            self._set_phase("discarded", reason)
            logger.info("数采 Episode 自动丢弃 [%s/%s]: %s", self.slug, self.session_id, reason)
            return {
                "outcome": "discarded",
                "reason": reason,
                "frame_count": len(frames),
                "episode": None,
            }

        frames = [f for f in frames if f.jpeg_bytes and len(f.jpeg_bytes) >= 128]
        if not frames:
            reason = "未录制到有效运动帧，已自动丢弃"
            self.outcome = "discarded"
            self.outcome_reason = reason
            self._set_phase("discarded", reason)
            logger.info("数采 Episode 自动丢弃 [%s/%s]: %s", self.slug, self.session_id, reason)
            return {
                "outcome": "discarded",
                "reason": reason,
                "frame_count": 0,
                "episode": None,
            }

        if async_commit:
            self.outcome = "saving"
            self.outcome_reason = f"轨迹已采集（{len(frames)} 帧），正在后台编码上传..."
            self._set_phase("saving", self.outcome_reason)
            return {
                "outcome": "saving",
                "reason": self.outcome_reason,
                "frame_count": len(frames),
                "episode": None,
                "_commit_job": {
                    "slug": self.slug,
                    "session_id": self.session_id,
                    "frames": frames,
                    "raw_jpegs": raw_jpegs,
                    "steps": len(steps),
                    "summary": final_summary,
                    "store": self._store,
                    "user_id": get_current_user_id(),
                    "username": get_current_username(),
                },
            }

        self._set_phase("saving", f"正在保存轨迹与视频（共 {len(frames)} 帧）...")

        try:
            committed = self._store.commit_episode(
                self.slug,
                frames,
                raw_jpegs=raw_jpegs,
                session_id=self.session_id,
                steps=len(steps),
                summary=final_summary,
            )
            self.outcome = "committed"
            raw_dur = committed.get("raw_duration_s", committed["duration_s"])
            self.outcome_reason = (
                f"已入库 Episode #{committed['episode_index'] + 1:03d}"
                f"（原始 {raw_dur}s / 处理后 {committed['duration_s']}s）"
            )
            self.committed_episode = committed
            self._set_phase("committed", self.outcome_reason)
            logger.info("数采 Episode 成功入库 [%s]: %s", self.slug, self.outcome_reason)
            return {
                "outcome": "committed",
                "reason": self.outcome_reason,
                "frame_count": len(frames),
                "episode": committed,
            }
        except Exception as exc:
            self.outcome = "error"
            self.outcome_reason = f"写入 LeRobot 数据集失败: {exc}"
            self._set_phase("error", self.outcome_reason)
            logger.exception("写入 LeRobot Episode 失败")
            return {
                "outcome": "error",
                "reason": self.outcome_reason,
                "frame_count": len(frames),
                "episode": None,
            }


class DatasetCollector:
    """全局单例数采协调器：保存实时采集状态，确保同一时刻仅运行一条采集任务。"""

    MAX_PENDING_SAVES = 2

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._save_done_cond = threading.Condition(self._lock)
        self._save_queue: queue.Queue[dict[str, Any]] = queue.Queue()
        self._save_worker: threading.Thread | None = None
        self._pending_jobs = 0
        self._pending_by_slug: dict[str, int] = {}
        self._save_seq = 0
        self._active_hook: EpisodeRecorderHook | None = None
        self._state: dict[str, Any] = {
            "active": False,
            "slug": None,
            "session_id": None,
            "phase": "idle",  # idle | preparing_scan | waiting_vlm | recording_motion | saving | returning_scan | committed | discarded | error
            "detail": "",
            "frame_count": 0,
            "fps": DEFAULT_FPS,
            "duration_s": 0.0,
            "last_outcome": "",
            "last_reason": "",
            "last_episode": None,
            "started_at": 0.0,
            "replaying": False,
            "replay_info": None,
            "pending_saves": 0,
            "save_seq": 0,
            "last_save_error": "",
        }

    def begin_session(
        self,
        *,
        slug: str,
        session_id: str,
        fps: int,
        dry_run: bool,
        auto_return_scan: bool,
        store: DatasetStore | None = None,
    ) -> EpisodeRecorderHook:
        with self._lock:
            if self._state["active"]:
                raise RuntimeError("已有数据采集任务正在进行，请等待当前条完成或先停止")
            if self._state["replaying"]:
                raise RuntimeError("正在执行真机开环回放验收，请等待回放完成")
            if self._pending_jobs >= self.MAX_PENDING_SAVES:
                raise RuntimeError(
                    f"后台尚有 {self._pending_jobs} 条轨迹正在编码上传，请稍候几秒再采集下一条"
                )

            def _on_phase(phase: str, frames: int, detail: str) -> None:
                with self._lock:
                    self._state["phase"] = phase
                    self._state["frame_count"] = frames
                    self._state["duration_s"] = round(frames / max(fps, 1), 2)
                    self._state["detail"] = detail

            hook = EpisodeRecorderHook(
                slug=slug,
                session_id=session_id,
                fps=fps,
                dry_run=dry_run,
                auto_return_scan=auto_return_scan,
                store=store,
                on_phase_change=_on_phase,
            )
            self._active_hook = hook
            self._state.update(
                {
                    "active": True,
                    "slug": slug,
                    "session_id": session_id,
                    "phase": "preparing_scan",
                    "detail": "正在移动至扫描高位准备录制...",
                    "frame_count": 0,
                    "fps": fps,
                    "duration_s": 0.0,
                    "started_at": time.monotonic(),
                }
            )
            return hook

    def set_returning_scan(self, detail: str = "采完自动回到扫描位，方便摆放下一个物体...") -> None:
        with self._lock:
            if self._state["active"]:
                self._state["phase"] = "returning_scan"
                self._state["detail"] = detail

    def _ensure_save_worker_locked(self) -> None:
        if self._save_worker is not None and self._save_worker.is_alive():
            return
        self._save_worker = threading.Thread(
            target=self._save_worker_loop,
            daemon=True,
            name="dataset-commit-worker",
        )
        self._save_worker.start()

    def _backup_failed_episode(self, store: DatasetStore, job: dict[str, Any], err: Exception) -> Path | None:
        """云端连续上传失败时将原始帧与元数据备份到本地目录，杜绝辛苦采集的数据永久丢失。"""
        try:
            slug = str(job["slug"])
            sid = str(job["session_id"])
            ts = int(time.time())
            base_root = getattr(store, "root", None)
            if base_root is None:
                from so101.core.config import DATASETS_ROOT
                base_root = DATASETS_ROOT
            backup_dir = Path(base_root) / "_failed_episodes" / f"{slug}_{sid}_{ts}"
            backup_dir.mkdir(parents=True, exist_ok=True)
            meta = {
                "slug": slug,
                "session_id": sid,
                "user_id": job.get("user_id"),
                "username": job.get("username"),
                "steps": int(job["steps"]),
                "summary": str(job["summary"]),
                "frame_count": len(job.get("frames") or []),
                "raw_frame_count": len(job.get("raw_jpegs") or []),
                "error": str(err),
                "saved_at_unix": ts,
            }
            (backup_dir / "meta.json").write_text(
                json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            with (backup_dir / "frames.pkl").open("wb") as fh:
                pickle.dump(
                    {
                        "frames": job.get("frames") or [],
                        "raw_jpegs": job.get("raw_jpegs") or [],
                    },
                    fh,
                    protocol=pickle.HIGHEST_PROTOCOL,
                )
            return backup_dir
        except Exception as bk_exc:
            logger.exception("失败 Episode 本地备份也发生异常: %s", bk_exc)
            return None

    def _save_worker_loop(self) -> None:
        retry_delays = (3.0, 8.0)
        while True:
            job = self._save_queue.get()
            slug = str(job["slug"])
            try:
                store: DatasetStore = job["store"]
                committed = None
                last_exc: Exception | None = None
                for attempt in range(len(retry_delays) + 1):
                    try:
                        committed = run_in_user_context(
                            job.get("user_id"),
                            job.get("username"),
                            lambda: store.commit_episode(
                                slug,
                                job["frames"],
                                raw_jpegs=job["raw_jpegs"],
                                session_id=str(job["session_id"]),
                                steps=int(job["steps"]),
                                summary=str(job["summary"]),
                            ),
                        )
                        break
                    except Exception as exc:
                        last_exc = exc
                        if attempt >= len(retry_delays):
                            raise
                        delay = retry_delays[attempt]
                        logger.warning(
                            "数采 Episode 入库异常 [%s]，将在 %.1fs 后执行第 %d/%d 次整任务重试: %s",
                            slug,
                            delay,
                            attempt + 1,
                            len(retry_delays),
                            exc,
                        )
                        time.sleep(delay)
                assert committed is not None
                raw_dur = committed.get("raw_duration_s", committed["duration_s"])
                reason = (
                    f"已入库 Episode #{committed['episode_index'] + 1:03d}"
                    f"（原始 {raw_dur}s / 处理后 {committed['duration_s']}s）"
                )
                logger.info("数采 Episode 后台成功入库 [%s]: %s", slug, reason)
                with self._lock:
                    self._pending_jobs = max(0, self._pending_jobs - 1)
                    rem = max(0, self._pending_by_slug.get(slug, 0) - 1)
                    if rem:
                        self._pending_by_slug[slug] = rem
                    else:
                        self._pending_by_slug.pop(slug, None)
                    self._save_seq += 1
                    self._state["pending_saves"] = self._pending_jobs
                    self._state["save_seq"] = self._save_seq
                    self._state["last_episode"] = committed
                    self._state["last_outcome"] = "committed"
                    self._state["last_reason"] = reason
                    self._state["last_save_error"] = ""
                    if not self._state["active"] and self._pending_jobs == 0:
                        self._state["phase"] = "committed"
                        self._state["detail"] = reason
            except Exception as exc:
                backup_dir = self._backup_failed_episode(job["store"], job, exc)
                if backup_dir is not None:
                    err_str = "云端上传失败，已暂存本地备份目录防止数据丢失"
                    logger.error(
                        "数采 Episode 连续重试失败 [%s]，已备份至本地防丢: %s (%s)",
                        slug,
                        backup_dir,
                        exc,
                    )
                else:
                    err_str = "云端上传失败，本地备份未成功，请检查存储配置与磁盘空间"
                    logger.exception("数采 Episode 后台写入 LeRobot 数据集失败 [%s]", slug)
                with self._lock:
                    self._pending_jobs = max(0, self._pending_jobs - 1)
                    rem = max(0, self._pending_by_slug.get(slug, 0) - 1)
                    if rem:
                        self._pending_by_slug[slug] = rem
                    else:
                        self._pending_by_slug.pop(slug, None)
                    self._save_seq += 1
                    self._state["pending_saves"] = self._pending_jobs
                    self._state["save_seq"] = self._save_seq
                    self._state["last_save_error"] = err_str
                    if not self._state["active"]:
                        self._state["last_outcome"] = "error"
                        self._state["last_reason"] = err_str
                        self._state["phase"] = "error"
                        self._state["detail"] = err_str
            finally:
                with self._lock:
                    self._save_done_cond.notify_all()
                self._save_queue.task_done()

    def has_pending_saves(self, slug: str | None = None) -> bool:
        with self._lock:
            if slug is not None:
                return self._pending_by_slug.get(slug, 0) > 0
            return self._pending_jobs > 0

    def wait_pending_saves(self, slug: str | None = None, timeout_s: float = 60.0) -> bool:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._lock:
            while True:
                pending = (
                    self._pending_by_slug.get(slug, 0)
                    if slug is not None
                    else self._pending_jobs
                )
                if pending <= 0:
                    return True
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                self._save_done_cond.wait(timeout=remaining)

    def finish_session(self, result: dict[str, Any]) -> None:
        with self._lock:
            self._active_hook = None
            fps = int(self._state.get("fps") or DEFAULT_FPS)
            fc = int(result.get("frame_count", self._state.get("frame_count", 0)))
            commit_job = result.pop("_commit_job", None)
            if commit_job is not None:
                slug_j = str(commit_job["slug"])
                self._pending_jobs += 1
                self._pending_by_slug[slug_j] = self._pending_by_slug.get(slug_j, 0) + 1
                reason = str(result.get("reason") or "正在后台编码上传...")
                self._state.update(
                    {
                        "active": False,
                        "phase": "saving",
                        "detail": reason,
                        "frame_count": fc,
                        "duration_s": round(fc / max(fps, 1), 2),
                        "last_outcome": "saving",
                        "last_reason": reason,
                        "pending_saves": self._pending_jobs,
                        "save_seq": self._save_seq,
                        "last_save_error": "",
                    }
                )
                self._ensure_save_worker_locked()
                self._save_queue.put(commit_job)
                return
            self._state.update(
                {
                    "active": False,
                    "phase": result.get("outcome") or "idle",
                    "detail": result.get("reason") or "",
                    "frame_count": fc,
                    "duration_s": round(fc / max(fps, 1), 2),
                    "last_outcome": result.get("outcome") or "",
                    "last_reason": result.get("reason") or "",
                    "last_episode": result.get("episode"),
                    "pending_saves": self._pending_jobs,
                    "save_seq": self._save_seq,
                }
            )

    def set_replay_state(self, active: bool, info: dict[str, Any] | None = None) -> None:
        with self._lock:
            self._state["replaying"] = active
            self._state["replay_info"] = info

    def is_replaying(self) -> bool:
        with self._lock:
            return bool(self._state["replaying"])

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            snap = dict(self._state)
            hook = self._active_hook
            if hook is not None and snap["active"]:
                fc = hook.frame_count()
                snap["frame_count"] = fc
                snap["duration_s"] = round(fc / max(int(snap["fps"]), 1), 2)
            return snap


dataset_collector = DatasetCollector()
