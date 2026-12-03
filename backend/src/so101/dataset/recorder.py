"""智能体动作门控 30Hz 录制器与“仅收成功/干净轨迹”四层质量门禁。"""
from __future__ import annotations

import io
import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from PIL import Image

from so101 import kinematics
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

# 干净轨迹审查中不允许出现的异常标签
DIRTY_FAILURE_TAGS: frozenset[str] = frozenset(
    {
        "empty_grasp",
        "blocked",
        "guardrail",
        "unreachable",
        "verify_reject",
        "error",
    }
)

MIN_EPISODE_FRAMES = 24  # 至少 0.8s 有效运动
MAX_EPISODE_FRAMES = 1800  # 最多 60s 有效运动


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
    steps: list[dict[str, Any]],
    frames: list[RecordedFrame],
    only_clean_success: bool = True,
    max_clean_steps: int = 8,
    min_frames: int = MIN_EPISODE_FRAMES,
    max_frames: int = MAX_EPISODE_FRAMES,
    target_fps: int = DEFAULT_FPS,
    motion_elapsed_s: float = 0.0,
) -> EpisodeAuditResult:
    """四层成功门禁：严格拒绝一切失败、急停、异常、严重掉帧与脏轨迹。"""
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
    if len(frames) > max_frames:
        return EpisodeAuditResult(
            accepted=False,
            reason=f"有效运动帧数超限（{len(frames)} > {max_frames} 帧），轨迹冗长已丢弃",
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

    warnings: list[str] = []
    if only_clean_success:
        if len(steps) > max_clean_steps:
            return EpisodeAuditResult(
                accepted=False,
                reason=f"干净模式拒绝：总步数 {len(steps)} 超过上限 {max_clean_steps}（存在冗余反复微调），已丢弃",
            )
        for st in steps:
            tool = str(st.get("tool") or "")
            tag = str(st.get("failure_tag") or "")
            res = st.get("result") if isinstance(st.get("result"), dict) else {}
            if tool == "no_tool":
                return EpisodeAuditResult(accepted=False, reason="干净模式拒绝：中途出现模型空输出，已丢弃")
            if tag in DIRTY_FAILURE_TAGS:
                return EpisodeAuditResult(
                    accepted=False,
                    reason=f"干净模式拒绝：第 {st.get('step')} 步出现异常标签 `{tag}`，已丢弃",
                )
            if bool(st.get("blocked")) or bool(res.get("blocked")):
                return EpisodeAuditResult(
                    accepted=False,
                    reason=f"干净模式拒绝：第 {st.get('step')} 步存在碰撞/阻挡（blocked=true），已丢弃",
                )
            if bool(res.get("guardrail_blocked")):
                return EpisodeAuditResult(
                    accepted=False,
                    reason=f"干净模式拒绝：第 {st.get('step')} 步触发安全护栏拦截，已丢弃",
                )
            if tool == "done" and res.get("verify_ok") is False:
                return EpisodeAuditResult(
                    accepted=False,
                    reason=f"干净模式拒绝：第 {st.get('step')} 步完成校验未通过，已丢弃",
                )

    return EpisodeAuditResult(accepted=True, reason="通过全部成功与质量门禁", warnings=warnings)


class EpisodeRecorderHook:
    """挂载在单次 Agent 闭环运行上的 30Hz 动作门控录制会话。"""

    def __init__(
        self,
        *,
        slug: str,
        session_id: str,
        fps: int = DEFAULT_FPS,
        dry_run: bool = False,
        only_clean_success: bool = True,
        max_clean_steps: int = 8,
        auto_return_scan: bool = True,
        store: DatasetStore | None = None,
        read_ticks_fallback: Callable[[], dict[int, int]] | None = None,
        on_phase_change: Callable[[str, int, str], None] | None = None,
    ) -> None:
        self.slug = slug
        self.session_id = session_id
        self.fps = max(10, min(60, int(fps)))
        self.dry_run = dry_run
        self.only_clean_success = only_clean_success
        self.max_clean_steps = max_clean_steps
        self.auto_return_scan = auto_return_scan
        self._store = store or dataset_store
        self._read_ticks_fallback = read_ticks_fallback
        self._on_phase_change = on_phase_change

        self._primary_camera = (settings_repo.get("camera_device") or "").strip()
        self._lock = threading.Lock()
        self._frames: list[RecordedFrame] = []
        self._gate_open = False
        self._gate_close_at = 0.0
        self._gate_opened_at = 0.0
        self._total_motion_s = 0.0
        self._active_tool = ""
        self._stop_ev = threading.Event()
        self._thread: threading.Thread | None = None
        self._finished = False
        self._last_good_jpeg: bytes | None = None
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
            _, _, jpg = camera_hub.latest_jpeg(self._primary_camera, ensure_running=False, max_age_s=1.5)
            if jpg is not None:
                self._last_good_jpeg = jpg
            else:
                jpg = self._last_good_jpeg

        if jpg is None:
            return

        depth_jpg: bytes | None = None
        if not self.dry_run and self._primary_camera:
            try:
                from so101.domain.rgbd_perception import render_depth_colormap_jpeg
                from so101.hardware.depth_cam import depth_hub

                _, dw_c, dh_c, drot_c = camera_hub.get_camera_params_for_device(self._primary_camera)
                d_fr = depth_hub.peek_latest_for_rgb(
                    self._primary_camera,
                    width=dw_c,
                    height=dh_c,
                    rotate=drot_c,
                    ensure_running=False,
                    max_age_s=0.6,
                )
                if d_fr is not None:
                    depth_jpg = render_depth_colormap_jpeg(d_fr, quality=72)
            except Exception:
                depth_jpg = None

        with self._lock:
            self._frames.append(
                RecordedFrame(
                    timestamp_s=now,
                    state=state_vec,
                    gripper_goal_pct=g_goal_pct,
                    jpeg_bytes=jpg,
                    depth_jpeg_bytes=depth_jpg,
                )
            )

    def _sample_loop(self) -> None:
        period = 1.0 / float(self.fps)
        next_tick = time.monotonic()
        while not self._stop_ev.is_set():
            now = time.monotonic()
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
            self._gate_opened_at = time.monotonic()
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
        with self._lock:
            if not self.dry_run and self._gate_opened_at > 0.0:
                self._total_motion_s += max(0.0, time.monotonic() - self._gate_opened_at)
                self._gate_opened_at = 0.0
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
    ) -> dict[str, Any]:
        """会话结束：停止采样线程 → 四层门禁审查 → 成功入库 / 失败自动丢弃。"""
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
            motion_elapsed_s = 0.0 if self.dry_run else self._total_motion_s

        self._set_phase("auditing", f"正在审核轨迹（共 {len(frames)} 帧）...")
        audit = audit_agent_episode(
            final_status=final_status,
            steps=steps,
            frames=frames,
            only_clean_success=self.only_clean_success,
            max_clean_steps=self.max_clean_steps,
            target_fps=self.fps,
            motion_elapsed_s=motion_elapsed_s,
        )

        if not audit.accepted:
            self.outcome = "discarded"
            self.outcome_reason = audit.reason
            self._set_phase("discarded", audit.reason)
            logger.info("数采 Episode 自动丢弃 [%s/%s]: %s", self.slug, self.session_id, audit.reason)
            return {
                "outcome": "discarded",
                "reason": audit.reason,
                "frame_count": len(frames),
                "episode": None,
            }

        try:
            committed = self._store.commit_episode(
                self.slug,
                frames,
                session_id=self.session_id,
                steps=len(steps),
                summary=final_summary,
            )
            self.outcome = "committed"
            self.outcome_reason = (
                f"已入库 Episode #{committed['episode_index'] + 1:03d}（{committed['length']} 帧 / {committed['duration_s']}s）"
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

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._active_hook: EpisodeRecorderHook | None = None
        self._state: dict[str, Any] = {
            "active": False,
            "slug": None,
            "session_id": None,
            "phase": "idle",  # idle | preparing_scan | waiting_vlm | recording_motion | auditing | returning_scan | committed | discarded | error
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
        }

    def begin_session(
        self,
        *,
        slug: str,
        session_id: str,
        fps: int,
        dry_run: bool,
        only_clean_success: bool,
        max_clean_steps: int,
        auto_return_scan: bool,
        store: DatasetStore | None = None,
    ) -> EpisodeRecorderHook:
        with self._lock:
            if self._state["active"]:
                raise RuntimeError("已有数据采集任务正在进行，请等待当前条完成或先停止")
            if self._state["replaying"]:
                raise RuntimeError("正在执行真机开环回放验收，请等待回放完成")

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
                only_clean_success=only_clean_success,
                max_clean_steps=max_clean_steps,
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

    def finish_session(self, result: dict[str, Any]) -> None:
        with self._lock:
            self._active_hook = None
            fps = int(self._state.get("fps") or DEFAULT_FPS)
            fc = int(result.get("frame_count", self._state.get("frame_count", 0)))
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
