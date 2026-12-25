"""SO-101 真机 ACT 闭环策略执行器（30Hz 动作块平滑执行、速度/限位护栏、硬件急停与持物收口）。"""
from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

from so101 import kinematics
from so101.agent.state import state as agent_state
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.dataset.recorder import dataset_collector
from so101.dataset.schema import DEFAULT_FPS, state_vec_to_ticks, ticks_to_state_vec
from so101.domain.vision import load_handeye_calibration
from so101.hardware.camera_hub import camera_hub
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.motion.presets import safe_move_to_preset
from so101.motion.trajectory import DEFAULT_SERVO_ACCEL, clamp_joint_tick_to_limits
from so101.policy.registry import inspect_model, resolve_pretrained_dir
from so101.repositories import settings_repo

if TYPE_CHECKING:
    from so101.policy.act_model import ACTPolicyRuntime

logger = logging.getLogger(__name__)

# 安全单拍（33ms）最大位移步幅（ticks），防止策略偶发跳变导致猛甩
MAX_STEP_TICKS_ARM = 65
MAX_STEP_TICKS_GRIPPER = 110
# ACT 闭环真实持物判定阈值（防张爪 65~70% 落在 hold_max 内误判「已夹持」提前收口）
POLICY_HOLD_SQUEEZE_PCT = 3.0
POLICY_HOLD_LOAD_MIN = 80
POLICY_HOLD_MAX_CMD_PCT = 55.0
POLICY_CLOSE_DROP_PCT = 12.0


def _decode_servo_load(raw: int | float | None) -> int | None:
    """解码 Feetech STS3215 符号-幅值负载寄存器（bit10 为方向位，低 10 位为幅值）。"""
    if not isinstance(raw, (int, float)) or isinstance(raw, bool):
        return None
    if isinstance(raw, float) and not math.isfinite(raw):
        return None
    val = int(raw)
    return (val & 0x03FF) if val >= 1024 else abs(val)


def _is_policy_holding(
    g_tick: int,
    *,
    g_cmd_pct: float,
    g_load: int | float | None,
    close_commanded: bool,
) -> bool:
    """ACT 闭环执行期真实持物判定：区分「真正闭爪夹住物体」与「空爪张开落在 hold_max 以下」。"""
    if not close_commanded:
        return False
    if not kinematics.is_gripper_holding(g_tick, load=g_load):
        return False
    g_cur_pct = float(kinematics.gripper_tick_to_pct(g_tick))
    # 正在明确张爪释放时不算持物
    if float(g_cmd_pct) > g_cur_pct + 4.0:
        return False
    # 满足任一物理闭爪证据：存在压紧过冲（实测 > 目标 >=3%）、检测到真实夹持负载、或目标开度已收窄至 <=55%
    has_squeeze = (g_cur_pct - float(g_cmd_pct)) >= POLICY_HOLD_SQUEEZE_PCT
    has_load = g_load is not None and float(g_load) >= POLICY_HOLD_LOAD_MIN
    closed_deep = float(g_cmd_pct) <= POLICY_HOLD_MAX_CMD_PCT
    return bool(has_squeeze or has_load or closed_deep)


def _align_scan_target_for_policy(
    target: dict[int, int],
    state_stats: tuple[list[float], list[float]] | None,
) -> tuple[dict[int, int], str | None]:
    """若模型训练期 J5 腕角高度集中（std <= 12°）且与当前扫描位相差 >=25°（如旧标定 -90° vs 新标定 0°），
    启动前在扫描位自动对齐 J5 腕角，使初始状态与腕部画面朝向匹配训练分布。"""
    if state_stats is None or 5 not in target:
        return target, None
    mean_v, std_v = state_stats
    if len(mean_v) < 5 or len(std_v) < 5:
        return target, None
    j5_mean = float(mean_v[4])
    j5_std = abs(float(std_v[4]))
    cur_scan_j5 = float(kinematics.joint_tick_to_deg(5, target[5]))
    if j5_std > 12.0 or abs(j5_mean - cur_scan_j5) < 25.0:
        return target, None
    aligned_tick = clamp_joint_tick_to_limits(5, kinematics.joint_deg_to_tick(5, j5_mean))
    aligned_deg = float(kinematics.joint_tick_to_deg(5, aligned_tick))
    if abs(aligned_deg - j5_mean) > 10.0:
        return target, None
    aligned = dict(target)
    aligned[5] = aligned_tick
    note = f"已自动对齐策略训练腕角 J5: {cur_scan_j5:.1f}° → {aligned_deg:.1f}°"
    return aligned, note


@dataclass(frozen=True)
class PolicyRunSpec:
    model_id: str
    fps: int = DEFAULT_FPS
    n_action_steps: int = 25  # 每次推理执行的动作步数（<= chunk_size）
    max_duration_s: float = 20.0
    speed_scale: float = 0.85  # 0.3..1.0，硬件速度安全系数
    auto_scan_start: bool = True  # 启动前先平滑归标定扫描位（对齐训练集首帧分布）
    stop_on_hold: bool = True  # 抓稳并抬离稳定后自动收口（夹爪泄压防过热）


class ACTPolicyRunner:
    """线程安全的单例真机 ACT 策略执行器（支持模型常驻缓存、急停秒停与实时遥测）。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._abort_ev = threading.Event()
        self._cached_model_id: str | None = None
        self._cached_runtime: ACTPolicyRuntime | None = None
        self._state: dict[str, Any] = {
            "running": False,
            "model_id": None,
            "phase": "idle",  # idle | loading | moving_scan | running | success | stopped | timeout | error
            "detail": "",
            "chunk_count": 0,
            "step_count": 0,
            "fps": DEFAULT_FPS,
            "last_infer_ms": 0.0,
            "avg_infer_ms": 0.0,
            "elapsed_s": 0.0,
            "holding": False,
            "last_state": [],
            "last_action": [],
            "summary": "",
            "error": "",
        }

    def _get_or_load_runtime(self, model_id: str) -> ACTPolicyRuntime:
        with self._lock:
            if self._cached_model_id == model_id and self._cached_runtime is not None:
                return self._cached_runtime
        try:
            from so101.policy.act_model import ACTPolicyRuntime
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                f"缺少本地 ACT 策略推理依赖 ({exc.name})，请先执行: .venv/bin/python -m pip install -e './backend[policy]'"
            ) from exc
        pretrained = resolve_pretrained_dir(model_id)
        rt = ACTPolicyRuntime(pretrained, device="cpu")
        with self._lock:
            self._cached_model_id = model_id
            self._cached_runtime = rt
        return rt

    def invalidate_model_cache(self, model_id: str | None = None) -> None:
        with self._lock:
            if model_id is None or self._cached_model_id == model_id:
                self._cached_model_id = None
                self._cached_runtime = None

    def _update(self, **kwargs: Any) -> None:
        with self._lock:
            self._state.update(kwargs)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def is_running(self) -> bool:
        with self._lock:
            return bool(self._state["running"])

    def request_stop(self) -> None:
        self._abort_ev.set()

    def _aborted(self) -> bool:
        return self._abort_ev.is_set() or agent_state.abort_event.is_set()

    def start(self, spec: PolicyRunSpec) -> dict[str, Any]:
        # 校验模型存在
        inspect_model(spec.model_id)

        if agent_state.running or dataset_collector.snapshot().get("active") or dataset_collector.is_replaying():
            raise RuntimeError("机械臂正忙（智能体/数采/回放运行中），请先停止当前任务")

        bus = runtime.bus()
        cur_ticks = runtime.get_servo_ticks()
        if len(cur_ticks) < 6:
            raise RuntimeError("未读取到 6 轴舵机实时位置，请检查串口连接")

        primary_cam = (settings_repo.get("camera_device") or "").strip()
        if not primary_cam:
            raise RuntimeError("未配置腕部相机，请先前往「设置 → 相机」选择设备")

        with self._lock:
            if self._state["running"]:
                raise RuntimeError("ACT 策略正在运行中，请先停止")
            self._abort_ev.clear()
            agent_state.abort_event.clear()
            self._state.update(
                {
                    "running": True,
                    "model_id": spec.model_id,
                    "phase": "loading",
                    "detail": "正在加载 ACT 权重并预热 CPU 推理引擎...",
                    "chunk_count": 0,
                    "step_count": 0,
                    "fps": spec.fps,
                    "last_infer_ms": 0.0,
                    "avg_infer_ms": 0.0,
                    "elapsed_s": 0.0,
                    "holding": False,
                    "last_state": [],
                    "last_action": [],
                    "summary": "",
                    "error": "",
                }
            )

        req_uid = get_current_user_id()
        req_uname = get_current_username()
        threading.Thread(
            target=run_in_user_context,
            args=(req_uid, req_uname, self._run_loop, spec, bus, primary_cam),
            daemon=True,
            name=f"act-{spec.model_id}",
        ).start()
        return {"ok": True, "model_id": spec.model_id}

    def _safe_move_to_scan_pose(
        self,
        bus: ServoBus,
        cur_ticks: dict[int, int],
        *,
        policy: ACTPolicyRuntime | None = None,
    ) -> dict[int, int]:
        calib = load_handeye_calibration()
        raw_st = calib.get("scan_ticks") if isinstance(calib, dict) else None
        if not isinstance(raw_st, dict) or len(raw_st) < 5:
            return cur_ticks
        target = {int(k): int(v) for k, v in raw_st.items()}
        # 训练首帧为张爪扫描位；但若当前夹爪在持物区则保持原开度防高空掉物
        cur_g = cur_ticks.get(6, kinematics.gripper_open_tick())
        target[6] = cur_g if kinematics.is_gripper_holding(cur_g) else kinematics.gripper_open_tick()
        stats = policy.state_stats() if (policy is not None and hasattr(policy, "state_stats")) else None
        target, align_note = _align_scan_target_for_policy(target, stats)
        if align_note:
            logger.info("ACT 扫描位兼容对齐: %s", align_note)
            self._update(phase="moving_scan", detail=f"正在平滑移动至扫描位（{align_note}）...")
        else:
            self._update(phase="moving_scan", detail="正在平滑移动至扫描位（对齐策略初始分布）...")
        _, mr = safe_move_to_preset(bus, cur_ticks, target, abort_fn=self._aborted)
        return dict(mr.achieved_ticks)

    def _apply_gripper_relief_if_holding(self, bus: ServoBus, cur_ticks: dict[int, int]) -> None:
        """持物结束时给夹爪做微回退泄压，防止长时间顶死过热。"""
        g_pos = cur_ticks.get(6)
        if g_pos is None or not kinematics.is_gripper_holding(g_pos):
            return
        open_t = kinematics.gripper_open_tick()
        close_t = kinematics.gripper_close_tick()
        relief = kinematics.gripper_relief_ticks()
        open_dir = 1 if open_t >= close_t else -1
        step = min(12, max(0, int(relief)))
        if open_dir > 0:
            safe_goal = min(open_t, g_pos + step)
        else:
            safe_goal = max(open_t, g_pos - step)
        try:
            bus.set_goal(6, safe_goal, ignore_status=True)
        except ServoError:
            pass

    def _run_loop(self, spec: PolicyRunSpec, bus: ServoBus, primary_cam: str) -> None:
        t_start = time.monotonic()
        final_phase = "stopped"
        final_summary = ""
        final_error = ""
        infer_times: list[float] = []
        chunk_count = 0
        step_count = 0
        holding_now = False
        cur_ticks = runtime.get_servo_ticks()

        try:
            # 1. 加载模型 & 预热相机
            policy = self._get_or_load_runtime(spec.model_id)
            camera_hub.latest_jpeg(primary_cam, ensure_running=True)

            # 首次加载时用当前帧预热 1 次推理（消除首帧 1s JIT 抖动）
            _, _, warm_jpg = camera_hub.latest_jpeg(primary_cam, ensure_running=True, max_age_s=2.0)
            if warm_jpg is not None and len(cur_ticks) >= 6:
                policy.predict_chunk(ticks_to_state_vec(cur_ticks), warm_jpg)

            if self._aborted():
                final_phase = "stopped"
                final_summary = "启动阶段已急停中止"
                return

            # 2. 平滑归位到标定扫描位（自动对齐模型训练期 J5 腕角分布）
            if spec.auto_scan_start:
                cur_ticks = self._safe_move_to_scan_pose(bus, cur_ticks, policy=policy)
                if self._aborted():
                    final_phase = "stopped"
                    final_summary = "归扫描位阶段已急停中止"
                    return
                time.sleep(0.18)

            # 3. 写入硬件安全加速度与速度上限
            scale = max(0.3, min(1.0, float(spec.speed_scale)))
            goal_spd = int(round(1500 * scale))
            try:
                cur_lock = runtime.get_servo_ticks()
                lock_map = {sid: int(cur_lock[sid]) for sid in range(1, 7) if sid in cur_lock}
                if lock_map:
                    bus.sync_set_goals(lock_map)
                bus.sync_set_torque([1, 2, 3, 4, 5, 6], True)
                if hasattr(bus, "sync_set_acceleration"):
                    bus.sync_set_acceleration([1, 2, 3, 4, 5], DEFAULT_SERVO_ACCEL)
                if hasattr(bus, "sync_set_goal_speeds"):
                    bus.sync_set_goal_speeds({sid: goal_spd for sid in range(1, 7)})
            except ServoError as exc:
                raise RuntimeError(f"初始化舵机力矩/速度失败: {exc}") from exc

            calib = load_handeye_calibration()
            surface_z_mm = float(calib["surface_z_mm"]) if isinstance(calib, dict) and calib.get("surface_z_mm") is not None else 0.0

            fps = max(10, min(30, int(spec.fps)))
            period = 1.0 / float(fps)
            n_exec = max(5, min(policy.chunk_size, int(spec.n_action_steps)))
            deadline = time.monotonic() + max(3.0, min(60.0, float(spec.max_duration_s)))

            last_cmd_ticks = dict(cur_ticks)
            prev_action_vec: np.ndarray | None = None
            hold_still_streak = 0
            init_g_pct = float(kinematics.gripper_tick_to_pct(cur_ticks.get(6, kinematics.gripper_open_tick())))
            peak_open_pct = init_g_pct
            close_commanded = False

            self._update(phase="running", detail="ACT 闭环策略运行中...")

            while time.monotonic() < deadline:
                if self._aborted():
                    final_phase = "stopped"
                    final_summary = "用户主动急停中断"
                    break

                # 硬件健康保护（严重欠压等 critical 立即锁停；温度只告警不锁停）
                health = runtime.health_snapshot()
                if health.get("level") == "critical":
                    alerts = "；".join(health.get("alerts") or ["硬件异常"])
                    runtime.freeze_in_place()
                    final_phase = "error"
                    final_error = f"硬件健康保护触发软停：{alerts}"
                    break

                # 取最新同步观测（6 轴实测状态 + 腕部最新 RGB 帧）
                snap_ticks, _ = runtime.get_live_motion_snapshot()
                if len(snap_ticks) >= 6:
                    cur_ticks = snap_ticks
                state_vec = ticks_to_state_vec(cur_ticks)

                _, _, jpg = camera_hub.latest_jpeg(primary_cam, ensure_running=False, max_age_s=1.5)
                if jpg is None:
                    jpg = camera_hub.capture_fresh_jpeg(primary_cam, timeout_s=1.5, max_age_s=1.5)

                # 推理整块动作 (chunk_size, 6)
                chunk, infer_ms = policy.predict_chunk(state_vec, jpg)
                chunk_count += 1
                infer_times.append(infer_ms)
                avg_ms = round(float(np.mean(infer_times)), 1)

                # 块间平滑过渡：将新块前 3 步与上一步目标轻柔融合，消除重规划微抖
                exec_chunk = chunk[:n_exec].copy()
                if prev_action_vec is not None and len(exec_chunk) >= 3:
                    for k, alpha in enumerate((0.45, 0.72, 0.90)):
                        exec_chunk[k] = prev_action_vec * (1.0 - alpha) + exec_chunk[k] * alpha

                # 首次起动防跳变检查：若首步与当前实测差 > 35 ticks，先余弦柔和接入
                first_ticks = state_vec_to_ticks(exec_chunk[0].tolist())
                init_gap = max(abs(first_ticks[sid] - last_cmd_ticks.get(sid, first_ticks[sid])) for sid in range(1, 6))
                if chunk_count == 1 and init_gap > 35:
                    ramp_n = min(45, max(5, int(math.ceil(init_gap / 25.0))))
                    start_snap = dict(last_cmd_ticks)
                    for r_i in range(1, ramp_n + 1):
                        if self._aborted():
                            break
                        w = 0.5 * (1.0 - math.cos(math.pi * r_i / ramp_n))
                        ramp_cmd = {
                            sid: clamp_joint_tick_to_limits(
                                sid,
                                int(round(start_snap[sid] + (first_ticks[sid] - start_snap[sid]) * w)),
                            )
                            for sid in range(1, 7)
                        }
                        bus.sync_set_goals(ramp_cmd)
                        last_cmd_ticks = ramp_cmd
                        time.sleep(period)

                # 以 30Hz 节拍下发当前动作块
                chunk_t0 = time.monotonic()
                completed_by_hold = False
                for step_i in range(len(exec_chunk)):
                    if self._aborted() or time.monotonic() >= deadline:
                        break
                    act_vec = exec_chunk[step_i]
                    raw_tgt = state_vec_to_ticks(act_vec.tolist())

                    # 单拍步幅限幅 + 关节限位双重裁剪
                    safe_cmd: dict[int, int] = {}
                    for sid in range(1, 7):
                        cap = MAX_STEP_TICKS_GRIPPER if sid == 6 else MAX_STEP_TICKS_ARM
                        prev_t = last_cmd_ticks.get(sid, raw_tgt[sid])
                        stepped = max(prev_t - cap, min(prev_t + cap, raw_tgt[sid]))
                        safe_cmd[sid] = clamp_joint_tick_to_limits(sid, stepped)

                    bus.sync_set_goals(safe_cmd)
                    last_cmd_ticks = safe_cmd
                    prev_action_vec = act_vec
                    step_count += 1

                    # 刷新实时状态 & 真实持物抬离完成检测（区分主动闭爪夹物 vs 张爪悬空误判）
                    live_ticks, _ = runtime.get_live_motion_snapshot()
                    if len(live_ticks) >= 6:
                        cur_ticks = live_ticks
                    g_tick = cur_ticks.get(6, kinematics.gripper_open_tick())
                    g_cur_pct = float(kinematics.gripper_tick_to_pct(g_tick))
                    g_cmd_pct = float(act_vec[5])
                    peak_open_pct = max(peak_open_pct, g_cur_pct, g_cmd_pct)
                    if g_cmd_pct <= peak_open_pct - POLICY_CLOSE_DROP_PCT or (g_cur_pct - g_cmd_pct) >= 3.5:
                        close_commanded = True
                    elif g_cmd_pct >= g_cur_pct + 5.0 and g_cmd_pct >= 62.0:
                        close_commanded = False
                    s6_snap = runtime.servos().get("6") or {}
                    g_load = _decode_servo_load(s6_snap.get("load"))
                    holding_now = _is_policy_holding(
                        g_tick,
                        g_cmd_pct=g_cmd_pct,
                        g_load=g_load,
                        close_commanded=close_commanded,
                    )

                    if step_i % 3 == 0:
                        self._update(
                            chunk_count=chunk_count,
                            step_count=step_count,
                            last_infer_ms=infer_ms,
                            avg_infer_ms=avg_ms,
                            elapsed_s=round(time.monotonic() - t_start, 1),
                            holding=holding_now,
                            last_state=[round(float(x), 1) for x in ticks_to_state_vec(cur_ticks)],
                            last_action=[round(float(x), 1) for x in act_vec.tolist()],
                            detail=f"ACT 闭环执行中 · 第 {chunk_count} 块（推理 {infer_ms:.0f}ms）",
                        )

                    if spec.stop_on_hold and step_count >= 45:
                        pose_now = kinematics.fk_ticks(cur_ticks)
                        lifted = pose_now["z_mm"] >= (surface_z_mm + 65.0)
                        action_still = (
                            step_i > 0
                            and float(np.max(np.abs(exec_chunk[step_i, :5] - exec_chunk[step_i - 1, :5]))) < 1.2
                        )
                        if holding_now and lifted and action_still:
                            hold_still_streak += 1
                        else:
                            hold_still_streak = 0
                        if hold_still_streak >= 14:
                            # 结案前直读一次 J6 硬件位置+负载做终审，防空爪误收口
                            verified_hold = holding_now
                            try:
                                r6 = bus.read_status(6)
                                if not r6.error and r6.position is not None:
                                    r6_load = _decode_servo_load(r6.load)
                                    verified_hold = _is_policy_holding(
                                        int(r6.position),
                                        g_cmd_pct=g_cmd_pct,
                                        g_load=r6_load,
                                        close_commanded=close_commanded,
                                    )
                                    cur_ticks[6] = int(r6.position)
                            except Exception:
                                pass
                            if verified_hold:
                                completed_by_hold = True
                                break
                            hold_still_streak = 0

                    next_t = chunk_t0 + (step_i + 1) * period
                    rem = next_t - time.monotonic()
                    if rem > 0:
                        time.sleep(rem)

                if completed_by_hold:
                    self._apply_gripper_relief_if_holding(bus, cur_ticks)
                    final_phase = "success"
                    final_summary = (
                        f"ACT 闭环抓取完成：夹爪稳定持物并抬离桌面（共 {chunk_count} 块 / {step_count} 步，"
                        f"平均推理 {avg_ms:.0f}ms，总耗时 {time.monotonic() - t_start:.1f}s）"
                    )
                    break
            else:
                self._apply_gripper_relief_if_holding(bus, cur_ticks)
                final_phase = "success" if holding_now else "timeout"
                final_summary = (
                    f"达到运行上限 {spec.max_duration_s:.0f}s，当前已稳稳夹持物体"
                    if holding_now
                    else f"达到最大运行时长 {spec.max_duration_s:.0f}s，已安全停机"
                )
        except Exception as exc:
            logger.exception("ACT 策略运行异常")
            final_phase = "error"
            final_error = str(exc)
            final_summary = f"ACT 执行异常: {exc}"
        finally:
            if self._aborted():
                try:
                    runtime.freeze_in_place()
                except Exception:
                    pass
            avg_final = round(float(np.mean(infer_times)), 1) if infer_times else 0.0
            self._update(
                running=False,
                phase=final_phase,
                detail=final_summary or final_error,
                chunk_count=chunk_count,
                step_count=step_count,
                avg_infer_ms=avg_final,
                elapsed_s=round(time.monotonic() - t_start, 1),
                holding=holding_now,
                summary=final_summary,
                error=final_error,
            )


policy_runner = ACTPolicyRunner()
