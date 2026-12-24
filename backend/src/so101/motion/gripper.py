"""夹爪安全执行、细小物体闭环稳力夹紧与过载泄压（严禁超力矩冲击 J6 齿轮）。"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable

from so101.domain.servo import GOAL_SPEED_MAX
from so101.hardware.servo_bus import REG_GOAL_SPEED, ServoBus, ServoError
from so101.kinematics.gripper import (
    gripper_close_tick,
    gripper_open_tick,
    gripper_relief_ticks,
    gripper_tick_to_pct,
    is_gripper_holding,
)
from so101.motion.trajectory import clamp_joint_tick_to_limits

logger = logging.getLogger(__name__)
GRIPPER_HIGH_LOAD_THRESHOLD = 380
GRIPPER_OPEN_TOL_TICKS = 55
GRIPPER_CLOSE_TOL_TICKS = 8
GRIPPER_SAFE_ACCEL = 24
GRIPPER_OPEN_SPEED = 900
GRIPPER_CLOSE_SPEED = 550
# 智能体放物松爪专用全速参数：仅 fast_release=True 全速弹开（254=25400 ticks/s² 非零最大加速度，严禁 Accel=0 冲击 J6 限位）；普通张爪保留原始速度
GRIPPER_RELEASE_SPEED = GOAL_SPEED_MAX
GRIPPER_RELEASE_ACCEL = 254
OVERLOAD_STATUS_BIT = 0x20

# J6 闭环稳力夹持目标区（STS3215 J6 EEPROM Overload_Torque=25%=250）：
# 保持在 150~225 之间：既能牢牢夹紧细小/光滑物体不掉落，又严格低于 250 过载阈值，永不触发 2s 过载卸力也不伤齿轮
GRIPPER_GRIP_LOAD_MIN = 150
GRIPPER_GRIP_LOAD_MAX = 225
GRIPPER_GRIP_MAX_PRELOAD_TICKS = 32


def _clamp_gripper_target_to_hw(target_tick: int, open_tick: int, close_tick: int) -> int:
    """将夹爪目标刻度约束在 6 号舵机真实 EEPROM 限位内（不再人为内缩闭/张端余量，保障细小物体贴合夹稳）。"""
    del open_tick, close_tick
    return clamp_joint_tick_to_limits(6, int(target_tick))


def _send_gripper_goal(
    bus: ServoBus,
    target_tick: int,
    speed: int,
    *,
    accel: int | None = None,
    after_torque_reset: bool = False,
) -> None:
    # 写 0x29..0x2F 原子帧（Accel + Goal_Position + Goal_Time=0 + Goal_Speed）并由 STS3215 自动上力矩，
    # 绝不先空写 Torque_Enable=1 触发 Goal=0 撞限位，也避免掉力矩期间单独写 0x2E 失效。
    if accel is not None and hasattr(bus, "set_goal_pos_ex"):
        bus.set_goal_pos_ex(6, target_tick, speed, accel, ignore_status=True)
        if after_torque_reset and hasattr(bus, "write_u16"):
            # 过载复位后在 Torque_Enable=1 确认态二次锁死目标速度，杜绝残留闭爪稳力 400 ticks/s
            bus.write_u16(6, REG_GOAL_SPEED, max(0, min(GOAL_SPEED_MAX, int(speed))), ignore_status=True)
        return
    if accel is not None and hasattr(bus, "sync_set_acceleration"):
        try:
            bus.sync_set_acceleration([6], accel)
        except ServoError:
            pass
    if hasattr(bus, "set_goal_with_speed"):
        bus.set_goal_with_speed(6, target_tick, speed, ignore_status=True)
    else:
        if hasattr(bus, "sync_set_goal_speeds"):
            try:
                bus.sync_set_goal_speeds({6: speed})
            except ServoError:
                pass
        bus.set_goal(6, target_tick, ignore_status=True)


def _signed_load_mag(raw_load: int | None) -> int:
    if raw_load is None:
        return 0
    v = int(raw_load)
    return v & 0x03FF if v >= 1024 else abs(v)


def _regulate_grip_force(
    bus: ServoBus,
    last_pos: int,
    initial_load: int,
    open_tick: int,
    close_tick: int,
    safe_close_bound: int,
) -> tuple[int, int, int]:
    """闭环稳力夹紧：把 J6 持物负载精准调到 150~225 安全黄金区（防细小物体滑落，且永不触发 250 过载卸力）。"""
    open_dir = 1 if open_tick >= close_tick else -1
    close_dir = -open_dir
    cur_pos = int(last_pos)
    cur_load = int(initial_load)

    # 起始预紧目标：若当前负载偏低先给微预紧，若已过高先锁当前位再微调，严禁越过 safe_close_bound
    if cur_load < GRIPPER_GRIP_LOAD_MIN:
        goal = _clamp_gripper_target_to_hw(cur_pos + 10 * close_dir, open_tick, close_tick)
    elif cur_load > GRIPPER_GRIP_LOAD_MAX:
        goal = _clamp_gripper_target_to_hw(cur_pos + 4 * open_dir, open_tick, close_tick)
    else:
        goal = _clamp_gripper_target_to_hw(cur_pos + 6 * close_dir, open_tick, close_tick)

    def _bound_goal(g: int) -> int:
        # 严格限制预紧深度 <= GRIPPER_GRIP_MAX_PRELOAD_TICKS 且绝不越过安全空闭边界
        if close_dir < 0:
            g = max(safe_close_bound, cur_pos - GRIPPER_GRIP_MAX_PRELOAD_TICKS, g)
        else:
            g = min(safe_close_bound, cur_pos + GRIPPER_GRIP_MAX_PRELOAD_TICKS, g)
        return _clamp_gripper_target_to_hw(g, open_tick, close_tick)

    goal = _bound_goal(goal)
    for _ in range(4):
        try:
            _send_gripper_goal(bus, goal, 400)
        except ServoError:
            break
        time.sleep(0.045)
        try:
            r = bus.read_status(6)
            if r.position is not None:
                cur_pos = int(r.position)
            if r.load is not None:
                cur_load = _signed_load_mag(r.load)
        except ServoError:
            break

        if GRIPPER_GRIP_LOAD_MIN <= cur_load <= GRIPPER_GRIP_LOAD_MAX:
            break
        if cur_load < GRIPPER_GRIP_LOAD_MIN:
            next_goal = _bound_goal(goal + 7 * close_dir)
            if next_goal == goal:
                break
            goal = next_goal
        else:
            # 负载 > 225：每次仅微退 4 tick（0.35°），把压力降到过载线(250)以下但绝不松爪掉落
            next_goal = _clamp_gripper_target_to_hw(goal + 4 * open_dir, open_tick, close_tick)
            if next_goal == goal:
                break
            goal = next_goal

    return cur_pos, goal, cur_load


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 4.0,
    abort_fn: Callable[[], bool] | None = None,
    *,
    fast_release: bool = False,
) -> dict[str, Any]:
    """柔顺开合夹爪、细小物体闭环稳力夹紧与过载泄压；支持放物全速松爪，严禁超额定力矩(500)或 Accel=0 冲击 J6 齿轮。"""
    open_tick = gripper_open_tick()
    close_tick = gripper_close_tick()
    safe_close_bound = _clamp_gripper_target_to_hw(close_tick, open_tick, close_tick)
    raw_target = open_tick if open_gripper else close_tick
    target_tick = _clamp_gripper_target_to_hw(raw_target, open_tick, close_tick)
    use_fast_release = bool(open_gripper and fast_release)
    cmd_speed = GRIPPER_RELEASE_SPEED if use_fast_release else (GRIPPER_OPEN_SPEED if open_gripper else GRIPPER_CLOSE_SPEED)
    cmd_accel = GRIPPER_RELEASE_ACCEL if use_fast_release else GRIPPER_SAFE_ACCEL
    open_dir = 1 if open_tick >= close_tick else -1

    start_pos = safe_close_bound if open_gripper else open_tick
    initial_error: str | None = None
    initial_status_bits = 0
    try:
        r0 = bus.read_status(6)
        if r0.position is not None:
            start_pos = int(r0.position)
        initial_error = getattr(r0, "error", None)
        initial_status_bits = int(getattr(r0, "status_bits", 0) or 0)
    except ServoError:
        pass

    # 若 J6 已经处于闭合安全边界内侧且本次是闭合指令，绝不再往硬限位方向继续压
    if not open_gripper:
        if open_tick >= close_tick and start_pos <= target_tick:
            target_tick = start_pos
        elif open_tick < close_tick and start_pos >= target_tick:
            target_tick = start_pos

    need_initial_reset = bool(initial_error) or bool(initial_status_bits & OVERLOAD_STATUS_BIT)
    did_torque_reset = False
    if need_initial_reset:
        try:
            bus.set_torque(6, False, ignore_status=True)
            time.sleep(0.04)
            did_torque_reset = True
        except ServoError:
            pass

    # 始终保持非零加速度并在复位之后原子下发加速度、目标位置、Goal_Time=0 与速度，绝不使用 Accel=0 猛击机械限位
    _send_gripper_goal(bus, target_tick, cmd_speed, accel=cmd_accel, after_torque_reset=did_torque_reset)
    try:
        from so101.hardware.runtime import runtime as _rt
        _rt.note_live_motion({6: start_pos}, gripper_goal_tick=target_tick)
    except Exception:
        pass

    t0 = time.monotonic()
    hist: list[int] = []
    pos_hist: list[tuple[float, int]] = []
    load_hist: list[int] = []
    last_pos = start_pos
    last_load = 0
    last_error: str | None = initial_error
    aborted = False
    converged = False
    reset_attempted = False
    reset_at_t = 0.0
    high_load_stall_since: float | None = None

    def _settled_within(now_t: float, window_s: float, min_samples: int, max_delta: int) -> bool:
        if len(pos_hist) < min_samples or pos_hist[0][0] > now_t - window_s:
            return False
        cutoff = now_t - window_s
        window_vals = [p for ts, p in pos_hist if ts >= cutoff]
        if len(window_vals) < min_samples:
            return False
        return max(abs(window_vals[-1] - x) for x in window_vals) <= max_delta

    while time.monotonic() - t0 < timeout_s:
        if abort_fn is not None and abort_fn():
            aborted = True
            break
        try:
            r = bus.read_status(6)
            if r.position is not None:
                last_pos = int(r.position)
            if r.load is not None:
                last_load = _signed_load_mag(r.load)
                load_hist.append(last_load)
            last_error = getattr(r, "error", None)
        except ServoError:
            pass
        now = time.monotonic()
        try:
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=target_tick)
        except Exception:
            pass
        hist.append(last_pos)
        pos_hist.append((now, last_pos))
        tol = GRIPPER_OPEN_TOL_TICKS if open_gripper else GRIPPER_CLOSE_TOL_TICKS
        if abs(last_pos - target_tick) <= tol:
            converged = True
            break

        moved_far = abs(last_pos - start_pos) > 12

        # 轻度过载复位：按真实时间窗口（>=0.22s）判定起步受阻，避免 10ms 轮询误触发卡顿
        if (
            open_gripper
            and not moved_far
            and not reset_attempted
            and len(hist) >= 5
            and (now - t0) >= 0.22
            and abs(last_pos - target_tick) > GRIPPER_OPEN_TOL_TICKS
        ):
            reset_attempted = True
            reset_at_t = now
            high_load_stall_since = None
            logger.warning(
                "J6 张爪起步受阻（pos=%d, target=%d, load=%d），在额定力矩内复位过载重试一次",
                last_pos,
                target_tick,
                last_load,
            )
            try:
                bus.set_torque(6, False, ignore_status=True)
                time.sleep(0.04)
                _send_gripper_goal(bus, target_tick, cmd_speed, accel=cmd_accel, after_torque_reset=True)
            except ServoError:
                pass
            time.sleep(0.03)
            continue

        # 闭爪接触物体快速收敛：连续 3 拍负载 >= 180 且位移 <= 4 tick，立即转入闭环稳力夹持，不等撞死
        if (
            not open_gripper
            and last_load >= 180
            and len(hist) >= 3
            and max(abs(hist[-1] - x) for x in hist[-3:]) <= 4
        ):
            converged = True
            break

        # 高负载连续堵转保护：按真实时间窗口持续 >=0.30s 高负载且几乎不动才中止，防止 10ms 轮询缩水误停
        if last_load >= GRIPPER_HIGH_LOAD_THRESHOLD and _settled_within(now, 0.09, min_samples=3, max_delta=4):
            if high_load_stall_since is None:
                high_load_stall_since = now
        else:
            high_load_stall_since = None

        if high_load_stall_since is not None and (now - high_load_stall_since) >= 0.30:
            if not open_gripper and moved_far:
                converged = True
            break

        if open_gripper:
            if moved_far and (not reset_attempted or (now - reset_at_t) >= 0.22):
                if use_fast_release and abs(last_pos - target_tick) > 200:
                    if _settled_within(now, 0.22, min_samples=8, max_delta=6):
                        converged = True
                        break
                elif _settled_within(now, 0.15, min_samples=5, max_delta=6):
                    converged = True
                    break
            if reset_attempted and (now - reset_at_t) >= 0.35 and _settled_within(now, 0.28, min_samples=6, max_delta=6):
                break
        else:
            stall_window = 4 if moved_far else 10
            if len(hist) >= stall_window and max(abs(hist[-1] - x) for x in hist[-stall_window:]) <= 6:
                converged = True
                break
        time.sleep(0.010 if use_fast_release else 0.030)

    settled_load = (
        int(round(sum(load_hist[-3:]) / len(load_hist[-3:])))
        if load_hist
        else last_load
    )
    eval_load: int | None = settled_load if load_hist else None

    timed_out = (not aborted) and (not converged)
    limit_warning = ""
    final_goal = target_tick

    if (
        not aborted
        and open_gripper
        and (
            timed_out
            or (settled_load >= GRIPPER_HIGH_LOAD_THRESHOLD and abs(last_pos - target_tick) > 25)
        )
    ):
        relief = min(25, max(10, gripper_relief_ticks()))
        safe_goal = _clamp_gripper_target_to_hw(last_pos - relief * open_dir, open_tick, close_tick)
        final_goal = safe_goal
        try:
            bus.set_goal(6, safe_goal, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=safe_goal)
        except Exception:
            pass
        if timed_out:
            limit_warning = "张爪超时受阻，已自动泄压保护"
        else:
            limit_warning = "张爪触及限位，已自动泄压"
        logger.warning(limit_warning)
    elif timed_out:
        # 闭爪超时绝不向张开方向反向弹回（防松脱或误判），仅原地保持卸压
        final_goal = last_pos
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except Exception:
            pass
        limit_warning = "夹爪动作超时，已原地保持"
        logger.warning(limit_warning)

    holding = False
    contact_tick: int | None = None
    if not open_gripper and not aborted:
        holding = is_gripper_holding(last_pos, load=eval_load)
        if holding and not limit_warning:
            contact_tick = last_pos
            # 有效持物（含细小物体）：闭环调节夹持力到 150~225 黄金区间，稳夹不掉且绝不触发 250 过载卸力
            last_pos, held_goal, settled_load = _regulate_grip_force(
                bus,
                last_pos,
                settled_load,
                open_tick,
                close_tick,
                safe_close_bound,
            )
            final_goal = held_goal
            try:
                from so101.hardware.runtime import runtime as _rt
                _rt.note_live_motion({6: last_pos}, gripper_goal_tick=held_goal)
            except Exception:
                pass
        elif not holding and not limit_warning and abs(last_pos - target_tick) > 2:
            # 空闭到位原地锁止，绝不向张开方向回退影响下一次细小物体夹持精度
            final_goal = last_pos
            try:
                bus.set_goal(6, last_pos, ignore_status=True)
                from so101.hardware.runtime import runtime as _rt
                _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
            except Exception:
                pass
    elif open_gripper and not aborted and not limit_warning and abs(last_pos - target_tick) > 4:
        final_goal = last_pos
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except Exception:
            pass

    elapsed_s = round(time.monotonic() - t0, 2)
    logger.info(
        "J6 %s position=%s goal=%s load=%s holding=%s aborted=%s warning=%s elapsed=%.2fs fast=%s",
        "open" if open_gripper else "close",
        last_pos,
        final_goal,
        settled_load,
        holding,
        aborted,
        limit_warning,
        elapsed_s,
        use_fast_release,
    )
    return {
        "open": open_gripper,
        "gripper_goal_tick": final_goal,
        "contact_tick": contact_tick,
        "aborted": aborted,
        "timed_out": timed_out,
        "warning": limit_warning,
        "gripper_tick": last_pos,
        "gripper_pct": gripper_tick_to_pct(last_pos),
        "holding": holding,
        "load": settled_load,
        "elapsed_s": elapsed_s,
    }
