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
GRIPPER_SAFE_ACCEL = 68
GRIPPER_OPEN_SPEED = 900
GRIPPER_CLOSE_SPEED = 1350
# 智能体放物松爪专用全速参数：仅 fast_release=True 全速弹开（254=25400 ticks/s² 非零最大加速度，严禁 Accel=0 冲击 J6 限位）；普通张爪保留原始速度
GRIPPER_RELEASE_SPEED = GOAL_SPEED_MAX
GRIPPER_RELEASE_ACCEL = 254
OVERLOAD_STATUS_BIT = 0x20

# J6 闭环稳力夹持目标区（STS3215 J6 EEPROM Overload_Torque=25%=250）：
# 保持在 180~235 之间：持续输出稳固夹紧力防光滑/重物滑落，又严格低于 250 过载阈值避免 2s 过载卸力或伤齿轮
GRIPPER_GRIP_LOAD_MIN = 180
GRIPPER_GRIP_LOAD_MAX = 235
GRIPPER_GRIP_MIN_PRELOAD_TICKS = 8
GRIPPER_GRIP_INIT_PRELOAD_TICKS = 18
GRIPPER_GRIP_MAX_PRELOAD_TICKS = 64
GRIPPER_REGULATE_SPEED = 1800
GRIPPER_REGULATE_ACCEL = 120
GRIPPER_MAINTAIN_INTERVAL_S = 0.12
GRIPPER_MAINTAIN_LOAD_MAX = 260


def _clamp_gripper_target_to_hw(target_tick: int, open_tick: int, close_tick: int) -> int:
    """将夹爪目标刻度约束在 6 号舵机真实 EEPROM 限位内（不再人为内缩闭/张端余量，保障细小物体贴合夹稳）。"""
    del open_tick, close_tick
    return clamp_joint_tick_to_limits(6, int(target_tick))


def _clamp_closing_preload_goal(
    goal_tick: int,
    cur_pos: int,
    open_tick: int,
    close_tick: int,
    safe_close_bound: int,
) -> int:
    """将持物目标严格锁在 cur_pos 的闭合侧 [MIN_PRELOAD, MAX_PRELOAD] 区间内，绝不允许越过 cur_pos 走向张开侧。"""
    close_dir = -1 if open_tick >= close_tick else 1
    g = int(goal_tick)
    if close_dir < 0:
        deep_bound = max(safe_close_bound, int(cur_pos) - GRIPPER_GRIP_MAX_PRELOAD_TICKS)
        shallow_bound = max(safe_close_bound, int(cur_pos) - GRIPPER_GRIP_MIN_PRELOAD_TICKS)
        g = max(deep_bound, min(shallow_bound, g))
    else:
        shallow_bound = min(safe_close_bound, int(cur_pos) + GRIPPER_GRIP_MIN_PRELOAD_TICKS)
        deep_bound = min(safe_close_bound, int(cur_pos) + GRIPPER_GRIP_MAX_PRELOAD_TICKS)
        g = max(shallow_bound, min(deep_bound, g))
    return _clamp_gripper_target_to_hw(g, open_tick, close_tick)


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
    """闭环稳力夹紧：把 J6 持物负载精准调到 180~235 黄金区，且目标刻度严格锁在闭合侧绝不反向松爪。"""
    open_dir = 1 if open_tick >= close_tick else -1
    close_dir = -open_dir
    cur_pos = int(last_pos)
    cur_load = int(initial_load)

    # 无论初始负载偏低还是因闭爪直指 close_tick 冲高到 500，目标一律落在 cur_pos 的闭合侧：
    # 严禁从 cur_pos + open_dir 起步（旧实现在内部斜坡回退延迟期间连续 +4*open_dir 导致 goal 跑到张开侧 +20~+74 tick 彻底卸力）。
    if cur_load < GRIPPER_GRIP_LOAD_MIN:
        init_preload = GRIPPER_GRIP_INIT_PRELOAD_TICKS + 4
    else:
        init_preload = GRIPPER_GRIP_INIT_PRELOAD_TICKS
    goal = _clamp_closing_preload_goal(
        cur_pos + init_preload * close_dir,
        cur_pos,
        open_tick,
        close_tick,
        safe_close_bound,
    )
    sent_goal = goal
    unwinding_high_load = cur_load > GRIPPER_GRIP_LOAD_MAX

    for step in range(5):
        try:
            _send_gripper_goal(
                bus,
                goal,
                GRIPPER_REGULATE_SPEED,
                accel=GRIPPER_REGULATE_ACCEL,
            )
            sent_goal = goal
        except ServoError:
            break
        # 首次从高负载回拉到闭合侧预紧位时多等 25ms，让 STS3215 内部斜坡完整退回到 goal 再测稳态负载
        time.sleep(0.055 if (step == 0 and unwinding_high_load) else 0.030)
        try:
            r = bus.read_status(6)
            if r.position is not None:
                cur_pos = int(r.position)
            if r.load is not None:
                cur_load = _signed_load_mag(r.load)
        except ServoError:
            break

        # 若物体受压向闭合方向缩进，先确保 sent_goal 仍满足新 cur_pos 下的闭合侧预紧约束
        clamped_cur = _clamp_closing_preload_goal(
            sent_goal, cur_pos, open_tick, close_tick, safe_close_bound
        )
        if GRIPPER_GRIP_LOAD_MIN <= cur_load <= GRIPPER_GRIP_LOAD_MAX and clamped_cur == sent_goal:
            break
        if cur_load < GRIPPER_GRIP_LOAD_MIN:
            # 负载不足：以当前已发目标和当前位置中更靠闭合侧者为基准，再往闭合侧加深 14 tick
            base = min(sent_goal, cur_pos) if close_dir < 0 else max(sent_goal, cur_pos)
            next_goal = _clamp_closing_preload_goal(
                base + 14 * close_dir, cur_pos, open_tick, close_tick, safe_close_bound
            )
            if next_goal == sent_goal:
                break
            goal = next_goal
        elif cur_load > GRIPPER_GRIP_LOAD_MAX:
            # 负载 > 235：仅在闭合侧 [MIN_PRELOAD, MAX_PRELOAD] 区间内微退 4 tick，绝不越过 MIN_PRELOAD 松爪
            next_goal = _clamp_closing_preload_goal(
                sent_goal + 4 * open_dir, cur_pos, open_tick, close_tick, safe_close_bound
            )
            if next_goal == sent_goal:
                break
            goal = next_goal
        else:
            # 负载已达标但物体压缩导致预紧不足 MIN_PRELOAD，补发一次闭合侧下限保压
            goal = clamped_cur

    # 兜底确保返回并驻留在舵机内的最终目标严格满足闭合侧预紧，绝不返回未下发的悬空目标
    final_clamped = _clamp_closing_preload_goal(
        sent_goal, cur_pos, open_tick, close_tick, safe_close_bound
    )
    if final_clamped != sent_goal:
        try:
            _send_gripper_goal(
                bus,
                final_clamped,
                GRIPPER_REGULATE_SPEED,
                accel=GRIPPER_REGULATE_ACCEL,
            )
            sent_goal = final_clamped
        except ServoError:
            pass

    return cur_pos, sent_goal, cur_load


def maintain_grip_force_step(
    bus: ServoBus,
    *,
    current_goal: int | None = None,
) -> tuple[int | None, int | None]:
    """搬运/抬升期间的轻量持续保力单步：负载跌破下限时主动在闭合侧补压，防止物体移位或受压后泄力滑落。"""
    try:
        r6 = bus.read_status(6)
    except Exception:
        return None, current_goal
    if getattr(r6, "error", None) or r6.position is None:
        return None, current_goal

    cur_pos = int(r6.position)
    cur_load = _signed_load_mag(r6.load)
    open_tick = gripper_open_tick()
    close_tick = gripper_close_tick()
    safe_close_bound = _clamp_gripper_target_to_hw(close_tick, open_tick, close_tick)

    # 仅在确认仍处于有效持物区间时补压；若已空闭滑脱绝不往硬限位顶压
    if not is_gripper_holding(cur_pos, load=cur_load):
        return cur_pos, current_goal

    open_dir = 1 if open_tick >= close_tick else -1
    close_dir = -open_dir
    if current_goal is not None and (int(current_goal) - cur_pos) * close_dir >= 0:
        base_goal = int(current_goal)
    else:
        base_goal = cur_pos + GRIPPER_GRIP_INIT_PRELOAD_TICKS * close_dir

    next_goal: int | None = None
    if cur_load < GRIPPER_GRIP_LOAD_MIN:
        next_goal = _clamp_closing_preload_goal(
            base_goal + 10 * close_dir, cur_pos, open_tick, close_tick, safe_close_bound
        )
    elif cur_load > GRIPPER_MAINTAIN_LOAD_MAX:
        next_goal = _clamp_closing_preload_goal(
            base_goal + 3 * open_dir, cur_pos, open_tick, close_tick, safe_close_bound
        )
    elif current_goal is not None:
        # 负载正常但已知目标落到了张开侧或预紧不足时，补锁到闭合侧下限
        clamped = _clamp_closing_preload_goal(
            int(current_goal), cur_pos, open_tick, close_tick, safe_close_bound
        )
        if clamped != int(current_goal) and (int(current_goal) - cur_pos) * close_dir < GRIPPER_GRIP_MIN_PRELOAD_TICKS:
            next_goal = clamped

    if next_goal is not None and next_goal != current_goal:
        try:
            _send_gripper_goal(bus, next_goal, 1200, accel=100)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: cur_pos}, gripper_goal_tick=next_goal)
            return cur_pos, next_goal
        except Exception:
            return cur_pos, current_goal
    return cur_pos, current_goal


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 4.0,
    abort_fn: Callable[[], bool] | None = None,
    *,
    fast_release: bool = False,
    early_release_ticks: int | None = None,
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
    early_released = False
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

        # 敞口容器高速松爪重叠释放：张开位移已超过安全脱物行程且未堵转报错时立即交接给后续垂直抬升，
        # 舵机 1kHz MCU 在后台继续平滑张至 target_tick（绝不把目标回写成 last_pos），消除 0.5~0.6s 干等；
        # 注意 STS3215 全速空载张爪（speed=3400, accel=254）正常驱动 PWM 负载就在 380~480，
        # 已顺利走过 >= early_release_ticks 位移本身即证明无卡阻，绝不可拿瞬时 PWM 负载拦截提前交接。
        if (
            use_fast_release
            and early_release_ticks is not None
            and int(early_release_ticks) >= 180
            and abs(target_tick - start_pos) > int(early_release_ticks) + 60
            and (last_pos - start_pos) * open_dir >= int(early_release_ticks)
            and (now - t0) >= 0.12
            and high_load_stall_since is None
            and not last_error
        ):
            converged = True
            early_released = True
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

        # 闭爪接触物体快速收敛：真实时间窗 45ms 内连续 3 拍负载 >= 180 且位移 <= 4 tick，立即转入闭环稳力夹持，不等撞死
        if (
            not open_gripper
            and last_load >= 180
            and _settled_within(now, 0.045, min_samples=3, max_delta=4)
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
                elif use_fast_release and abs(last_pos - target_tick) <= 120:
                    if _settled_within(now, 0.10, min_samples=4, max_delta=6):
                        converged = True
                        break
                elif _settled_within(now, 0.15, min_samples=5, max_delta=6):
                    converged = True
                    break
            if reset_attempted and (now - reset_at_t) >= 0.35 and _settled_within(now, 0.28, min_samples=6, max_delta=6):
                break
        else:
            if _settled_within(now, 0.12 if moved_far else 0.28, min_samples=5 if moved_far else 8, max_delta=6):
                converged = True
                break
        time.sleep(0.010 if use_fast_release else (0.015 if not open_gripper else 0.030))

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
        and not early_released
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
    elif open_gripper and not aborted and not limit_warning and not early_released and abs(last_pos - target_tick) > 4:
        final_goal = last_pos
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except Exception:
            pass

    elapsed_s = round(time.monotonic() - t0, 2)
    logger.info(
        "J6 %s position=%s goal=%s load=%s holding=%s aborted=%s warning=%s elapsed=%.2fs fast=%s early=%s",
        "open" if open_gripper else "close",
        last_pos,
        final_goal,
        settled_load,
        holding,
        aborted,
        limit_warning,
        elapsed_s,
        use_fast_release,
        early_released,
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
        "early_released": early_released,
        "elapsed_s": elapsed_s,
    }
