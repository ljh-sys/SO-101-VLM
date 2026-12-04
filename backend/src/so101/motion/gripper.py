"""夹爪安全执行、持物检测、防顶死保护与过载泄压（严禁超力矩冲击 J6 齿轮）。"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable

from so101.hardware.servo_bus import ServoBus, ServoError
from so101.kinematics.gripper import (
    gripper_close_tick,
    gripper_open_tick,
    gripper_relief_ticks,
    gripper_tick_to_pct,
    is_gripper_holding,
)
from so101.motion.trajectory import (
    GRIPPER_CLOSE_HW_MARGIN_TICKS,
    GRIPPER_OPEN_HW_MARGIN_TICKS,
    get_hardware_joint_limits,
)

logger = logging.getLogger(__name__)
GRIPPER_HIGH_LOAD_THRESHOLD = 380
GRIPPER_OPEN_TOL_TICKS = 55
GRIPPER_CLOSE_TOL_TICKS = 10
GRIPPER_SAFE_ACCEL = 24
GRIPPER_OPEN_SPEED = 900
GRIPPER_CLOSE_SPEED = 600
GRIPPER_JAM_MIN_GAP_TICKS = 100


def _clamp_gripper_target_to_hw(target_tick: int, open_tick: int, close_tick: int) -> int:
    """将夹爪目标刻度约束在 6 号舵机真实 EEPROM 限位内，闭合侧留 60 tick、张开侧留 35 tick 防顶死楔死。"""
    hw = get_hardware_joint_limits().get(6)
    if hw is None:
        return int(target_tick)
    hw_lo, hw_hi = hw
    if (hw_hi - hw_lo) < 200:
        return max(hw_lo, min(hw_hi, int(target_tick)))
    # 兼容正向（close < open）与反向（close > open）装机：闭合端均留 60 tick，张开端留 35 tick
    if open_tick >= close_tick:
        safe_lo = hw_lo + GRIPPER_CLOSE_HW_MARGIN_TICKS
        safe_hi = hw_hi - GRIPPER_OPEN_HW_MARGIN_TICKS
    else:
        safe_lo = hw_lo + GRIPPER_OPEN_HW_MARGIN_TICKS
        safe_hi = hw_hi - GRIPPER_CLOSE_HW_MARGIN_TICKS
    if safe_lo > safe_hi:
        safe_lo, safe_hi = hw_lo, hw_hi
    return max(safe_lo, min(safe_hi, int(target_tick)))


def _send_gripper_goal(bus: ServoBus, target_tick: int, speed: int) -> None:
    # 写 Goal_Position 会由 STS3215 原子上力矩并直接朝 target_tick 运动，绝不先空写 Torque_Enable=1 触发 Goal=0 撞限位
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
    # STS3215 Present_Load bit10(1024) 为方向位，低 10 位为真实负载幅值 0..1000
    return v & 0x03FF if v >= 1024 else abs(v)


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 4.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """柔顺开合夹爪、持物检测与过载泄压；严禁超 EEPROM 额定力矩（500）或 Accel=0 冲击 J6 齿轮。"""
    open_tick = gripper_open_tick()
    close_tick = gripper_close_tick()
    raw_target = open_tick if open_gripper else close_tick
    target_tick = _clamp_gripper_target_to_hw(raw_target, open_tick, close_tick)
    cmd_speed = GRIPPER_OPEN_SPEED if open_gripper else GRIPPER_CLOSE_SPEED

    start_pos = close_tick if open_gripper else open_tick
    initial_error: str | None = None
    try:
        r0 = bus.read_status(6)
        if r0.position is not None:
            start_pos = int(r0.position)
        initial_error = r0.error
    except ServoError:
        pass

    # 若 J6 已经处于闭合危险区且本次是闭合指令，绝不再往硬限位方向继续压
    if not open_gripper:
        if open_tick >= close_tick and start_pos <= target_tick:
            target_tick = start_pos
        elif open_tick < close_tick and start_pos >= target_tick:
            target_tick = start_pos

    # 始终保持柔顺加减速，绝不使用 Accel=0 猛击机械限位
    if hasattr(bus, "sync_set_acceleration"):
        try:
            bus.sync_set_acceleration([6], GRIPPER_SAFE_ACCEL)
        except ServoError:
            pass

    # 若 6 号舵机已有过载故障位，先短暂断力矩复位清故障（不提力矩上限，且随后直接写 Goal 原子上力矩）
    if initial_error:
        try:
            bus.set_torque(6, False, ignore_status=True)
            time.sleep(0.05)
        except ServoError:
            pass

    _send_gripper_goal(bus, target_tick, cmd_speed)
    try:
        from so101.hardware.runtime import runtime as _rt
        _rt.note_live_motion({6: start_pos}, gripper_goal_tick=target_tick)
    except Exception:
        pass

    t0 = time.monotonic()
    hist: list[int] = []
    load_hist: list[int] = []
    last_pos = start_pos
    last_load = 0
    last_error: str | None = initial_error
    aborted = False
    converged = False
    reset_attempted = False
    reset_at_len = 0
    high_load_stall_ticks = 0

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
            last_error = r.error
        except ServoError:
            pass
        try:
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=target_tick)
        except Exception:
            pass
        hist.append(last_pos)
        tol = GRIPPER_OPEN_TOL_TICKS if open_gripper else GRIPPER_CLOSE_TOL_TICKS
        if abs(last_pos - target_tick) <= tol:
            converged = True
            break

        moved_far = abs(last_pos - start_pos) > 12

        # 轻度过载复位：若张爪起步纹丝不动，仅做一次额定力矩内的断电清过载重试，绝不超 EEPROM Max_Torque(500)
        if (
            open_gripper
            and not moved_far
            and not reset_attempted
            and len(hist) >= 8
            and abs(last_pos - target_tick) > GRIPPER_JAM_MIN_GAP_TICKS
        ):
            reset_attempted = True
            reset_at_len = len(hist)
            logger.warning(
                "J6 张爪起步受阻（pos=%d, target=%d, load=%d），在额定力矩内复位过载重试一次",
                last_pos,
                target_tick,
                last_load,
            )
            try:
                bus.set_torque(6, False, ignore_status=True)
                time.sleep(0.05)
                _send_gripper_goal(bus, target_tick, cmd_speed)
            except ServoError:
                pass
            time.sleep(0.04)
            continue

        # 高负载连续堵转保护：连续 >= 10 拍（约 0.35s）高负载且几乎不动，立即中止防止扫齿/烧电机
        if last_load >= GRIPPER_HIGH_LOAD_THRESHOLD and len(hist) >= 4 and max(abs(hist[-1] - x) for x in hist[-4:]) <= 4:
            high_load_stall_ticks += 1
        else:
            high_load_stall_ticks = 0

        if high_load_stall_ticks >= 10:
            if not open_gripper and moved_far:
                converged = True
            break

        if open_gripper:
            if moved_far and len(hist) >= 5 and max(abs(hist[-1] - x) for x in hist[-5:]) <= 6:
                converged = True
                break
            if (
                reset_attempted
                and (len(hist) - reset_at_len) >= 12
                and max(abs(hist[-1] - x) for x in hist[-10:]) <= 6
            ):
                break
        else:
            stall_window = 4 if moved_far else 10
            if len(hist) >= stall_window and max(abs(hist[-1] - x) for x in hist[-stall_window:]) <= 6:
                converged = True
                break
        time.sleep(0.030)

    settled_load = (
        int(round(sum(load_hist[-3:]) / len(load_hist[-3:])))
        if load_hist
        else last_load
    )
    eval_load: int | None = settled_load if load_hist else None

    open_jammed = (
        open_gripper
        and not aborted
        and abs(last_pos - target_tick) > GRIPPER_JAM_MIN_GAP_TICKS
        and abs(last_pos - start_pos) <= 15
    )
    timed_out = (not aborted) and (not converged)
    limit_warning = ""

    open_dir = 1 if open_tick >= close_tick else -1

    if open_jammed:
        # 卡滞未张开：立即锁在当前刻度撤掉堵转力矩，绝不持续顶着烧电机/扫齿
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except Exception:
            pass
        err_hint = f"，状态: {last_error}" if last_error else ""
        limit_warning = (
            f"J6 夹爪卡滞未能张开（当前 {last_pos}，目标 {target_tick}，负载 {settled_load}{err_hint}），"
            "已立即停止加力保护舵机，请断电检查夹爪结构或齿轮是否卡死"
        )
        logger.warning(limit_warning)
    elif timed_out or (
        not aborted
        and open_gripper
        and settled_load >= GRIPPER_HIGH_LOAD_THRESHOLD
        and abs(last_pos - target_tick) > 25
    ):
        if open_gripper:
            relief = min(25, max(10, gripper_relief_ticks()))
            step_back = -relief * open_dir
            safe_goal = _clamp_gripper_target_to_hw(last_pos + step_back, open_tick, close_tick)
        else:
            # 闭合遇阻/超时时向张开方向微退泄压，防止持续顶死
            safe_goal = _clamp_gripper_target_to_hw(last_pos + 15 * open_dir, open_tick, close_tick)
        try:
            bus.set_goal(6, safe_goal, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=safe_goal)
        except Exception:
            pass
        if timed_out:
            limit_warning = f"夹爪动作超时或受阻（load={settled_load}, tick={last_pos}），已自动泄压保护舵机"
            logger.warning(limit_warning)
        elif open_gripper:
            limit_warning = f"张爪高负载硬顶限位（load={settled_load}, tick={last_pos}），已微退泄压"
            logger.warning(limit_warning)

    holding = False
    if not open_gripper and not aborted:
        holding = is_gripper_holding(last_pos, load=eval_load)
        if holding and not limit_warning:
            # 夹持物体后严禁再往闭合方向猛压 40 tick：高负载时向张开方向微退 15 tick 泄压，低负载时稳在当前位即可
            if settled_load >= 300:
                safe_hold = _clamp_gripper_target_to_hw(last_pos + 15 * open_dir, open_tick, close_tick)
            else:
                safe_hold = _clamp_gripper_target_to_hw(last_pos, open_tick, close_tick)
            try:
                bus.set_goal(6, safe_hold, ignore_status=True)
                from so101.hardware.runtime import runtime as _rt
                _rt.note_live_motion({6: last_pos}, gripper_goal_tick=safe_hold)
            except Exception:
                pass
        elif not holding and not limit_warning:
            # 空闭到位：若仍有高负载说明已顶到机械接触，向张开方向退 20 tick 彻底卸载；否则锁当前位
            if settled_load >= 250:
                safe_idle = _clamp_gripper_target_to_hw(last_pos + 20 * open_dir, open_tick, close_tick)
            elif abs(last_pos - target_tick) > 2:
                safe_idle = last_pos
            else:
                safe_idle = None
            if safe_idle is not None:
                try:
                    bus.set_goal(6, safe_idle, ignore_status=True)
                    from so101.hardware.runtime import runtime as _rt
                    _rt.note_live_motion({6: last_pos}, gripper_goal_tick=safe_idle)
                except Exception:
                    pass
    elif open_gripper and not aborted and not limit_warning and abs(last_pos - target_tick) > 4:
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except Exception:
            pass

    return {
        "open": open_gripper,
        "aborted": aborted,
        "timed_out": timed_out or open_jammed,
        "jammed": open_jammed,
        "warning": limit_warning,
        "gripper_tick": last_pos,
        "gripper_pct": gripper_tick_to_pct(last_pos),
        "holding": holding,
        "load": settled_load,
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
