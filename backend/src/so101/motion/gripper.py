"""夹爪执行、持物检测与硬顶限位超时保护。"""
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

logger = logging.getLogger(__name__)
GRIPPER_HIGH_LOAD_THRESHOLD = 550
GRIPPER_OPEN_TOL_TICKS = 55
GRIPPER_CLOSE_TOL_TICKS = 8


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 4.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """开合夹爪、检测持物并在硬顶限位超时/高负载时自动泄压告警。"""
    open_tick = gripper_open_tick()
    close_tick = gripper_close_tick()
    target_tick = open_tick if open_gripper else close_tick
    try:
        bus.set_torque(6, True, ignore_status=True)
    except ServoError:
        pass
    # 闭爪使用受控柔和速度（950 tick/s ≈ 1.45 rad/s），防止单动爪高速拍打把圆滑/轻小物体弹飞；张爪使用干脆释放速度
    if hasattr(bus, "sync_set_goal_speeds"):
        try:
            bus.sync_set_goal_speeds({6: 1650 if open_gripper else 950})
        except ServoError:
            pass

    start_pos = close_tick if open_gripper else open_tick
    try:
        r0 = bus.read_status(6)
        if r0.position is not None:
            start_pos = r0.position
    except ServoError:
        pass

    bus.set_goal(6, target_tick, ignore_status=True)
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
    aborted = False
    converged = False
    while time.monotonic() - t0 < timeout_s:
        if abort_fn is not None and abort_fn():
            aborted = True
            break
        try:
            r = bus.read_status(6)
            if r.position is not None:
                last_pos = r.position
            if r.load is not None:
                last_load = int(r.load)
                load_hist.append(last_load)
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
        stall_window = 4 if abs(last_pos - start_pos) > 10 else 10
        if len(hist) >= stall_window and max(abs(hist[-1] - x) for x in hist[-stall_window:]) <= 6:
            # 停止移动：到位或夹住物体（已起动后约 0.12s 静止即可稳定确认，未起动时放宽至 0.30s 防加速段误判）
            converged = True
            break
        time.sleep(0.030)

    settled_load = (
        int(round(sum(load_hist[-3:]) / len(load_hist[-3:])))
        if load_hist
        else last_load
    )
    eval_load: int | None = settled_load if load_hist else None

    timed_out = (not aborted) and (not converged)
    limit_warning = ""
    # 张爪超时或高负载硬顶限位时，向目标反方向微回退泄压，防止单电机热保护拖垮总线；
    # 闭爪超时绝不向张开方向反向弹回（否则会把空爪弹进持物区间造成误判，或把已夹住的小物体松脱），仅原地保持卸压
    if timed_out or (
        not aborted
        and open_gripper
        and settled_load >= GRIPPER_HIGH_LOAD_THRESHOLD
        and abs(last_pos - target_tick) > 25
    ):
        if open_gripper:
            relief = gripper_relief_ticks()
            step_back = -relief if target_tick >= last_pos else relief
            safe_goal = max(min(open_tick, close_tick), min(max(open_tick, close_tick), last_pos + step_back))
        else:
            safe_goal = last_pos
        try:
            bus.set_goal(6, safe_goal, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=safe_goal)
        except ServoError:
            pass
        except Exception:
            pass
        if timed_out:
            limit_warning = (
                f"夹爪动作超时未收敛（load={settled_load}, tick={last_pos}），"
                + ("已自动回退泄压防过热" if open_gripper else "已原地保持防反弹过热")
            )
            logger.warning(limit_warning)
        elif open_gripper:
            limit_warning = f"张爪高负载硬顶限位（load={settled_load}, tick={last_pos}），已微退泄压"
            logger.warning(limit_warning)

    # 夹住物体时按标定 relief_ticks 保持适度压紧量（默认 40 ticks、上限 60 ticks，兼顾防滑落与控温）；
    # 空爪闭到底或张爪到位时将目标锁至当前位置，彻底消除顶死机械限位造成的 6 号舵机持续堵转发热（闭爪绝不反向张开）
    holding = False
    if not open_gripper and not aborted:
        holding = is_gripper_holding(last_pos, load=eval_load)
        if holding and not limit_warning:
            relief = gripper_relief_ticks()
            if open_tick >= close_tick:
                relief_goal = max(close_tick, last_pos - relief)
            else:
                relief_goal = min(close_tick, last_pos + relief)
            try:
                bus.set_goal(6, relief_goal, ignore_status=True)
                from so101.hardware.runtime import runtime as _rt
                _rt.note_live_motion({6: last_pos}, gripper_goal_tick=relief_goal)
            except ServoError:
                pass
            except Exception:
                pass
        elif not holding and not limit_warning and abs(last_pos - target_tick) > 2:
            try:
                bus.set_goal(6, last_pos, ignore_status=True)
                from so101.hardware.runtime import runtime as _rt
                _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
            except ServoError:
                pass
            except Exception:
                pass
    elif open_gripper and not aborted and not limit_warning and abs(last_pos - target_tick) > 4:
        try:
            bus.set_goal(6, last_pos, ignore_status=True)
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion({6: last_pos}, gripper_goal_tick=last_pos)
        except ServoError:
            pass
        except Exception:
            pass

    return {
        "open": open_gripper,
        "aborted": aborted,
        "timed_out": timed_out,
        "warning": limit_warning,
        "gripper_tick": last_pos,
        "gripper_pct": gripper_tick_to_pct(last_pos),
        "holding": holding,
        "load": settled_load,
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
