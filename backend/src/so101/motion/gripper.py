"""夹爪执行与持物检测。"""
from __future__ import annotations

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


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 2.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """开合夹爪并判断是否夹住物体（使用标定后的夹爪行程与持物区间）。"""
    open_tick = gripper_open_tick()
    close_tick = gripper_close_tick()
    target_tick = open_tick if open_gripper else close_tick
    try:
        bus.set_torque(6, True, ignore_status=True)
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

    t0 = time.monotonic()
    hist: list[int] = []
    last_pos = start_pos
    last_load = 0
    aborted = False
    while time.monotonic() - t0 < timeout_s:
        if abort_fn is not None and abort_fn():
            aborted = True
            break
        try:
            r = bus.read_status(6)
            if r.position is not None:
                last_pos = r.position
            if r.load is not None:
                last_load = r.load
        except ServoError:
            pass
        hist.append(last_pos)
        if abs(last_pos - target_tick) <= 25:
            break
        if len(hist) >= 10 and max(abs(hist[-1] - x) for x in hist[-8:]) <= 6:
            # 停止移动：到位或夹住物体
            break
        time.sleep(0.05)

    # 夹住物体时略微减小目标压紧量，避免堵转过热（急停中断时不判定为持物）
    holding = False
    if not open_gripper and not aborted:
        holding = is_gripper_holding(last_pos)
        if holding:
            relief = gripper_relief_ticks()
            if open_tick >= close_tick:
                relief_goal = max(close_tick, last_pos - relief)
            else:
                relief_goal = min(close_tick, last_pos + relief)
            try:
                bus.set_goal(6, relief_goal, ignore_status=True)
            except ServoError:
                pass

    return {
        "open": open_gripper,
        "aborted": aborted,
        "gripper_tick": last_pos,
        "gripper_pct": gripper_tick_to_pct(last_pos),
        "holding": holding,
        "load": last_load,
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
