"""夹爪执行与持物检测。"""
from __future__ import annotations

import time
from typing import Any, Callable

from so101.domain.servo import GRIPPER_CLOSE, GRIPPER_HOLD_MAX, GRIPPER_HOLD_MIN, GRIPPER_OPEN
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.kinematics.gripper import gripper_tick_to_pct


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 2.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """开合夹爪并判断是否夹住物体。"""
    target_tick = GRIPPER_OPEN if open_gripper else GRIPPER_CLOSE
    try:
        bus.set_torque(6, True, ignore_status=True)
    except ServoError:
        pass

    start_pos = GRIPPER_CLOSE if open_gripper else GRIPPER_OPEN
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
    while time.monotonic() - t0 < timeout_s:
        if abort_fn is not None and abort_fn():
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

    # 夹住物体时松一点目标，避免堵转过热
    holding = False
    if not open_gripper:
        holding = GRIPPER_HOLD_MIN <= last_pos <= GRIPPER_HOLD_MAX
        if holding:
            relief_goal = max(GRIPPER_CLOSE, last_pos - 40)
            try:
                bus.set_goal(6, relief_goal, ignore_status=True)
            except ServoError:
                pass

    return {
        "open": open_gripper,
        "gripper_tick": last_pos,
        "gripper_pct": gripper_tick_to_pct(last_pos),
        "holding": holding,
        "load": last_load,
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
