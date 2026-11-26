"""闭环轨迹执行与堵转检测。"""
from __future__ import annotations

import logging
import time
from typing import Callable

from so101.domain.pose import MotionResult
from so101.domain.servo import (
    CLAMP_TICKS,
    CONTROL_HZ,
    LEAD_TICKS,
    POSITION_CENTER,
    POSITION_MAX,
    POSITION_MIN,
)
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.kinematics.fk import fk_ticks
from so101.kinematics.vertical import compute_vertical_wrist_tick

logger = logging.getLogger(__name__)


def read_arm_state(
    bus: ServoBus,
    fallback_pos: dict[int, int],
    sids: range | tuple[int, ...] = (1, 2, 3, 4, 5, 6),
) -> tuple[dict[int, int], dict[int, int]]:
    positions = dict(fallback_pos)
    loads = {sid: 0 for sid in range(1, 7)}
    for sid in sids:
        try:
            reading = bus.read_status(sid)
            if reading.position is not None:
                positions[sid] = reading.position
            if reading.load is not None:
                loads[sid] = reading.load
        except ServoError:
            pass
    return positions, loads


def read_arm_ticks(bus: ServoBus, fallback: dict[int, int]) -> dict[int, int]:
    positions, _ = read_arm_state(bus, fallback)
    return positions


def execute_safe_trajectory(
    bus: ServoBus,
    start_ticks: dict[int, int],
    target_ticks: dict[int, int],
    timeout_s: float = 10.0,
    keep_vertical: bool = False,
    abort_fn: Callable[[], bool] | None = None,
) -> MotionResult:
    """闭环限幅运动，带静差补偿与堵转检测。"""
    t0 = time.monotonic()
    cur = {sid: int(start_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 7)}
    tgt = {sid: int(target_ticks.get(sid, cur[sid])) for sid in range(1, 7)}
    if keep_vertical:
        tgt[4] = compute_vertical_wrist_tick(tgt[2], tgt[3])
        tgt[5] = 2048

    try:
        bus.sync_set_torque([1, 2, 3, 4, 5, 6], True)
    except ServoError:
        pass

    arm_only = tgt[6] == cur[6]
    poll_sids = (1, 2, 3, 4, 5) if arm_only else (1, 2, 3, 4, 5, 6)

    history: list[tuple[float, dict[int, int]]] = []
    trim = {sid: 0 for sid in range(1, 7)}
    trim_anchor_pos = dict(cur)
    trim_anchor_bias = {sid: 0 for sid in range(1, 7)}
    trim_stuck_since: dict[int, float | None] = {sid: None for sid in range(1, 7)}
    blocked = False
    aborted = False
    period = 1.0 / CONTROL_HZ
    settle_window_s = 0.30

    present = dict(cur)
    loads = {sid: 0 for sid in range(1, 7)}
    prev_t = t0
    while True:
        if abort_fn is not None and abort_fn():
            aborted = True
            freeze = read_arm_ticks(bus, present)
            try:
                bus.sync_set_goals({sid: freeze[sid] for sid in range(1, 7)})
            except ServoError:
                pass
            present = freeze
            break

        step_start = time.monotonic()
        dt = max(0.02, min(0.25, step_start - prev_t))
        prev_t = step_start

        prev_present = dict(present)
        present, loads = read_arm_state(bus, present, poll_sids)
        history.append((step_start, dict(present)))

        max_advance = max(CLAMP_TICKS, int(1800.0 * dt))
        cmd_step: dict[int, int] = {}
        hard_blocked = False
        for sid in range(1, 7):
            diff = tgt[sid] - cur[sid]
            if abs(diff) <= 120:
                nxt = tgt[sid]
            else:
                step_lim = min(max_advance, max(24, int(abs(diff) * 0.55)))
                if diff > step_lim:
                    nxt = cur[sid] + step_lim
                elif diff < -step_lim:
                    nxt = cur[sid] - step_lim
                else:
                    nxt = tgt[sid]
            nxt = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, nxt))
            nxt = max(POSITION_MIN, min(POSITION_MAX, int(nxt)))
            cur[sid] = nxt

            # 起步后补偿重力静差
            if sid <= 5 and abs(tgt[sid] - cur[sid]) <= 4 and step_start - t0 >= 0.16:
                err = tgt[sid] - present[sid]
                step_moved = abs(present[sid] - prev_present[sid])
                stall_bias_limit = 38 if loads[sid] >= 550 else 55
                if loads[sid] >= 620 and abs(err) > 25:
                    hard_blocked = True
                elif abs(err) > 7 and step_moved <= 7:
                    if abs(present[sid] - trim_anchor_pos[sid]) >= 4:
                        trim_anchor_pos[sid] = present[sid]
                        trim_anchor_bias[sid] = trim[sid]
                        trim_stuck_since[sid] = None
                    else:
                        if trim_stuck_since[sid] is None:
                            trim_stuck_since[sid] = step_start
                        stuck_s = step_start - (trim_stuck_since[sid] or step_start)
                        if (
                            abs(trim[sid] - trim_anchor_bias[sid]) >= stall_bias_limit
                            and stuck_s >= 0.75
                            and abs(err) > 25
                        ):
                            trim[sid] = trim_anchor_bias[sid]
                            hard_blocked = True
                            biased = max(POSITION_MIN, min(POSITION_MAX, cur[sid] + trim[sid]))
                            biased = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, biased))
                            cmd_step[sid] = biased
                            continue

                    bias_step = int(round(err * 0.42))
                    if bias_step == 0:
                        bias_step = 1 if err > 0 else -1
                    bias_step = max(-10, min(10, bias_step))
                    trim[sid] = max(-100, min(100, trim[sid] + bias_step))
                else:
                    trim_stuck_since[sid] = None

            biased = max(POSITION_MIN, min(POSITION_MAX, cur[sid] + trim[sid]))
            biased = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, biased))
            cmd_step[sid] = biased

        if keep_vertical:
            v_t4 = compute_vertical_wrist_tick(cur[2], cur[3])
            cmd_step[4] = max(POSITION_MIN, min(POSITION_MAX, v_t4 + trim[4]))
            cmd_step[5] = 2048

        try:
            bus.sync_set_goals(cmd_step)
        except ServoError as exc:
            logger.warning("sync_set_goals failed during trajectory: %s", exc)
            blocked = True
            break

        if hard_blocked:
            blocked = True
            break

        arm_gaps = [abs(tgt[sid] - present[sid]) for sid in range(1, 6)]
        arm_delta = max(abs(present[sid] - prev_present[sid]) for sid in range(1, 6))
        grip_gap = 0 if arm_only else abs(tgt[6] - present[6])
        cmd_at_target = all(abs(tgt[sid] - cur[sid]) <= 4 for sid in range(1, 7))

        if (
            cmd_at_target
            and step_start - t0 >= 0.22
            and max(arm_gaps) <= 9
            and arm_delta <= 4
            and (arm_only or grip_gap <= 25 or abs(present[6] - prev_present[6]) <= 2)
        ):
            break

        # 残差很小时提前结束，避免空转到超时
        settled = False
        if step_start - t0 >= 0.50:
            past_ref = next(
                (p for ts, p in reversed(history) if step_start - ts >= settle_window_s),
                None,
            )
            if past_ref is not None:
                settled = all(abs(present[sid] - past_ref[sid]) <= 2 for sid in range(1, 6))

        trim_saturated = all(
            abs(tgt[sid] - present[sid]) <= 14 or abs(trim[sid]) >= 95 or loads[sid] >= 620
            for sid in range(1, 6)
        )
        if settled and cmd_at_target and (max(arm_gaps) <= 22 or trim_saturated):
            if max(arm_gaps) > 35:
                blocked = True
            break

        if step_start - t0 >= timeout_s:
            if max(arm_gaps) > 35 or grip_gap > 55:
                blocked = True
            break

        elapsed_tick = time.monotonic() - step_start
        if period > elapsed_tick:
            time.sleep(period - elapsed_tick)

    time.sleep(0.05)
    final_ticks = read_arm_ticks(bus, present)
    return MotionResult(
        achieved_ticks=final_ticks,
        achieved_pose=fk_ticks(final_ticks),
        elapsed_s=round(time.monotonic() - t0, 2),
        blocked=blocked,
        aborted=aborted,
    )


def execute_smooth_trajectory(
    bus: ServoBus,
    start_ticks: dict[int, int],
    target_ticks: dict[int, int],
    duration_s: float = 0.8,
    substeps: int = 12,
    keep_vertical: bool = True,
) -> MotionResult:
    """兼容旧接口，内部走安全轨迹。"""
    timeout = max(2.0, float(duration_s) * 2.5)
    return execute_safe_trajectory(
        bus, start_ticks, target_ticks, timeout_s=timeout, keep_vertical=keep_vertical
    )
