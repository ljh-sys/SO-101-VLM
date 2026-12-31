"""闭环轨迹执行：余弦关节平滑、显式速度上限、关节限位双重裁剪与堵转检测。"""
from __future__ import annotations

import logging
import math
import threading
import time
from typing import Callable

from so101.domain.pose import MotionResult
from so101.domain.servo import (
    CLAMP_TICKS,
    CONTROL_HZ,
    JOINT_LIMITS_DEG,
    LEAD_TICKS,
    POSITION_CENTER,
    POSITION_MAX,
    POSITION_MIN,
    TICKS_PER_DEG,
)
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.kinematics.fk import fk_ticks, joint_deg_to_tick, joint_deg_to_unclamped_tick, joint_tick_to_deg
from so101.kinematics.gripper import gripper_open_tick
from so101.kinematics.vertical import compute_vertical_wrist_tick

logger = logging.getLogger(__name__)

# 显式关节角速度软上限（rad/s），通过舵机硬件 Goal_Speed + Acceleration 平滑执行，杜绝软件微步顿挫
DEFAULT_MAX_JOINT_SPEED_RAD_S = 2.45
DEFAULT_SERVO_ACCEL = 36  # 3600 ticks/s²，STS3215 内部 1kHz 柔顺 S 启停，提速同时抑制 3D 打印臂启停弹性回弹
WAYPOINT_BLEND_TICKS = 125  # 连续路径中间路点融合半径（约 11°），在舵机进入减速段前无缝切到下一路点
TRIM_MAX_TICKS = 85  # 重力静差补偿上限（用于承重俯仰轴 J2/J3/J4）
J1_TRIM_MAX_TICKS = 32  # 底座旋转轴 J1 停稳静摩擦/线缆扭力微补上限（严禁滑行中积分）
TICKS_PER_RAD = TICKS_PER_DEG * (180.0 / math.pi)


def _compute_proportional_speeds(
    start_ticks: dict[int, int],
    waypoints_ticks: list[dict[int, int]],
    max_speed_rad_s: float,
) -> dict[int, int]:
    """按各轴行程比例分配同步到达速度（多段路径下承重俯仰轴保底速度防止卡滞）。"""
    eff_rad = max(0.45, min(3.4, float(max_speed_rad_s)))
    peak_ticks_s = max(320, min(2650, int(round(eff_rad * TICKS_PER_RAD))))
    deltas = {sid: 0 for sid in range(1, 6)}
    prev = start_ticks
    for wp in waypoints_ticks:
        for sid in range(1, 6):
            deltas[sid] += abs(int(wp[sid]) - int(prev[sid]))
        prev = wp
    max_span = max(deltas.values(), default=0)
    is_multi_wp = len(waypoints_ticks) > 1
    speeds: dict[int, int] = {}
    for sid in range(1, 6):
        if max_span > 20 and deltas[sid] > 0:
            base_floor = 520 if (is_multi_wp and sid in (2, 3, 4)) else 300
            floor_spd = min(peak_ticks_s, base_floor)
            speeds[sid] = max(floor_spd, int(round(peak_ticks_s * (deltas[sid] / float(max_span)))))
        else:
            speeds[sid] = peak_ticks_s
    return speeds


def _apply_smooth_hardware_profile(
    bus: ServoBus,
    start_ticks: dict[int, int],
    waypoints_ticks: list[dict[int, int]],
    max_speed_rad_s: float,
    *,
    accel: int = DEFAULT_SERVO_ACCEL,
) -> None:
    """将显式角速度上限与平滑加速度写入舵机硬件寄存器，并按各轴总路程比例分配同步速度。"""
    speeds = _compute_proportional_speeds(start_ticks, waypoints_ticks, max_speed_rad_s)
    move_gripper = any(int(wp.get(6, start_ticks.get(6, 0))) != int(start_ticks.get(6, 0)) for wp in waypoints_ticks)
    if move_gripper:
        # 避免 6 号夹爪沿用上次闭爪遗留的慢速，与悬停/抬升平移同步快速到位
        speeds[6] = 1650
    accel_ids = [1, 2, 3, 4, 5, 6] if move_gripper else [1, 2, 3, 4, 5]
    try:
        if hasattr(bus, "sync_set_acceleration"):
            bus.sync_set_acceleration(accel_ids, accel)
        if hasattr(bus, "sync_set_goal_speeds"):
            bus.sync_set_goal_speeds(speeds)
    except ServoError:
        pass


_hw_limits_lock = threading.Lock()
_hw_joint_limits: dict[int, tuple[int, int]] = {}


def set_hardware_joint_limits(limits: dict[int, tuple[int, int]]) -> None:
    """缓存当前已连接机械臂各舵机的真实 EEPROM 物理限位，确保不同装机机械臂均不顶死限位。"""
    clean: dict[int, tuple[int, int]] = {}
    for sid, (lo, hi) in limits.items():
        a = max(POSITION_MIN, min(POSITION_MAX, int(lo)))
        b = max(POSITION_MIN, min(POSITION_MAX, int(hi)))
        if a < b and not (a == POSITION_MIN and b == POSITION_MAX):
            clean[int(sid)] = (a, b)
    with _hw_limits_lock:
        _hw_joint_limits.clear()
        _hw_joint_limits.update(clean)


def get_hardware_joint_limits() -> dict[int, tuple[int, int]]:
    with _hw_limits_lock:
        return dict(_hw_joint_limits)


def update_hardware_joint_limit(sid: int, lo: int, hi: int) -> None:
    """增量更新单个舵机的内存 EEPROM 限位缓存（写入新 EEPROM 限位后即时生效）。"""
    a = max(POSITION_MIN, min(POSITION_MAX, int(lo)))
    b = max(POSITION_MIN, min(POSITION_MAX, int(hi)))
    with _hw_limits_lock:
        if a < b and not (a == POSITION_MIN and b == POSITION_MAX):
            _hw_joint_limits[int(sid)] = (a, b)
        else:
            _hw_joint_limits.pop(int(sid), None)


def clear_hardware_joint_limits() -> None:
    with _hw_limits_lock:
        _hw_joint_limits.clear()


def wrist_tick_ranges() -> list[tuple[int, int]]:
    """将 J5 的模型限位展开到单圈编码器，再逐段与真实 EEPROM 行程取交集。"""
    lo, hi = sorted(joint_deg_to_unclamped_tick(5, deg) for deg in JOINT_LIMITS_DEG[4])
    with _hw_limits_lock:
        hw = _hw_joint_limits.get(5, (POSITION_MIN, POSITION_MAX))
    turn = POSITION_MAX - POSITION_MIN + 1
    ranges: list[tuple[int, int]] = []
    for shift in (-turn, 0, turn):
        start, end = max(hw[0], lo + shift), min(hw[1], hi + shift)
        if start <= end:
            ranges.append((start, end))
    return ranges or [hw]


def wrist_path_crosses_gap(start: int, end: int, ranges: list[tuple[int, int]]) -> bool:
    """判断单圈位置模式直线插值从 start 到 end 是否跨越 J5 两个合法区段之间的物理禁区。"""
    if len(ranges) != 2:
        return False
    lo, hi = sorted((int(start), int(end)))
    return lo <= ranges[0][1] and hi >= ranges[1][0]


def reachable_grasp_roll(start_tick: int, ideal_deg: float, *, tolerance_deg: float = 12.0) -> float | None:
    """在当前 J5 单圈合法区段内择优接近 ideal_deg（或其 180° 对称角）的腕翻角，避免跨禁区猛甩或撞死限位。"""
    segment = next(((lo, hi) for lo, hi in wrist_tick_ranges() if lo <= start_tick <= hi), None)
    if segment is None:
        return None
    lo, hi = segment
    ideal_signed = round((float(ideal_deg) + 180.0) % 360.0 - 180.0, 2)
    # 必须用未裁剪刻度校验，防止超量程角度（如 4264 被截断成 4095）误判为可达并顶死限位
    ideal_unclamped = joint_deg_to_unclamped_tick(5, ideal_signed)
    if abs(ideal_signed) <= 135.0 and lo <= ideal_unclamped <= hi:
        return ideal_signed
    edges = (lo + 8 if lo == POSITION_MIN else lo, hi - 8 if hi == POSITION_MAX else hi)
    candidates = [ideal_signed, ideal_signed - 180.0, ideal_signed + 180.0, -135.0, 135.0]
    candidates.extend(joint_tick_to_deg(5, tick) for tick in edges)
    options: list[tuple[float, float, float]] = []
    for cand in candidates:
        angle = round((cand + 180.0) % 360.0 - 180.0, 2)
        if abs(angle) > 135.0:
            continue
        tick = joint_deg_to_unclamped_tick(5, angle)
        if not (lo <= tick <= hi):
            continue
        err = abs((angle - ideal_signed + 90.0) % 180.0 - 90.0)
        if err <= float(tolerance_deg):
            options.append((err, abs(tick - start_tick), angle))
    if not options:
        return None
    options.sort()
    return options[0][2]


def clamp_joint_tick_to_limits(sid: int, tick: int) -> int:
    """将关节刻度裁剪到软件 URDF 限位与真实舵机 EEPROM 物理限位交集内（支持 J5 单圈跨缝双区段，J6 尊重完整 EEPROM 行程）。"""
    t = max(POSITION_MIN, min(POSITION_MAX, int(tick)))
    if sid == 5:
        ranges = wrist_tick_ranges()
        for r_lo, r_hi in ranges:
            if r_lo <= t <= r_hi:
                return t
        # 若落在禁区/超限区，裁剪到最近的合法区段端点
        best_val = ranges[0][0]
        best_dist = abs(t - best_val)
        for r_lo, r_hi in ranges:
            cand = max(r_lo, min(r_hi, t))
            if abs(t - cand) < best_dist:
                best_val = cand
                best_dist = abs(t - cand)
        return best_val
    lo, hi = POSITION_MIN, POSITION_MAX
    if 1 <= sid <= 4:
        lo_deg, hi_deg = JOINT_LIMITS_DEG[sid - 1]
        t_a = joint_deg_to_tick(sid, lo_deg)
        t_b = joint_deg_to_tick(sid, hi_deg)
        lo, hi = (t_a, t_b) if t_a <= t_b else (t_b, t_a)
    with _hw_limits_lock:
        hw = _hw_joint_limits.get(sid)
    if hw is not None:
        hw_lo, hw_hi = hw
        inter_lo = max(lo, hw_lo)
        inter_hi = min(hi, hw_hi)
        if inter_lo <= inter_hi:
            lo, hi = inter_lo, inter_hi
        else:
            # 未做姿态标定时软件限位可能与装机偏置错开，以舵机真实 EEPROM 限位为准防堵转
            lo, hi = hw_lo, hw_hi
    return max(lo, min(hi, t))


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


def execute_cartesian_path(*args, **kwargs) -> MotionResult:
    try:
        from so101.hardware.runtime import runtime as _rt
        cm = _rt.motion_busy()
    except Exception:
        import contextlib
        cm = contextlib.nullcontext()
    with cm:
        return _execute_cartesian_path_impl(*args, **kwargs)


def _execute_cartesian_path_impl(
    bus: ServoBus,
    start_ticks: dict[int, int],
    waypoints_ticks: list[dict[int, int]],
    timeout_s: float = 10.0,
    keep_vertical: bool = False,
    abort_fn: Callable[[], bool] | None = None,
    settle_after_s: float = 0.14,
    max_speed_rad_s: float = DEFAULT_MAX_JOINT_SPEED_RAD_S,
    blend_ticks: int = WAYPOINT_BLEND_TICKS,
    enable_gravity_trim: bool = True,
    contact_stop_on_load: bool = False,
    maintain_grip: bool = False,
    waypoint_speeds: list[float] | None = None,
    waypoint_blends: list[int] | None = None,
    contact_stop_from_wp_idx: int | None = None,
    on_waypoint_reached: Callable[[int, dict[int, int]], bool] | None = None,
) -> MotionResult:
    """连续平滑轨迹执行器：利用舵机硬件 1kHz 加减速 + 多轴同步速度 + 中间路点无停顿融合，彻底消除步进顿挫。"""
    if not waypoints_ticks:
        pose = fk_ticks(start_ticks)
        return MotionResult(
            achieved_ticks=dict(start_ticks),
            achieved_pose=pose,
            elapsed_s=0.0,
            blocked=False,
            aborted=False,
        )

    t0 = time.monotonic()
    wp_entered_at = t0
    start_ref = {sid: int(start_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 7)}
    norm_wps: list[dict[int, int]] = []
    prev_wp = start_ref
    for raw_wp in waypoints_ticks:
        wp = {
            sid: clamp_joint_tick_to_limits(sid, int(raw_wp.get(sid, prev_wp[sid])))
            for sid in range(1, 7)
        }
        if keep_vertical:
            wp[4] = clamp_joint_tick_to_limits(4, compute_vertical_wrist_tick(wp[2], wp[3]))
            wp[5] = clamp_joint_tick_to_limits(5, joint_deg_to_tick(5, 0.0))
        norm_wps.append(wp)
        prev_wp = wp

    final_tgt = norm_wps[-1]
    # 单圈位置模式的指令按原始刻度直线插值，严禁从一个合法区段穿过禁区到另一个区段
    wrist_ranges = wrist_tick_ranges()
    if len(wrist_ranges) == 2:
        wrist_cur = start_ref[5]
        for waypoint in norm_wps:
            if wrist_path_crosses_gap(wrist_cur, waypoint[5], wrist_ranges):
                logger.warning("拦截 J5 跨禁区轨迹: %d -> %d (ranges=%s)", wrist_cur, waypoint[5], wrist_ranges)
                return MotionResult(start_ref, fk_ticks(start_ref), 0.0, blocked=True, aborted=False)
            wrist_cur = waypoint[5]
    wp_idx = 0
    tgt = norm_wps[wp_idx]

    arm_only = all(wp[6] == start_ref[6] for wp in norm_wps)
    poll_sids = (1, 2, 3, 4, 5) if arm_only else (1, 2, 3, 4, 5, 6)
    torque_sids = [1, 2, 3, 4, 5] if arm_only else [1, 2, 3, 4, 5, 6]

    try:
        # arm_only=True（持物搬运）严禁覆写 J6 目标或重写 J6 Torque_Enable=1，完整保留夹爪预紧力防半空松脱！
        init_lock = {sid: int(start_ref[sid]) for sid in torque_sids if sid in start_ref}
        if init_lock:
            bus.sync_set_goals(init_lock)
        bus.sync_set_torque(torque_sids, True)
    except ServoError:
        pass

    # 用全部路点累计行程配置硬件平滑加速度与各轴同步速度，由舵机 1kHz MCU 丝滑执行
    wp_speed_list: list[float] | None = (
        [float(s) for s in waypoint_speeds]
        if (waypoint_speeds is not None and len(waypoint_speeds) == len(norm_wps))
        else None
    )
    wp_blend_list: list[int] | None = (
        [max(12, int(b)) for b in waypoint_blends]
        if (waypoint_blends is not None and len(waypoint_blends) == len(norm_wps))
        else None
    )
    active_speed_rad_s = wp_speed_list[0] if wp_speed_list is not None else max_speed_rad_s
    _apply_smooth_hardware_profile(bus, start_ref, norm_wps, active_speed_rad_s)

    history: list[tuple[float, dict[int, int]]] = []
    trim = {sid: 0 for sid in range(1, 7)}
    trim_moved_once = {sid: False for sid in range(1, 7)}
    trim_reversals = {sid: 0 for sid in range(1, 7)}
    trim_anchor_pos = dict(start_ref)
    trim_anchor_bias = {sid: 0 for sid in range(1, 7)}
    trim_stuck_since: dict[int, float | None] = {sid: None for sid in range(1, 7)}
    stopped_streak = {sid: 0 for sid in range(1, 7)}
    last_cmd_sent: dict[int, int] | None = None
    blocked = False
    aborted = False
    period = 1.0 / CONTROL_HZ
    settle_window_s = 0.30

    present = dict(start_ref)
    loads = {sid: 0 for sid in range(1, 7)}
    grip_goal_tracker: int | None = None
    last_grip_maintain_t = t0
    if arm_only and maintain_grip:
        try:
            from so101.hardware.runtime import runtime as _rt
            _, live_g_goal = _rt.get_live_motion_snapshot()
            if live_g_goal is not None:
                grip_goal_tracker = int(live_g_goal)
        except Exception:
            pass
    while True:
        if abort_fn is not None and abort_fn():
            aborted = True
            freeze = read_arm_ticks(bus, present)
            try:
                freeze_sids = range(1, 6) if arm_only else range(1, 7)
                bus.sync_set_goals({sid: freeze[sid] for sid in freeze_sids})
            except ServoError:
                pass
            present = freeze
            break

        step_start = time.monotonic()
        prev_present = dict(present)
        present, loads = read_arm_state(bus, present, poll_sids)
        if arm_only and maintain_grip and (step_start - last_grip_maintain_t) >= 0.12:
            last_grip_maintain_t = step_start
            try:
                from so101.motion.gripper import maintain_grip_force_step
                g_pos_live, grip_goal_tracker = maintain_grip_force_step(
                    bus, current_goal=grip_goal_tracker
                )
                if g_pos_live is not None:
                    present[6] = g_pos_live
            except Exception:
                pass
        history.append((step_start, dict(present)))
        try:
            from so101.hardware.runtime import runtime as _rt
            _rt.note_live_motion(present, loads=loads)
        except Exception:
            pass

        # 中间路点融合：支持按路点自定义融合半径（如越障/离沿路点用紧半径保垂直净空，高空转弯路点用宽半径保丝滑）
        eff_blend = wp_blend_list[wp_idx] if wp_blend_list is not None else max(12, int(blend_ticks))
        arm_settled_mid = all(stopped_streak[sid] >= 4 for sid in range(1, 6))
        wp_advanced = False
        callback_stopped = False
        while wp_idx < len(norm_wps) - 1:
            cur_blend = wp_blend_list[wp_idx] if wp_blend_list is not None else eff_blend
            wp_gap = max(abs(tgt[sid] - present[sid]) for sid in range(1, 6))
            if wp_gap <= cur_blend or (arm_settled_mid and wp_gap <= max(cur_blend, 95)):
                reached_idx = wp_idx
                if on_waypoint_reached is not None:
                    try:
                        if not on_waypoint_reached(reached_idx, dict(present)):
                            callback_stopped = True
                            break
                    except Exception:
                        pass
                wp_idx += 1
                tgt = norm_wps[wp_idx]
                arm_settled_mid = False
                wp_advanced = True
            else:
                break
        if callback_stopped:
            break
        if wp_advanced:
            wp_entered_at = step_start
            stopped_streak = {sid: 0 for sid in range(1, 7)}
            history = [(step_start, dict(present))]
            next_speed_rad_s = wp_speed_list[wp_idx] if wp_speed_list is not None else max_speed_rad_s
            speed_changed = abs(next_speed_rad_s - active_speed_rad_s) > 0.05
            if hasattr(bus, "sync_set_goal_speeds"):
                rem_span = max(abs(tgt[sid] - present[sid]) for sid in range(1, 6))
                # 仅在显式变速路点（如高空快降切入末段柔顺轻抓）或大跨度轴向切换（>220 ticks）时重配速度，
                # 避免同速融合段每过一个中间路点就打断 STS3215 内部 S 曲线造成顿挫
                if speed_changed or rem_span > 220:
                    try:
                        speed_wps = norm_wps[wp_idx : wp_idx + 1] if speed_changed else norm_wps[wp_idx:]
                        bus.sync_set_goal_speeds(
                            _compute_proportional_speeds(present, speed_wps, next_speed_rad_s)
                        )
                        active_speed_rad_s = next_speed_rad_s
                    except ServoError:
                        pass

        at_final_wp = wp_idx == len(norm_wps) - 1
        wp_elapsed = step_start - wp_entered_at
        contact_stop_active = bool(contact_stop_on_load) and (
            contact_stop_from_wp_idx is None or wp_idx >= int(contact_stop_from_wp_idx)
        )
        contact_elapsed = wp_elapsed if contact_stop_from_wp_idx is not None else (step_start - t0)
        cmd_step: dict[int, int] = {}
        hard_blocked = False
        # arm_only=True（持物抬升/飞行/下探等 keep_grip=True 场景）绝不覆写 6 号夹爪 Goal_Position，
        # 完整保留闭爪设定的 relief_ticks 持续压紧力矩，杜绝起飞瞬间泄压松脱！
        cmd_sids = range(1, 6) if arm_only else range(1, 7)
        for sid in cmd_sids:
            # 直接下发当前路点目标（仅受安全牵引绳 present ± LEAD_TICKS 和关节限位约束），
            # 让舵机内部 1kHz 硬件加减速平滑连续运行
            nxt = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, tgt[sid]))
            nxt = clamp_joint_tick_to_limits(sid, nxt)

            step_moved = abs(present[sid] - prev_present[sid])
            if step_moved <= 2:
                stopped_streak[sid] += 1
            else:
                if at_final_wp and trim[sid] != 0:
                    trim_moved_once[sid] = True
                stopped_streak[sid] = 0

            # 下探动态触碰保护：垂直下探接近桌面/物体时，若俯仰承重轴 (J2/J3/J4) 负载突变且停滞，立即就地锁位防顶桌压坏舵机
            if (
                contact_stop_active
                and sid in (2, 3, 4)
                and contact_elapsed >= 0.16
                and abs(tgt[sid] - present[sid]) > 12
                and (
                    (loads[sid] >= 340 and stopped_streak[sid] >= 2)
                    or loads[sid] >= 480
                )
            ):
                hard_blocked = True
                logger.info(
                    "下探检测到动态触碰阻力，就地软停防顶压: J%d load=%d err=%d",
                    sid,
                    loads[sid],
                    tgt[sid] - present[sid],
                )
                break

            # 仅在到达最终路点且该轴已真正停稳后，才对承重俯仰轴 J2/J3/J4（>=3 拍）与底座 J1（>=4 拍）做静差补偿或堵转判定
            # 绝不在正常滑行阶段积分，且绝不对腕翻轴 J5 积分（避免末端晃动/扭动）
            if at_final_wp and sid <= 5 and abs(tgt[sid] - nxt) <= 4 and wp_elapsed >= 0.30:
                err = tgt[sid] - present[sid]
                trim_streak_req = 4 if sid == 1 else 3
                # 承重俯仰轴 J2/J3/J4 受单向重力下拉，死区收紧至 6/7 ticks（约 0.5~0.6°），防止三轴同向滞后叠加成 10~12mm 远端短少
                trim_err_thresh = 9 if sid == 1 else (7 if trim_moved_once[sid] else 6)
                axis_trim_cap = J1_TRIM_MAX_TICKS if sid == 1 else TRIM_MAX_TICKS
                if loads[sid] >= 620 and abs(err) > 25 and stopped_streak[sid] >= 2:
                    hard_blocked = True
                    logger.warning(
                        "轨迹高负载堵转中止: J%d load=%d err=%d streak=%d wp_elapsed=%.2fs",
                        sid,
                        loads[sid],
                        err,
                        stopped_streak[sid],
                        wp_elapsed,
                    )
                elif (
                    enable_gravity_trim
                    and sid in (1, 2, 3, 4)
                    and stopped_streak[sid] >= trim_streak_req
                    and abs(err) > trim_err_thresh
                ):
                    # 抗积分饱和/防反向过冲：一旦误差与已有补偿异号，仅做 1~2 tick 阻尼微收（严禁砍半跳变引发回弹抽动）；
                    # 连续反向反转超过 2 次说明已落入粘滑死区，立即冻结 trim 停止来回抽动
                    if trim[sid] != 0 and (err * trim[sid]) < 0:
                        trim_reversals[sid] += 1
                        if trim_reversals[sid] <= 2:
                            back = 2 if abs(err) > 16 else 1
                            trim[sid] = trim[sid] - back if trim[sid] > 0 else trim[sid] + back
                        trim_moved_once[sid] = True
                        trim_stuck_since[sid] = None
                    else:
                        if abs(present[sid] - trim_anchor_pos[sid]) >= 4:
                            trim_anchor_pos[sid] = present[sid]
                            trim_anchor_bias[sid] = trim[sid]
                            trim_stuck_since[sid] = None
                        else:
                            if trim_stuck_since[sid] is None:
                                trim_stuck_since[sid] = step_start
                            stuck_s = step_start - (trim_stuck_since[sid] or step_start)
                            stall_bias_limit = 26 if sid == 1 else (36 if loads[sid] >= 550 else 55)
                            if (
                                abs(trim[sid] - trim_anchor_bias[sid]) >= stall_bias_limit
                                and stuck_s >= 0.85
                                and abs(err) > 30
                            ):
                                trim[sid] = trim_anchor_bias[sid]
                                hard_blocked = True
                                biased = clamp_joint_tick_to_limits(sid, nxt + trim[sid])
                                biased = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, biased))
                                cmd_step[sid] = clamp_joint_tick_to_limits(sid, biased)
                                continue

                        # 阻尼渐进补偿静差（J1 ±4 ticks/拍、上限 ±32；J2..J4 ±5 ticks/拍、上限 ±85）
                        step_cap = 4 if sid == 1 else 5
                        step_gain = 0.25 if sid == 1 else 0.22
                        bias_step = int(round(err * step_gain))
                        if bias_step == 0:
                            bias_step = 1 if err > 0 else -1
                        bias_step = max(-step_cap, min(step_cap, bias_step))
                        trim[sid] = max(-axis_trim_cap, min(axis_trim_cap, trim[sid] + bias_step))
                else:
                    trim_stuck_since[sid] = None

            biased = clamp_joint_tick_to_limits(sid, nxt + (trim[sid] if at_final_wp else 0))
            biased = max(present[sid] - LEAD_TICKS, min(present[sid] + LEAD_TICKS, biased))
            cmd_step[sid] = clamp_joint_tick_to_limits(sid, biased)

        if keep_vertical:
            v_t4 = compute_vertical_wrist_tick(cmd_step[2], cmd_step[3])
            cmd_step[4] = clamp_joint_tick_to_limits(4, v_t4 + (trim[4] if at_final_wp else 0))
            cmd_step[5] = clamp_joint_tick_to_limits(5, joint_deg_to_tick(5, 0.0))

        # 目标未变化时不重复刷写 Goal_Position，避免反复打断 STS3215 内部 S 曲线减速规划器
        if cmd_step != last_cmd_sent:
            try:
                bus.sync_set_goals(cmd_step)
                last_cmd_sent = dict(cmd_step)
            except ServoError as exc:
                logger.warning("sync_set_goals failed during trajectory: %s", exc)
                blocked = True
                break

        if hard_blocked:
            blocked = True
            if contact_stop_on_load:
                try:
                    freeze_sids = range(1, 6) if arm_only else range(1, 7)
                    bus.sync_set_goals({s: present[s] for s in freeze_sids})
                except ServoError:
                    pass
            break

        if at_final_wp:
            arm_gaps = [abs(tgt[sid] - present[sid]) for sid in range(1, 6)]
            arm_delta = max(abs(present[sid] - prev_present[sid]) for sid in range(1, 6))
            grip_gap = 0 if arm_only else abs(tgt[6] - present[6])
            cmd_at_target = all(abs(tgt[sid] - present[sid]) <= LEAD_TICKS for sid in cmd_sids)

            if (
                not enable_gravity_trim
                and cmd_at_target
                and wp_elapsed >= 0.14
                and (arm_only or grip_gap <= 55 or (stopped_streak[6] >= 4 and grip_gap <= 95))
                and (
                    (max(arm_gaps) <= 16 and arm_delta <= 3)
                    or (
                        all(stopped_streak[sid] >= 3 for sid in range(1, 6))
                        and (
                            max(arm_gaps) <= (22 if contact_stop_on_load else 28)
                            or (not contact_stop_on_load and wp_elapsed >= 0.55 and max(arm_gaps) <= 45)
                            or (not contact_stop_on_load and not maintain_grip and settle_after_s <= 0.0 and wp_elapsed >= 0.22 and max(arm_gaps) <= 60)
                        )
                    )
                    or (
                        contact_stop_on_load
                        and wp_elapsed >= 0.75
                        and all(stopped_streak[sid] >= 6 for sid in range(1, 6))
                    )
                )
            ):
                break

            pitch_gap_ok = (not enable_gravity_trim) or all(abs(tgt[sid] - present[sid]) <= 6 for sid in (2, 3, 4))
            if (
                cmd_at_target
                and wp_elapsed >= 0.22
                and max(arm_gaps) <= 9
                and pitch_gap_ok
                and arm_delta <= 4
                and (arm_only or grip_gap <= 25 or (stopped_streak[6] >= 4 and grip_gap <= 95))
            ):
                break

            near_final_no_trim = (not enable_gravity_trim) and max(arm_gaps) <= 65
            fast_no_trim = near_final_no_trim and (not contact_stop_on_load) and settle_after_s <= 0.0
            eff_settle_window_s = 0.12 if fast_no_trim else settle_window_s
            min_settle_t = 0.32 if fast_no_trim else 0.50
            settled = False
            if wp_elapsed >= min_settle_t:
                past_ref = next(
                    (p for ts, p in reversed(history) if step_start - ts >= eff_settle_window_s),
                    None,
                )
                if past_ref is not None:
                    settled = all(abs(present[sid] - past_ref[sid]) <= 2 for sid in range(1, 6))

            trim_saturated = all(
                abs(tgt[sid] - present[sid]) <= (10 if sid == 1 else (8 if trim_moved_once[sid] else 7))
                or (sid == 5 and stopped_streak[sid] >= 4 and abs(tgt[sid] - present[sid]) <= (55 if settled else 32))
                or (trim_reversals[sid] >= 2 and abs(tgt[sid] - present[sid]) <= 18)
                or abs(trim[sid]) >= ((J1_TRIM_MAX_TICKS if sid == 1 else TRIM_MAX_TICKS) - 4)
                or loads[sid] >= 620
                for sid in range(1, 6)
            )
            trim_polish_done = enable_gravity_trim and (
                (wp_elapsed >= 1.8 and max(arm_gaps) <= 18)
                or (wp_elapsed >= 2.4 and max(arm_gaps) <= 28)
            )
            grip_settled = arm_only or grip_gap <= 55 or (stopped_streak[6] >= 4 and grip_gap <= 95)
            no_trim_min_t = 0.35 if fast_no_trim else 0.65
            no_trim_streak = 3 if fast_no_trim else (6 if max(arm_gaps) > 65 else 4)
            no_trim_settled = (
                not enable_gravity_trim
                and wp_elapsed >= no_trim_min_t
                and all(stopped_streak[sid] >= no_trim_streak for sid in range(1, 6))
            )
            if (
                settled
                and cmd_at_target
                and grip_settled
                and (no_trim_settled or trim_saturated or trim_polish_done)
            ):
                if max(arm_gaps) > (95 if not enable_gravity_trim else 55):
                    blocked = True
                    logger.warning(
                        "轨迹未达终点提前停稳: max_gap=%d gaps=%s loads=%s wp_elapsed=%.2fs",
                        max(arm_gaps),
                        arm_gaps,
                        [loads[s] for s in range(1, 6)],
                        wp_elapsed,
                    )
                break

        if step_start - t0 >= timeout_s:
            arm_gaps = [abs(final_tgt[sid] - present[sid]) for sid in range(1, 6)]
            grip_gap = 0 if arm_only else abs(final_tgt[6] - present[6])
            if not at_final_wp or max(arm_gaps) > 55 or grip_gap > 65:
                blocked = True
            break

        elapsed_tick = time.monotonic() - step_start
        if period > elapsed_tick:
            time.sleep(period - elapsed_tick)

    # 到位静置缓冲（Settling Time）：消除 3D 打印臂残余晃动，连续 2 帧近零或达到缓冲上限后返回
    if not aborted and settle_after_s > 0.0:
        settle_deadline = time.monotonic() + min(0.35, float(settle_after_s))
        stable_frames = 0
        prev_snap = dict(present)
        while time.monotonic() < settle_deadline:
            if abort_fn is not None and abort_fn():
                aborted = True
                break
            time.sleep(0.05)
            snap = read_arm_ticks(bus, prev_snap)
            if max(abs(snap[sid] - prev_snap[sid]) for sid in range(1, 6)) <= 2:
                stable_frames += 1
                if stable_frames >= 2 and (settle_deadline - time.monotonic()) <= 0.12:
                    prev_snap = snap
                    break
            else:
                stable_frames = 0
            prev_snap = snap
        final_ticks = prev_snap
    elif enable_gravity_trim:
        time.sleep(0.05)
        final_ticks = read_arm_ticks(bus, present)
    else:
        final_ticks = dict(present)

    # 若本段轨迹把夹爪张开到全张限位且实测自然停在限位前 5~65 ticks，原地锁目标防 6 号舵机空闲顶死发烫
    if not aborted and not arm_only:
        try:
            open_t = gripper_open_tick()
            if (
                abs(final_tgt[6] - open_t) <= 4
                and 4 < abs(final_ticks[6] - final_tgt[6]) <= 65
                and hasattr(bus, "set_goal")
            ):
                bus.set_goal(6, final_ticks[6], ignore_status=True)
        except Exception:
            pass

    return MotionResult(
        achieved_ticks=final_ticks,
        achieved_pose=fk_ticks(final_ticks),
        elapsed_s=round(time.monotonic() - t0, 2),
        blocked=blocked,
        aborted=aborted,
    )


def execute_safe_trajectory(
    bus: ServoBus,
    start_ticks: dict[int, int],
    target_ticks: dict[int, int],
    timeout_s: float = 10.0,
    keep_vertical: bool = False,
    abort_fn: Callable[[], bool] | None = None,
    settle_after_s: float = 0.14,
    max_speed_rad_s: float = DEFAULT_MAX_JOINT_SPEED_RAD_S,
    blend_ticks: int = WAYPOINT_BLEND_TICKS,
    enable_gravity_trim: bool = True,
    contact_stop_on_load: bool = False,
    maintain_grip: bool = False,
    waypoint_speeds: list[float] | None = None,
    waypoint_blends: list[int] | None = None,
    contact_stop_from_wp_idx: int | None = None,
    on_waypoint_reached: Callable[[int, dict[int, int]], bool] | None = None,
) -> MotionResult:
    """单目标平滑轨迹（基于舵机硬件加减速 + 多轴同步速度 + 关节限位双重裁剪）。"""
    return execute_cartesian_path(
        bus,
        start_ticks,
        [target_ticks],
        timeout_s=timeout_s,
        keep_vertical=keep_vertical,
        abort_fn=abort_fn,
        settle_after_s=settle_after_s,
        max_speed_rad_s=max_speed_rad_s,
        blend_ticks=blend_ticks,
        enable_gravity_trim=enable_gravity_trim,
        contact_stop_on_load=contact_stop_on_load,
        maintain_grip=maintain_grip,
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
