"""Exact SO-101 URDF kinematics, closed-loop safe motion control, and gripper feedback.

Built on the physical SO-101 (so101_new_calib.urdf) 4x4 transform chain verified
against real servo telemetry:
  - Ticks center: 2048 == 0.0 deg (4096 ticks / 360 deg, sign = +1)
  - Base frame (+X forward, +Y arm's left, +Z up from table surface z=0)
  - Gripper ticks (measured mechanical stops ~1434 / ~2886):
    2850 = fully open (100%), 1450 = fully closed (0%)

Includes:
  1. Exact 3D Forward Kinematics (`fk_ticks`) & 4-DoF Damped-LS IK (`solve_ik`).
  2. Closed-loop `LEAD_TICKS` clamped trajectory execution (`execute_safe_trajectory`)
     with settle detection, collision/block detection, and instant abort support.
  3. Smart gripper closure with physical stall-based `holding` detection and
     current-relief goal clamping (`execute_gripper`).
  4. Backward-compatible 2-word action & vertical-teach regression helpers.
"""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Callable

from servo_bus import POSITION_CENTER, POSITION_MAX, POSITION_MIN, ServoBus, ServoError

logger = logging.getLogger(__name__)

TICKS_PER_DEG = 4096.0 / 360.0
DEG_PER_TICK = 360.0 / 4096.0

# Exact SO-101 URDF joint origins (metres) and RPY (radians) from base_link -> gripper_frame_link
_JOINTS_URDF: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),      # J1 shoulder_pan
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),               # J2 shoulder_lift
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),     # J3 elbow_flex
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),      # J4 wrist_flex
    ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),             # J5 wrist_roll
)
_FIXED_TIP_XYZ = (-0.0079, -0.000218121, -0.0981274)
_FIXED_TIP_RPY = (0.0, 3.14159, 0.0)

# Safe joint angle bounds in degrees (URDF limits keeping elbow-up branch)
JOINT_LIMITS_DEG: tuple[tuple[float, float], ...] = (
    (-105.0, 105.0),   # J1 shoulder_pan
    (-95.0, 88.0),     # J2 shoulder_lift (<=88 avoids elbow-down inversion)
    (-92.0, 95.0),     # J3 elbow_flex
    (-98.0, 102.0),    # J4 wrist_flex
    (-150.0, 150.0),   # J5 wrist_roll
)

# Workspace limits (mm) in robot base frame (allows negative Z when arm sits on rover/stand)
X_MIN_MM, X_MAX_MM = 90.0, 325.0
Y_MIN_MM, Y_MAX_MM = -240.0, 240.0
Z_FLOOR_MM, Z_MAX_MM = -160.0, 260.0
MAX_STEP_MM = 120.0

# Gripper calibration measured on the physical arm:
# hard stops are ~1434 (closed end, lower ticks) and ~2886 (open end, higher ticks).
# Keep a small margin from both stops so the servo is not parked on a hard limit.
GRIPPER_OPEN = 2850     # 100% fully open
GRIPPER_CLOSE = 1450    # 0% fully closed
GRIPPER_HOLD_MIN = 1535 # an empty close reaches ~1450; a held object stops above this
GRIPPER_HOLD_MAX = 2730 # above this the jaws are essentially still open

# Safe closed-loop motion constants (inspired by timzwu/06_general_llm)
CLAMP_TICKS = 60          # Minimum per-tick step floor (~5.3 deg)
LEAD_TICKS = 240          # Max lead allowed ahead of actual measured servo position (~21 deg)
CONTROL_HZ = 25.0

# Default heights & step (stored in SQLite)
DEFAULT_CRUISE_Z = 70.0
DEFAULT_GRASP_Z = 12.0
DEFAULT_STEP_MM = 20.0

# Rest pose matching safe elevated center hover (190, 0, 75mm, pitch=90 deg)
SAFE_HOME_TICKS: dict[int, int] = {
    1: 2048,
    2: 1852,
    3: 2261,
    4: 3054,
    5: 2048,
    6: GRIPPER_OPEN,
}

# Compact side-parked pose clearing front camera center view (X=119.4, Y=-139.7, Z=61.9mm)
PARK_OUT_OF_VIEW_TICKS: dict[int, int] = {
    1: 2731,
    2: 1593,
    3: 2560,
    4: 2788,
    5: 2048,
    6: GRIPPER_OPEN,
}

# Vertical wrist regression parameters: t4 = a * t2 + b * t3 + c
_VERTICAL_A = -1.0
_VERTICAL_B = -1.0
_VERTICAL_C = 7190.0
_VERTICAL_LOADED = False


def _rot_x(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[1.0, 0.0, 0.0, 0.0], [0.0, c, -s, 0.0], [0.0, s, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _rot_y(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _rot_z(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _matmul(A: list[list[float]], B: list[list[float]]) -> list[list[float]]:
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _tf(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> list[list[float]]:
    T = _matmul(_rot_z(rpy[2]), _matmul(_rot_y(rpy[1]), _rot_x(rpy[0])))
    T[0][3], T[1][3], T[2][3] = xyz[0], xyz[1], xyz[2]
    return T


_STATIC_TFS = [_tf(xyz, rpy) for xyz, rpy in _JOINTS_URDF]
_TIP_TF = _tf(_FIXED_TIP_XYZ, _FIXED_TIP_RPY)


def tick_to_deg(tick: int | float) -> float:
    return (float(tick) - POSITION_CENTER) * DEG_PER_TICK


def deg_to_tick(deg: float) -> int:
    return max(POSITION_MIN, min(POSITION_MAX, int(round(POSITION_CENTER + deg * TICKS_PER_DEG))))


def gripper_tick_to_pct(tick: int | float) -> float:
    pct = (float(tick) - GRIPPER_CLOSE) / float(GRIPPER_OPEN - GRIPPER_CLOSE) * 100.0
    return round(max(0.0, min(100.0, pct)), 1)


def refresh_vertical_calib() -> tuple[float, float, float, bool]:
    global _VERTICAL_A, _VERTICAL_B, _VERTICAL_C, _VERTICAL_LOADED
    try:
        import teach
        info = teach.get_vertical_calib()
        _VERTICAL_A = info["a"]
        _VERTICAL_B = info["b"]
        _VERTICAL_C = info["c"]
        _VERTICAL_LOADED = True
        return _VERTICAL_A, _VERTICAL_B, _VERTICAL_C, info["calibrated"]
    except Exception:
        return _VERTICAL_A, _VERTICAL_B, _VERTICAL_C, False


def compute_vertical_wrist_tick(t2: int, t3: int) -> int:
    """Calculate Joint 4 tick so the gripper stays vertically downwards.

    Uses taught regression t4 = round(a * t2 + b * t3 + c) when calibrated,
    or falls back to exact URDF sum relation (q2 + q3 + q4 = 90 deg).
    """
    global _VERTICAL_LOADED
    if not _VERTICAL_LOADED:
        refresh_vertical_calib()
    t4 = int(round(_VERTICAL_A * t2 + _VERTICAL_B * t3 + _VERTICAL_C))
    return max(950, min(3300, t4))


def _vertical_pitch_target_deg() -> float:
    """Return pitch_deg that matches the user's taught vertical calibration (near 90 deg)."""
    global _VERTICAL_LOADED
    if not _VERTICAL_LOADED:
        refresh_vertical_calib()
    # Evaluate taught regression at nominal mid pose (2048, 2048) to recover empirical pitch offset
    t4_mid = _VERTICAL_A * 2048 + _VERTICAL_B * 2048 + _VERTICAL_C
    pitch_deg = tick_to_deg(t4_mid)
    return max(82.0, min(98.0, pitch_deg))


def fk_deg(q_deg: list[float]) -> tuple[float, float, float, float, float]:
    """Exact SO-101 forward kinematics from joint degrees [q1..q5].

    Returns (x_mm, y_mm, z_mm, pitch_deg, roll_deg).
    """
    T = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    for stf, q in zip(_STATIC_TFS, q_deg):
        T = _matmul(T, _matmul(stf, _rot_z(math.radians(q))))
    T = _matmul(T, _TIP_TF)

    x_mm = T[0][3] * 1000.0
    y_mm = T[1][3] * 1000.0
    z_mm = T[2][3] * 1000.0
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, -T[2][2]))))
    roll_deg = float(q_deg[4]) if len(q_deg) >= 5 else 0.0
    return x_mm, y_mm, z_mm, pitch_deg, roll_deg


def fk_ticks(ticks: dict[int, int]) -> dict[str, float]:
    """Compute exact URDF fingertip pose from servo ticks."""
    q_deg = [tick_to_deg(ticks.get(sid, POSITION_CENTER)) for sid in range(1, 6)]
    x_mm, y_mm, z_mm, pitch_deg, roll_deg = fk_deg(q_deg)
    g_tick = ticks.get(6, GRIPPER_OPEN)
    return {
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "z_mm": round(z_mm, 1),
        "pitch_deg": round(pitch_deg, 1),
        "roll_deg": round(roll_deg, 1),
        "gripper_pct": gripper_tick_to_pct(g_tick),
        "gripper_tick": int(g_tick),
    }


def joints_deg_from_ticks(ticks: dict[int, int]) -> dict[str, float]:
    """Return human-readable joint angles (deg) and gripper opening (%) for VLM prompts."""
    return {
        "shoulder_pan": round(tick_to_deg(ticks.get(1, POSITION_CENTER)), 1),
        "shoulder_lift": round(tick_to_deg(ticks.get(2, POSITION_CENTER)), 1),
        "elbow_flex": round(tick_to_deg(ticks.get(3, POSITION_CENTER)), 1),
        "wrist_flex": round(tick_to_deg(ticks.get(4, POSITION_CENTER)), 1),
        "wrist_roll": round(tick_to_deg(ticks.get(5, POSITION_CENTER)), 1),
        "gripper_pct": gripper_tick_to_pct(ticks.get(6, GRIPPER_OPEN)),
    }


def clamp_joint_targets(
    joint_deg_updates: dict[int, float],
    gripper_pct: float | None,
    base_ticks: dict[int, int],
) -> dict[int, int]:
    """Convert joint angle updates (deg) & optional gripper % into clamped servo target ticks."""
    target = {sid: int(base_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 7)}
    for sid, deg in joint_deg_updates.items():
        if 1 <= sid <= 5:
            lo, hi = JOINT_LIMITS_DEG[sid - 1]
            clamped_deg = max(lo, min(hi, float(deg)))
            target[sid] = deg_to_tick(clamped_deg)
    if gripper_pct is not None:
        pct = max(0.0, min(100.0, float(gripper_pct)))
        target[6] = int(round(GRIPPER_CLOSE + (GRIPPER_OPEN - GRIPPER_CLOSE) * (pct / 100.0)))
    return target


def estimate_cartesian_position(ticks: dict[int, int]) -> tuple[float, float, float]:
    """Backward-compatible helper returning exact URDF fingertip (x, y, z) in mm."""
    pose = fk_ticks(ticks)
    return pose["x_mm"], pose["y_mm"], pose["z_mm"]


def solve_ik(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    pitch_deg: float = 90.0,
    roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
) -> tuple[dict[int, int] | None, float, str]:
    """Solve exact 4-DoF URDF inverse kinematics for fingertip (x, y, z, pitch) + wrist roll.

    Returns (target_ticks_1_to_5, position_error_mm, error_or_status_msg).
    """
    if not (X_MIN_MM <= target_x_mm <= X_MAX_MM and Y_MIN_MM <= target_y_mm <= Y_MAX_MM):
        return None, 999.0, (
            f"目标水平位置超出安全工作区 (X:[{X_MIN_MM:.0f},{X_MAX_MM:.0f}], Y:[{Y_MIN_MM:.0f},{Y_MAX_MM:.0f}])"
        )
    if not (Z_FLOOR_MM <= target_z_mm <= Z_MAX_MM):
        return None, 999.0, (
            f"目标高度 Z={target_z_mm:.1f}mm 超出安全高度限制 ([{Z_FLOOR_MM:.0f},{Z_MAX_MM:.0f}]mm)"
        )

    r_target = math.hypot(target_x_mm, target_y_mm)
    if r_target < 75.0 or r_target > 335.0:
        return None, 999.0, f"目标距底座水平半径 {r_target:.0f}mm 超出机械臂物理臂展 (75~335mm)"

    t_pitch = max(25.0, min(105.0, float(pitch_deg)))
    q5_clamped = max(JOINT_LIMITS_DEG[4][0], min(JOINT_LIMITS_DEG[4][1], float(roll_deg)))

    q1_init = -math.degrees(math.atan2(target_y_mm, target_x_mm)) if r_target > 10.0 else 0.0
    seeds: list[list[float]] = []
    if seed_ticks is not None:
        seeds.append([tick_to_deg(seed_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 5)])
    # Elbow-up canonical seeds covering near, mid, and far reaches
    seeds.extend([
        [q1_init, 0.0, 20.0, t_pitch - 20.0],
        [q1_init, 45.0, -45.0, t_pitch],
        [q1_init, -20.0, 60.0, t_pitch - 40.0],
    ])

    best_score = float("inf")
    best_q: list[float] | None = None
    best_pos_err = float("inf")
    best_ang_err = float("inf")

    eps = 0.05
    lam = 0.015

    for seed in seeds:
        q = [max(JOINT_LIMITS_DEG[i][0], min(JOINT_LIMITS_DEG[i][1], seed[i])) for i in range(4)]
        for _ in range(40):
            x, y, z, p, _ = fk_deg(q + [q5_clamped])
            pos_err = math.sqrt((target_x_mm - x) ** 2 + (target_y_mm - y) ** 2 + (target_z_mm - z) ** 2)
            ang_err = abs(t_pitch - p)
            if pos_err < 0.25 and ang_err < 0.3:
                best_q = q
                best_pos_err = pos_err
                best_ang_err = ang_err
                best_score = pos_err
                break

            e = [target_x_mm - x, target_y_mm - y, target_z_mm - z, (t_pitch - p) * 2.0]
            J = [[0.0] * 4 for _ in range(4)]
            for j in range(4):
                qp = list(q)
                qp[j] += eps
                xp, yp, zp, pp, _ = fk_deg(qp + [q5_clamped])
                J[0][j] = (xp - x) / eps
                J[1][j] = (yp - y) / eps
                J[2][j] = (zp - z) / eps
                J[3][j] = ((pp - p) * 2.0) / eps

            # Solve (J^T J + lam I) dq = J^T e
            A = [
                [
                    sum(J[k][r] * J[k][c] for k in range(4)) + (lam if r == c else 0.0)
                    for c in range(4)
                ]
                + [sum(J[k][r] * e[k] for k in range(4))]
                for r in range(4)
            ]
            for i in range(4):
                piv = max(range(i, 4), key=lambda r: abs(A[r][i]))
                A[i], A[piv] = A[piv], A[i]
                if abs(A[i][i]) < 1e-12:
                    continue
                for r in range(4):
                    if r != i:
                        factor = A[r][i] / A[i][i]
                        for c in range(i, 5):
                            A[r][c] -= factor * A[i][c]
            dq = [A[i][4] / A[i][i] if abs(A[i][i]) > 1e-12 else 0.0 for i in range(4)]
            max_step = max(abs(d) for d in dq)
            scale = min(1.0, 15.0 / max_step) if max_step > 1e-9 else 1.0
            for j in range(4):
                q[j] = max(JOINT_LIMITS_DEG[j][0], min(JOINT_LIMITS_DEG[j][1], q[j] + dq[j] * scale))

        x, y, z, p, _ = fk_deg(q + [q5_clamped])
        pos_err = math.sqrt((target_x_mm - x) ** 2 + (target_y_mm - y) ** 2 + (target_z_mm - z) ** 2)
        ang_err = abs(t_pitch - p)
        score = pos_err + ang_err * 1.5
        if score < best_score:
            best_score = score
            best_q = list(q)
            best_pos_err = pos_err
            best_ang_err = ang_err
        if best_pos_err < 0.25 and best_ang_err < 0.3:
            break

    if best_q is None or best_pos_err > 12.0:
        err_val = best_pos_err if best_q is not None else 999.0
        return None, err_val, f"姿态不可达 (逆解误差 {err_val:.1f}mm)"

    ticks_out = {sid: deg_to_tick(best_q[sid - 1]) for sid in range(1, 5)}
    ticks_out[5] = deg_to_tick(q5_clamped)
    return ticks_out, round(best_pos_err, 2), "ok"


def solve_ik_flexible_pitch(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    preferred_pitch_deg: float = 90.0,
    roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
) -> tuple[dict[int, int] | None, float, str]:
    """Try preferred_pitch_deg first; relax pitch when deep negative Z or workspace edge requires it."""
    candidates = [preferred_pitch_deg]
    for fallback in (82.0, 72.0, 62.0, 50.0, 38.0, 28.0):
        if fallback < preferred_pitch_deg - 4.0:
            candidates.append(fallback)
    last_msg = ""
    for p in candidates:
        sol, err, msg = solve_ik(
            target_x_mm, target_y_mm, target_z_mm, pitch_deg=p, roll_deg=roll_deg, seed_ticks=seed_ticks
        )
        if sol is not None:
            return sol, err, msg
        last_msg = msg
    return None, 999.0, last_msg


def _solve_vertical_descent_ik(
    tx: float,
    ty: float,
    new_z: float,
    preferred_pitch_deg: float,
    roll_deg: float,
    seed_ticks: dict[int, int],
) -> tuple[dict[int, int] | None, float, str]:
    """Solve downward Z step, adapting pitch or slight radial X/Y extension if edge-constrained."""
    sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, preferred_pitch_deg, roll_deg, seed_ticks)
    if sol is not None:
        return sol, err, msg

    r_now = math.hypot(tx, ty)
    if r_now <= 1.0:
        return None, err, msg
    ux, uy = tx / r_now, ty / r_now
    # Try nudging radial reach toward optimal ~185mm envelope so shoulder/elbow/wrist swap smoothly
    step_order = (15.0, -15.0, 30.0, -30.0, 45.0, -45.0) if r_now < 185.0 else (-15.0, 15.0, -30.0, 30.0, -45.0, 45.0)
    for dr in step_order:
        r_try = max(105.0, min(285.0, r_now + dr))
        sol, err, msg = solve_ik_flexible_pitch(
            ux * r_try, uy * r_try, new_z, preferred_pitch_deg, roll_deg, seed_ticks
        )
        if sol is not None:
            return sol, err, msg
    return None, err, msg


@dataclass
class MotionResult:
    achieved_ticks: dict[int, int]
    achieved_pose: dict[str, float]
    elapsed_s: float
    blocked: bool
    aborted: bool


def _read_arm_state(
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


def _read_arm_ticks(bus: ServoBus, fallback: dict[int, int]) -> dict[int, int]:
    positions, _ = _read_arm_state(bus, fallback)
    return positions


def execute_safe_trajectory(
    bus: ServoBus,
    start_ticks: dict[int, int],
    target_ticks: dict[int, int],
    timeout_s: float = 10.0,
    keep_vertical: bool = False,
    abort_fn: Callable[[], bool] | None = None,
) -> MotionResult:
    """Closed-loop bounded-step motion with fast gravity-droop trim and stall detection.

    For small jogs (diff <= 120 ticks), commands the target directly within LEAD_TICKS and
    quickly eliminates static gravity droop via bounded outer integral trim so jogs settle
    within ~0.4-0.9s while guarding against hard collisions.
    """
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
            freeze = _read_arm_ticks(bus, present)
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
        present, loads = _read_arm_state(bus, present, poll_sids)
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

            # Fast outer integral trim against static gravity sag once past initial impulse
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

        # Fast settle break when servos rest in small residual deadband instead of spinning to timeout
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
    final_ticks = _read_arm_ticks(bus, present)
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
    """Compatibility wrapper routing through safe closed-loop trajectory execution."""
    timeout = max(2.0, float(duration_s) * 2.5)
    return execute_safe_trajectory(
        bus, start_ticks, target_ticks, timeout_s=timeout, keep_vertical=keep_vertical
    )


def execute_gripper(
    bus: ServoBus,
    open_gripper: bool,
    timeout_s: float = 2.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """Open or close the gripper safely and detect physical object holding.

    Closing drives the jaws toward the low-tick closed end (1450). If they stop
    higher, within [GRIPPER_HOLD_MIN, GRIPPER_HOLD_MAX], an object is trapped
    between the jaws and the goal is relaxed slightly toward the closed target to
    relieve excess stall current.
    """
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
            # Stopped moving (either reached target or clamped an object)
            break
        time.sleep(0.05)

    # Relief stall current when holding an object so J6 does not overheat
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


def parse_and_apply_command(
    action: str,
    value_mm: float,
    current_ticks: dict[int, int],
    cruise_z: float = DEFAULT_CRUISE_Z,
    grasp_z: float = DEFAULT_GRASP_Z,
) -> tuple[dict[int, int] | None, tuple[float, float, float], str]:
    """Translate directional / atomic commands into exact IK target ticks."""
    val = max(5.0, min(MAX_STEP_MM, float(value_mm) if value_mm else DEFAULT_STEP_MM))
    action_clean = action.strip().lower()

    pose = fk_ticks(current_ticks)
    tx, ty = pose["x_mm"], pose["y_mm"]
    tz = max(Z_FLOOR_MM, pose["z_mm"])
    pitch_v = _vertical_pitch_target_deg()
    # Lock 5th axis (wrist_roll) to centered 0° across directional commands
    roll_curr = 0.0

    target = dict(current_ticks)
    for sid in range(1, 7):
        target.setdefault(sid, POSITION_CENTER)

    if action_clean in ("向前", "forward", "front"):
        sol, err, msg = solve_ik_flexible_pitch(tx + val, ty, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向前移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向前直线移动 {val:.0f} mm"

    elif action_clean in ("向后", "backward", "back"):
        sol, err, msg = solve_ik_flexible_pitch(tx - val, ty, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向后移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向后直线移动 {val:.0f} mm"

    elif action_clean in ("向左", "left"):
        sol, err, msg = solve_ik_flexible_pitch(tx, ty + val, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向左移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向左直线移动 {val:.0f} mm"

    elif action_clean in ("向右", "right"):
        sol, err, msg = solve_ik_flexible_pitch(tx, ty - val, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向右移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向右直线移动 {val:.0f} mm"

    elif action_clean in ("下探", "下潜", "dive"):
        target[6] = GRIPPER_OPEN
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, grasp_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法下探至 Z={grasp_z:.0f}mm: {msg}"
        target.update(sol)
        desc = f"张爪并垂直下探至抓取深度 (Z={grasp_z:.0f} mm)"

    elif action_clean in ("向下", "down"):
        step_z = max(2.0, float(value_mm) if value_mm else 10.0)
        new_z = max(Z_FLOOR_MM, tz - step_z)
        sol, err, msg = _solve_vertical_descent_ik(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法继续下降 {step_z:.0f}mm (目标 Z={new_z:.1f}mm): {msg}"
        target.update(sol)
        actual_z = fk_ticks(target)["z_mm"]
        desc = f"垂直下降 {step_z:.0f} mm (Z={actual_z:.1f} mm)"

    elif action_clean in ("向上", "up"):
        step_z = max(2.0, float(value_mm) if value_mm else 10.0)
        new_z = min(Z_MAX_MM, tz + step_z)
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法上升 {step_z:.0f}mm: {msg}"
        target.update(sol)
        desc = f"垂直上升 {step_z:.0f} mm (Z={new_z:.1f} mm)"

    elif action_clean in ("闭爪", "抓爪", "抓取", "close", "grip"):
        target[6] = GRIPPER_CLOSE
        desc = "闭合夹爪抓紧物品"

    elif action_clean in ("抬起", "拿起", "lift"):
        lift_mm = float(value_mm) if value_mm and value_mm > 0 else 50.0
        new_z = min(Z_MAX_MM, max(cruise_z + 10.0, tz + lift_mm))
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法抬起至 Z={new_z:.0f}mm: {msg}"
        target.update(sol)
        target[6] = GRIPPER_CLOSE
        desc = f"垂直抬起至 Z={new_z:.0f} mm"

    elif action_clean in ("张爪", "松爪", "open", "release"):
        target[6] = GRIPPER_OPEN
        desc = "张开末端夹爪"

    elif action_clean in ("完成", "结束", "done", "complete"):
        desc = "保持当前位姿"

    else:
        return None, (tx, ty, tz), f"未知动作指令: {action}"

    new_xyz = estimate_cartesian_position(target)
    return target, new_xyz, desc


def adjust_to_cruise_height(
    current_ticks: dict[int, int],
    target_cruise_z: float = DEFAULT_CRUISE_Z,
) -> tuple[dict[int, int], tuple[float, float, float]]:
    """Compute exact IK ticks to bring fingertip to taught cruise height with vertical wrist."""
    pose = fk_ticks(current_ticks)
    tx = max(130.0, min(280.0, pose["x_mm"]))
    ty = max(Y_MIN_MM, min(Y_MAX_MM, pose["y_mm"]))
    tz = max(Z_FLOOR_MM, min(Z_MAX_MM, float(target_cruise_z)))
    pitch_v = _vertical_pitch_target_deg()

    sol, _, _ = solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=pitch_v, roll_deg=0.0, seed_ticks=current_ticks)
    target = dict(current_ticks)
    if sol is not None:
        target.update(sol)
    else:
        # Safe center-workspace hover fallback if current (x, y) is unreachable at target_cruise_z
        sol_safe, _, _ = solve_ik_flexible_pitch(190.0, 0.0, tz, preferred_pitch_deg=pitch_v, roll_deg=0.0, seed_ticks=current_ticks)
        if sol_safe is not None:
            target.update(sol_safe)
    target.setdefault(6, current_ticks.get(6, GRIPPER_OPEN))
    return target, estimate_cartesian_position(target)
