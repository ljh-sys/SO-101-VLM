"""Kinematics and Cartesian motion engine for SO-101 robotic arm.

Enforces:
1. Joint 5 (wrist roll) fixed at 2048.
2. Joint 4 (wrist flex) dynamically compensated to keep end-effector strictly vertical.
3. Teachable cruise height (Z_cruise) and grasp depth (Z_grasp).
4. Pure 2-word command execution: 向前, 向后, 向左, 向右, 下探, 闭爪, 抬起, 张爪, 完成.
"""
from __future__ import annotations

import math
import time
from typing import Any, Tuple

from servo_bus import POSITION_CENTER, POSITION_MAX, POSITION_MIN, ServoBus

# Link lengths in mm (SO-101 follower specifications)
L1 = 116.0       # Upper arm (J2 -> J3)
L2 = 135.0       # Forearm (J3 -> J4)
L_TOOL = 103.4   # Wrist to gripper tip (J4 -> TCP)
H_BASE = 62.4    # Base height to J2

TICKS_PER_DEG = 4096.0 / 360.0
DEG_PER_TICK = 360.0 / 4096.0

# Workspace bounding box (mm)
X_MIN, X_MAX = 70.0, 280.0
Y_MIN, Y_MAX = -180.0, 180.0
Z_MIN, Z_MAX = -40.0, 320.0
MAX_STEP_MM = 50.0

# Gripper ticks: 2700 = open (张爪/松爪/释放), 1890 = closed (闭爪/抓紧/抓取)
GRIPPER_OPEN = 2700
GRIPPER_CLOSE = 1890

# Base yaw scale at ~200mm radius: 1mm arc length = 1/200 rad = ~3.26 ticks
TICKS_PER_MM_YAW = 3.26

# Default taught heights (stored in SQLite)
DEFAULT_CRUISE_Z = 65.0
DEFAULT_GRASP_Z = 5.0
DEFAULT_STEP_MM = 20.0


_VERTICAL_A = -0.3824
_VERTICAL_B = -0.8076
_VERTICAL_C = 5441.0
_VERTICAL_LOADED = False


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
    """Calculate Joint 4 tick so the gripper stays strictly vertical downwards.

    Uses regression parameters (a, b, c) learned from user teaching poses or default model:
      t4 = round(a * t2 + b * t3 + c)
    """
    global _VERTICAL_LOADED, _VERTICAL_A, _VERTICAL_B, _VERTICAL_C
    if not _VERTICAL_LOADED:
        refresh_vertical_calib()
    t4 = int(round(_VERTICAL_A * t2 + _VERTICAL_B * t3 + _VERTICAL_C))
    return max(1200, min(3500, t4))


def estimate_cartesian_position(ticks: dict[int, int]) -> tuple[float, float, float]:
    """Estimate Cartesian TCP (X, Y, Z mm) from joint ticks."""
    t1 = ticks.get(1, POSITION_CENTER)
    t2 = ticks.get(2, POSITION_CENTER)
    t3 = ticks.get(3, POSITION_CENTER)
    t4 = ticks.get(4, POSITION_CENTER)

    # Base yaw angle: when t1 decreases, moves to camera left (+Y); when t1 increases, moves right (-Y)
    q1 = math.radians((POSITION_CENTER - t1) * DEG_PER_TICK)

    # Reach and height approximation around operational workspace
    reach_mm = 160.0 + (t2 - 2048) * 0.12 - (t3 - 2048) * 0.14
    height_mm = 120.0 - (t2 - 2048) * 0.18 - (t3 - 2048) * 0.08 + (t4 - 2800) * 0.06

    x = max(60.0, min(290.0, reach_mm * math.cos(q1)))
    y = max(-180.0, min(180.0, reach_mm * math.sin(q1)))
    z = max(-40.0, min(350.0, height_mm))

    return round(x, 1), round(y, 1), round(z, 1)


def parse_and_apply_command(
    action: str,
    value_mm: float,
    current_ticks: dict[int, int],
    cruise_z: float = DEFAULT_CRUISE_Z,
    grasp_z: float = DEFAULT_GRASP_Z,
) -> tuple[dict[int, int] | None, tuple[float, float, float], str]:
    """Parse pure 2-word actions into target servo ticks.

    Guarantees:
      - Joint 5 is always locked at 2048.
      - Joint 4 is dynamically compensated to maintain vertical orientation.

    Supported actions:
      '向前' / 'forward': forward on 2D plane (+X)
      '向后' / 'backward': backward on 2D plane (-X)
      '向左' / 'left': left on 2D plane (+Y)
      '向右' / 'right': right on 2D plane (-Y)
      '下探' / 'dive': open gripper and lower vertically to grasp height (grasp_z)
      '闭爪' / 'close': close gripper (1890)
      '抬起' / 'lift': vertically lift by +50mm or to cruise height
      '张爪' / 'open': open gripper (2700)
      '完成' / 'done': hold current pose
    """
    val = max(5.0, min(MAX_STEP_MM, float(value_mm) if value_mm else DEFAULT_STEP_MM))
    action_clean = action.strip().lower()

    target = dict(current_ticks)
    for sid in range(1, 7):
        if sid not in target:
            target[sid] = POSITION_CENTER

    # Enforce Joint 5 fixed
    target[5] = 2048

    if action_clean in ("向前", "forward", "front"):
        target[2] = int(target[2] + val * 6.5)
        target[3] = int(target[3] - val * 5.5)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"向前对齐 {val:.0f} mm"

    elif action_clean in ("向后", "backward", "back"):
        target[2] = int(target[2] - val * 6.5)
        target[3] = int(target[3] + val * 5.5)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"向后对齐 {val:.0f} mm"

    elif action_clean in ("向左", "left"):
        target[1] = int(target[1] - val * TICKS_PER_MM_YAW)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"向左对齐 {val:.0f} mm"

    elif action_clean in ("向右", "right"):
        target[1] = int(target[1] + val * TICKS_PER_MM_YAW)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"向右对齐 {val:.0f} mm"

    elif action_clean in ("下探", "下潜", "向下", "dive", "down"):
        # Open gripper first
        target[6] = GRIPPER_OPEN
        # Vertical descent: adjust J2 & J3 to lower Z while compensating J4
        curr_x, curr_y, curr_z = estimate_cartesian_position(current_ticks)
        delta_z = max(5.0, curr_z - grasp_z)
        target[2] = int(target[2] + delta_z * 7.0)
        target[3] = int(target[3] + delta_z * 4.5)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"张爪并垂直下探至抓取高度 (约 {grasp_z:.0f} mm)"

    elif action_clean in ("闭爪", "抓爪", "抓取", "close", "grip"):
        target[6] = GRIPPER_CLOSE
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = "闭合夹爪，抓紧目标物品"

    elif action_clean in ("抬起", "拿起", "向上", "lift", "up"):
        # Keep gripper closed
        target[6] = GRIPPER_CLOSE
        # Lift arm vertically by +50mm
        lift_mm = 50.0
        target[2] = int(target[2] - lift_mm * 7.0)
        target[3] = int(target[3] - lift_mm * 4.5)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = f"垂直向上抬起 {lift_mm:.0f} mm"

    elif action_clean in ("张爪", "松爪", "open", "release"):
        target[6] = GRIPPER_OPEN
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = "张开末端夹爪"

    elif action_clean in ("完成", "结束", "done", "complete"):
        target[4] = compute_vertical_wrist_tick(target[2], target[3])
        desc = "任务已完成，保持当前位姿"

    else:
        return None, estimate_cartesian_position(current_ticks), f"未知动作指令: {action}"

    # Strict physical safety limits for STS3215 on SO-101
    target[1] = max(800, min(3300, target[1]))
    target[2] = max(800, min(3000, target[2]))
    target[3] = max(900, min(3200, target[3]))
    target[4] = max(1000, min(3400, target[4]))
    target[5] = 2048  # Always fixed at 2048
    target[6] = max(1600, min(3000, target[6]))

    new_pos = estimate_cartesian_position(target)
    return target, new_pos, desc


def adjust_to_cruise_height(
    current_ticks: dict[int, int],
    target_cruise_z: float = DEFAULT_CRUISE_Z,
) -> tuple[dict[int, int], tuple[float, float, float]]:
    """Compute servo ticks to bring TCP to the taught cruise height with vertical gripper."""
    target = dict(current_ticks)
    target[5] = 2048
    _, _, curr_z = estimate_cartesian_position(current_ticks)
    diff_z = target_cruise_z - curr_z

    if abs(diff_z) > 4.0:
        target[2] = int(target[2] - diff_z * 7.0)
        target[3] = int(target[3] - diff_z * 4.5)
        target[4] = compute_vertical_wrist_tick(target[2], target[3])

    target[1] = max(800, min(3300, target.get(1, 2048)))
    target[2] = max(800, min(3000, target.get(2, 2048)))
    target[3] = max(900, min(3200, target.get(3, 2048)))
    target[4] = compute_vertical_wrist_tick(target[2], target[3])
    target[5] = 2048
    target[6] = max(1600, min(3000, target.get(6, GRIPPER_OPEN)))

    new_xyz = estimate_cartesian_position(target)
    return target, new_xyz


def execute_smooth_trajectory(
    bus: ServoBus,
    start_ticks: dict[int, int],
    target_ticks: dict[int, int],
    duration_s: float = 0.6,
    substeps: int = 12,
    keep_vertical: bool = True,
) -> None:
    """Smoothly interpolate all 6 servos using sync_set_goals broadcast.

    When keep_vertical is True, dynamically compensates Joint 4 and locks Joint 5 at 2048
    at every substep so the gripper stays strictly vertical throughout the entire motion.
    """
    if substeps < 1:
        if keep_vertical:
            target_ticks[4] = compute_vertical_wrist_tick(
                target_ticks.get(2, POSITION_CENTER), target_ticks.get(3, POSITION_CENTER)
            )
            target_ticks[5] = 2048
        bus.sync_set_goals(target_ticks)
        return

    delay = duration_s / substeps
    for i in range(1, substeps + 1):
        alpha = i / substeps
        step_pos = {}
        for sid in range(1, 7):
            s_val = start_ticks.get(sid, POSITION_CENTER)
            e_val = target_ticks.get(sid, s_val)
            step_pos[sid] = int(round(s_val + alpha * (e_val - s_val)))
        if keep_vertical:
            step_pos[4] = compute_vertical_wrist_tick(step_pos[2], step_pos[3])
            step_pos[5] = 2048
        bus.sync_set_goals(step_pos)
        time.sleep(delay)
