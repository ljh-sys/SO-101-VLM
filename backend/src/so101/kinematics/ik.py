"""阻尼最小二乘逆解与关节限位。"""
from __future__ import annotations

import math

from so101.domain.servo import (
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    JOINT_LIMITS_DEG,
    POSITION_CENTER,
    X_MAX_MM,
    X_MIN_MM,
    Y_MAX_MM,
    Y_MIN_MM,
    Z_FLOOR_MM,
    Z_MAX_MM,
)
from so101.kinematics.fk import fk_deg, joint_deg_to_tick, joint_tick_to_deg


def clamp_joint_targets(
    joint_deg_updates: dict[int, float],
    gripper_pct: float | None,
    base_ticks: dict[int, int],
) -> dict[int, int]:
    """关节角与夹爪开度转目标刻度。"""
    target = {sid: int(base_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 7)}
    for sid, deg in joint_deg_updates.items():
        if 1 <= sid <= 5:
            lo, hi = JOINT_LIMITS_DEG[sid - 1]
            clamped_deg = max(lo, min(hi, float(deg)))
            target[sid] = joint_deg_to_tick(sid, clamped_deg)
    if gripper_pct is not None:
        pct = max(0.0, min(100.0, float(gripper_pct)))
        target[6] = int(round(GRIPPER_CLOSE + (GRIPPER_OPEN - GRIPPER_CLOSE) * (pct / 100.0)))
    return target


def solve_ik(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    pitch_deg: float = 90.0,
    roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
) -> tuple[dict[int, int] | None, float, str]:
    """解指尖 (x, y, z, pitch) 逆解。"""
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
        seeds.append([joint_tick_to_deg(sid, seed_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 5)])
    # 肘部朝上的典型初值，覆盖近中远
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

            # 解 (J^T J + lam I) dq = J^T e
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

    ticks_out = {sid: joint_deg_to_tick(sid, best_q[sid - 1]) for sid in range(1, 5)}
    ticks_out[5] = joint_deg_to_tick(5, q5_clamped)
    return ticks_out, round(best_pos_err, 2), "ok"


def solve_ik_flexible_pitch(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    preferred_pitch_deg: float = 90.0,
    roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
) -> tuple[dict[int, int] | None, float, str]:
    """优先用给定俯仰角，必要时放宽。"""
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


def solve_vertical_descent_ik(
    tx: float,
    ty: float,
    new_z: float,
    preferred_pitch_deg: float,
    roll_deg: float,
    seed_ticks: dict[int, int],
) -> tuple[dict[int, int] | None, float, str]:
    """垂直下探逆解，边界受限时微调半径。"""
    sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, preferred_pitch_deg, roll_deg, seed_ticks)
    if sol is not None:
        return sol, err, msg

    r_now = math.hypot(tx, ty)
    if r_now <= 1.0:
        return None, err, msg
    ux, uy = tx / r_now, ty / r_now
    # 径向微调，避开边界奇异
    step_order = (15.0, -15.0, 30.0, -30.0, 45.0, -45.0) if r_now < 185.0 else (-15.0, 15.0, -30.0, 30.0, -45.0, 45.0)
    for dr in step_order:
        r_try = max(105.0, min(285.0, r_now + dr))
        sol, err, msg = solve_ik_flexible_pitch(
            ux * r_try, uy * r_try, new_z, preferred_pitch_deg, roll_deg, seed_ticks
        )
        if sol is not None:
            return sol, err, msg
    return None, err, msg
