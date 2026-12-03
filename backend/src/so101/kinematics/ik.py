"""阻尼最小二乘逆解与关节限位。"""
from __future__ import annotations

import math

from so101.domain.servo import (
    JOINT_LIMITS_DEG,
    POSITION_CENTER,
    X_MAX_MM,
    X_MIN_MM,
    Y_MAX_MM,
    Y_MIN_MM,
    Z_FLOOR_MM,
    Z_MAX_MM,
)
from so101.kinematics.fk import (
    fk_deg,
    fk_wrist_tf_ticks,
    jaw_opening_dir_world,
    joint_deg_to_tick,
    joint_tick_to_deg,
)
from so101.kinematics.gripper import get_tcp_tip_tf, gripper_pct_to_tick
from so101.kinematics.transforms import matmul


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
        target[6] = gripper_pct_to_tick(gripper_pct)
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
    seed0_q: list[float] | None = None
    if seed_ticks is not None:
        seed0_q = [joint_tick_to_deg(sid, seed_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 5)]
        seeds.append(seed0_q)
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

    for seed_idx, seed in enumerate(seeds):
        q = [max(JOINT_LIMITS_DEG[i][0], min(JOINT_LIMITS_DEG[i][1], seed[i])) for i in range(4)]
        for _ in range(40):
            x, y, z, p, _ = fk_deg(q + [q5_clamped])
            pos_err = math.sqrt((target_x_mm - x) ** 2 + (target_y_mm - y) ** 2 + (target_z_mm - z) ** 2)
            ang_err = abs(t_pitch - p)
            if pos_err < 0.25 and ang_err < 0.3:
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
        # 若提供了连续路点初值，加入轻微关节连续性偏好，避免多解区域在中途突然翻枝抽动
        jump_pen = (
            0.035 * max(abs(q[j] - seed0_q[j]) for j in range(4))
            if seed0_q is not None
            else 0.0
        )
        score = pos_err + ang_err * 1.5 + jump_pen
        if score < best_score:
            best_score = score
            best_q = list(q)
            best_pos_err = pos_err
            best_ang_err = ang_err
        if seed_idx == 0 and seed0_q is not None and pos_err < 0.6 and ang_err < 0.8:
            break
        if best_pos_err < 0.25 and best_ang_err < 0.3 and seed0_q is None:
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
    """优先用给定俯仰角；若靠近关节限位（wrist_flex 逼近 102° 导致堵转/超调）或误差 > 2.5mm，以 2° 细步平滑放宽俯仰角择优。"""
    candidates = [float(preferred_pitch_deg)]
    for fallback in (88.0, 86.0, 84.0, 82.0, 80.0, 78.0, 76.0, 74.0, 70.0, 66.0, 62.0, 56.0, 50.0, 42.0, 32.0):
        if fallback < preferred_pitch_deg - 1.0:
            candidates.append(fallback)
    best_score = float("inf")
    best_sol: dict[int, int] | None = None
    best_err = float("inf")
    best_msg = ""
    seed_deg = (
        [joint_tick_to_deg(sid, seed_ticks.get(sid, POSITION_CENTER)) for sid in range(1, 5)]
        if seed_ticks is not None
        else None
    )
    for p in candidates:
        sol, err, msg = solve_ik(
            target_x_mm, target_y_mm, target_z_mm, pitch_deg=p, roll_deg=roll_deg, seed_ticks=seed_ticks
        )
        if sol is not None:
            wf_abs = abs(joint_tick_to_deg(4, sol[4]))
            # 位置精确且 4 号腕俯仰留足限位余量（远离 102° 硬限位），直接采用
            if err <= 2.5 and wf_abs <= 96.5:
                return sol, err, msg
            limit_pen = max(0.0, wf_abs - 96.5) * 1.2
            jump_pen = (
                0.03 * max(abs(joint_tick_to_deg(sid, sol[sid]) - seed_deg[sid - 1]) for sid in range(1, 5))
                if seed_deg is not None
                else 0.0
            )
            score = err + limit_pen + abs(preferred_pitch_deg - p) * 0.05 + jump_pen
            if score < best_score:
                best_score = score
                best_sol, best_err, best_msg = sol, err, msg
        elif not best_msg:
            best_msg = msg
    if best_sol is not None:
        return best_sol, best_err, best_msg
    return None, 999.0, best_msg


def compensate_single_jaw_xy(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    *,
    object_width_mm: float,
    pitch_deg: float = 90.0,
    roll_deg: float = -90.0,
    seed_ticks: dict[int, int] | None = None,
    clearance_mm: float = 4.0,
    grip_center_up_mm: float = 0.0,
) -> tuple[float, float, tuple[float, float]]:
    """SO-101 单动爪非对称张合中心补偿：将物体中心 (target_x, target_y) 换算为定爪尖应到达的目标 (cmd_x, cmd_y)。

    由于闭爪标定点位于定爪尖，而张爪时仅动爪沿 +e_x 方向摆开，定爪需向 -e_x 方向退让 (W/2 + clearance)，
    使两爪张开后精准将物体包在正中，避免定爪直接压顶撞歪/碰滚物体。
    当高空投放导致末端略微仰起（pitch < 90°）时，若指定 `grip_center_up_mm > 0`（被夹物体中心位于指尖上方沿指轴的距离），
    同步扣除指轴倾斜造成的水平向内偏移，确保释放瞬间物体质心正对目标中心。
    """
    w = max(0.0, min(95.0, float(object_width_mm)))
    up_offset = max(0.0, min(30.0, float(grip_center_up_mm)))
    if w <= 1.0 and up_offset <= 0.1:
        return round(float(target_x_mm), 1), round(float(target_y_mm), 1), (0.0, 0.0)

    # 放宽退让上限至 48mm（实机全张开跨度约 115mm），避免大物体被旧 35mm 上限截死导致定爪压顶砸偏物体
    shift_dist = max(0.0, min(48.0, w * 0.5 + max(0.0, float(clearance_mm)))) if w > 1.0 else 0.0
    cmd_x = float(target_x_mm)
    cmd_y = float(target_y_mm)
    shift_x, shift_y = 0.0, 0.0
    # 3 次不动点迭代：在退让后的真实 (cmd_x, cmd_y) 位姿重算动爪张开方向与指轴倾斜偏移，
    # 消除大偏航角（|Y| 较大）下因底座转角变化导致的 ~4mm 方向滞后误差以及高空倾角偏置
    for _ in range(3):
        ref_sol, _, _ = solve_ik_flexible_pitch(
            cmd_x,
            cmd_y,
            target_z_mm,
            preferred_pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            seed_ticks=seed_ticks,
        )
        if ref_sol is not None:
            ex, ey, _ = jaw_opening_dir_world(ref_sol)
        else:
            # 无法求参考逆解时用 J1 + J5 几何近似（向下俯仰时 +e_x 在水平面旋转角为 q1 + q5）
            q1_rad = -math.atan2(cmd_y, max(10.0, cmd_x))
            ang = -q1_rad + math.radians(roll_deg)
            ex, ey = math.cos(ang), math.sin(ang)

        if shift_dist > 0.0 and math.hypot(ex, ey) < 1e-6:
            return round(float(target_x_mm), 1), round(float(target_y_mm), 1), (0.0, 0.0)

        tilt_x, tilt_y = 0.0, 0.0
        if up_offset > 0.1 and ref_sol is not None:
            t_wrist = fk_wrist_tf_ticks(ref_sol)
            t_tip = matmul(t_wrist, get_tcp_tip_tf())
            ux = t_wrist[0][3] - t_tip[0][3]
            uy = t_wrist[1][3] - t_tip[1][3]
            uz = t_wrist[2][3] - t_tip[2][3]
            unorm = math.sqrt(ux * ux + uy * uy + uz * uz)
            if unorm > 1e-6:
                tilt_x = (ux / unorm) * up_offset
                tilt_y = (uy / unorm) * up_offset

        next_x = max(X_MIN_MM, min(X_MAX_MM, float(target_x_mm) - ex * shift_dist - tilt_x))
        next_y = max(Y_MIN_MM, min(Y_MAX_MM, float(target_y_mm) - ey * shift_dist - tilt_y))
        converged = math.hypot(next_x - cmd_x, next_y - cmd_y) < 0.15
        cmd_x, cmd_y = next_x, next_y
        shift_x = cmd_x - float(target_x_mm)
        shift_y = cmd_y - float(target_y_mm)
        if converged:
            break

    return round(cmd_x, 1), round(cmd_y, 1), (round(shift_x, 1), round(shift_y, 1))


def _wrap_pi(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def solve_perpendicular_roll_deg(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    axis_dx_mm: float,
    axis_dy_mm: float,
    *,
    pitch_deg: float = 90.0,
    preferred_roll_deg: float = -90.0,
    seed_ticks: dict[int, int] | None = None,
    min_axis_len_mm: float = 20.0,
    deadband_deg: float = 12.0,
    roll_limit_deg: float = 135.0,
) -> tuple[float, bool, float]:
    """根据物体在机械臂基座 XY 平面上的长轴向量，自动求解使两爪张合方向垂直于长轴的腕部 roll_deg。

    - 若长轴跨度过短（< min_axis_len_mm，如圆形/方形/小物体）或最优角与默认角相差不超过 deadband_deg，
      则直接保持 preferred_roll_deg（不无谓转腕），返回 (roll_deg, rotated=False, axis_len_mm)。
    - 利用两指夹爪 180° 对称性，在安全范围 [-roll_limit_deg, +roll_limit_deg] 内择优选取最靠近默认角的解。
    """
    axis_len = math.hypot(float(axis_dx_mm), float(axis_dy_mm))
    pref = max(-roll_limit_deg, min(roll_limit_deg, float(preferred_roll_deg)))
    if axis_len < float(min_axis_len_mm):
        return round(pref, 1), False, round(axis_len, 1)

    ref_sol, _, _ = solve_ik_flexible_pitch(
        target_x_mm,
        target_y_mm,
        target_z_mm,
        preferred_pitch_deg=pitch_deg,
        roll_deg=pref,
        seed_ticks=seed_ticks,
    )
    if ref_sol is None:
        return round(pref, 1), False, round(axis_len, 1)

    def _jaw_xy_angle_at_roll(r_deg: float) -> float:
        test_ticks = dict(ref_sol)
        test_ticks[5] = joint_deg_to_tick(5, r_deg)
        ex, ey, _ = jaw_opening_dir_world(test_ticks)
        return math.atan2(ey, ex)

    # 通过小步扰动直接由正向运动学测定 J5 旋转与世界系张合角的真实方向与灵敏度（零符号假设）
    probe_delta = 10.0 if pref + 10.0 <= roll_limit_deg else -10.0
    ang_ref = _jaw_xy_angle_at_roll(pref)
    ang_probe = _jaw_xy_angle_at_roll(pref + probe_delta)
    d_ang_deg = math.degrees(_wrap_pi(ang_probe - ang_ref))
    rate = d_ang_deg / probe_delta
    if abs(rate) < 0.25:
        return round(pref, 1), False, round(axis_len, 1)

    long_ang = math.atan2(float(axis_dy_mm), float(axis_dx_mm))
    target_angles = (long_ang + math.pi * 0.5, long_ang - math.pi * 0.5)

    candidates: list[float] = []
    for t_ang in target_angles:
        delta_world_deg = math.degrees(_wrap_pi(t_ang - ang_ref))
        base_roll = pref + delta_world_deg / rate
        for shift in (-360.0, 0.0, 360.0):
            cand = base_roll + shift
            if -roll_limit_deg <= cand <= roll_limit_deg:
                candidates.append(cand)

    if not candidates:
        return round(pref, 1), False, round(axis_len, 1)

    best_roll = min(candidates, key=lambda r: abs(r - pref))
    if abs(best_roll - pref) <= float(deadband_deg):
        return round(pref, 1), False, round(axis_len, 1)

    # 1 步闭环微调，消除非 90° 俯仰投影带来的微小偏差，使张合方向精确正交于长轴
    ang_now = _jaw_xy_angle_at_roll(best_roll)
    best_target = min(target_angles, key=lambda ta: abs(_wrap_pi(ta - ang_now)))
    err_deg = math.degrees(_wrap_pi(best_target - ang_now))
    refined_roll = max(-roll_limit_deg, min(roll_limit_deg, best_roll + err_deg / rate))
    if abs(refined_roll - pref) <= float(deadband_deg):
        return round(pref, 1), False, round(axis_len, 1)
    return round(refined_roll, 1), True, round(axis_len, 1)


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
