"""阻尼最小二乘逆解与关节限位。"""
from __future__ import annotations

import math
from typing import Callable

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
    estimate_jaw_opening_mm,
    fk_deg,
    fk_wrist_tf_ticks,
    jaw_opening_dir_world,
    joint_deg_to_tick,
    joint_tick_to_deg,
)
from so101.kinematics.gripper import get_tcp_tip_tf, gripper_open_tick, gripper_pct_to_tick
from so101.kinematics.transforms import STATIC_TFS, matmul

# 由 URDF 静态运动学链自动推导三维球形工作空间几何（随当前标定 TCP 长度动态更新）：
# J1 底座偏航轴心位于 (_YAW_X_MM, _YAW_Y_MM)，肩关节 J2 相对 J1 存在径向偏移 _J2_RADIAL_OFFSET_MM 与高度 _SHOULDER_Z_MM，
# J2->J3->J4->J5 连杆总展长为 _ARM_CHAIN_LEN_MM，叠加标定指尖长度即构成真实 3D 球壳物理外包络。
_YAW_X_MM = float(STATIC_TFS[0][0][3]) * 1000.0
_YAW_Y_MM = float(STATIC_TFS[0][1][3]) * 1000.0
_SHOULDER_Z_MM = (float(STATIC_TFS[0][2][3]) - float(STATIC_TFS[1][2][3])) * 1000.0
_J2_RADIAL_OFFSET_MM = math.hypot(float(STATIC_TFS[1][0][3]), float(STATIC_TFS[1][1][3])) * 1000.0
_ARM_CHAIN_LEN_MM = sum(
    math.hypot(float(tf[0][3]), float(tf[1][3]), float(tf[2][3])) * 1000.0
    for tf in STATIC_TFS[2:]
)


# 实用三维灵巧球形包络比例（0.91 对应 ~376mm 球距，覆盖桌面 pitch>=62° 的全部实用抓取空间，
# 同时严格挡住 >91% 肘部拉直奇异点与极限力矩区，具体姿态可行性由 solve_ik_flexible_pitch 结合真实限位裁决）
_DEXTROUS_SPHERICAL_REACH_RATIO = 0.91


def max_spherical_reach_mm() -> float:
    """返回以肩关节 J2 为球心的实用三维球形工作空间半径（mm，自动融合当前末端 TCP 标定长度）。"""
    tip_tf = get_tcp_tip_tf()
    tip_len_mm = math.hypot(float(tip_tf[0][3]), float(tip_tf[1][3]), float(tip_tf[2][3])) * 1000.0
    return round((_ARM_CHAIN_LEN_MM + tip_len_mm) * _DEXTROUS_SPHERICAL_REACH_RATIO, 1)


def max_horizontal_reach_mm(z_mm: float | None = None) -> float:
    """返回三维球形外包络在指定高度 z_mm（为空时取赤道最大面）处相对底座原点的最大水平可达半径（mm）。"""
    r_sphere = max_spherical_reach_mm()
    if z_mm is None:
        return round(_YAW_X_MM + _J2_RADIAL_OFFSET_MM + r_sphere, 1)
    dz = abs(float(z_mm) - _SHOULDER_Z_MM)
    if dz >= r_sphere:
        return 0.0
    return round(_YAW_X_MM + _J2_RADIAL_OFFSET_MM + math.sqrt(r_sphere * r_sphere - dz * dz), 1)


def clamp_xy_to_spherical_envelope(
    x_mm: float,
    y_mm: float,
    z_mm: float | None = None,
) -> tuple[float, float]:
    """将水平坐标 (x, y) 钳制在底座前向安全区与三维球形外包络水平截面内，不人为截断可触及的远端桌面。"""
    x = max(X_MIN_MM, float(x_mm))
    y = float(y_mm)
    r_sphere = max_spherical_reach_mm()
    if z_mm is not None:
        dz = abs(float(z_mm) - _SHOULDER_Z_MM)
        r_horiz = math.sqrt(max(0.0, r_sphere * r_sphere - dz * dz))
    else:
        r_horiz = r_sphere
    max_r_yaw = max(50.0, _J2_RADIAL_OFFSET_MM + r_horiz)
    dx = x - _YAW_X_MM
    dy = y - _YAW_Y_MM
    r_yaw = math.hypot(dx, dy)
    if r_yaw > max_r_yaw and r_yaw > 1e-6:
        scale = max_r_yaw / r_yaw
        x = max(X_MIN_MM, _YAW_X_MM + dx * scale)
        y = _YAW_Y_MM + dy * scale
    return x, y


def check_spherical_reach(
    x_mm: float,
    y_mm: float,
    z_mm: float | None = None,
    *,
    min_radius_mm: float = 75.0,
    margin_mm: float = 0.0,
) -> tuple[bool, str]:
    """校验目标是否位于 SO-101 动态三维球形工作空间外包络内（精确可达性由后续 3D 逆解最终裁决）。"""
    x = float(x_mm)
    y = float(y_mm)
    if x < X_MIN_MM - margin_mm:
        return False, f"目标 X={x:.1f}mm 过近机身底座安全下限 ({X_MIN_MM:.0f}mm)"
    r_base = math.hypot(x, y)
    if r_base < min_radius_mm - margin_mm:
        return False, f"目标距底座水平半径 {r_base:.1f}mm 小于最小安全半径 ({min_radius_mm:.0f}mm)"
    if z_mm is not None and not (Z_FLOOR_MM - margin_mm <= float(z_mm) <= Z_MAX_MM + margin_mm):
        return (
            False,
            f"目标高度 Z={float(z_mm):.1f}mm 超出安全高度限制 ([{Z_FLOOR_MM:.0f},{Z_MAX_MM:.0f}]mm)",
        )

    r_sphere = max_spherical_reach_mm()
    r_yaw = math.hypot(x - _YAW_X_MM, y - _YAW_Y_MM)
    dr_j2 = max(0.0, r_yaw - _J2_RADIAL_OFFSET_MM)
    if z_mm is not None:
        dz_j2 = float(z_mm) - _SHOULDER_Z_MM
        dist_3d = math.hypot(dr_j2, dz_j2)
        if dist_3d > r_sphere + margin_mm:
            return (
                False,
                f"目标 ({x:.1f}, {y:.1f}, {float(z_mm):.1f})mm 距肩关节三维球距 {dist_3d:.1f}mm "
                f"超出机械臂物理球形臂展上限 ({r_sphere:.1f}mm)",
            )
    else:
        if dr_j2 > r_sphere + margin_mm:
            return (
                False,
                f"目标 ({x:.1f}, {y:.1f})mm 距肩关节水平展距 {dr_j2:.1f}mm "
                f"超出机械臂物理球形最大展长 ({r_sphere:.1f}mm)",
            )
    return True, "ok"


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


_DEG2RAD = math.pi / 180.0


def _flatten_se3(m: list[list[float]]) -> tuple[float, ...]:
    return (
        float(m[0][0]), float(m[0][1]), float(m[0][2]), float(m[0][3]),
        float(m[1][0]), float(m[1][1]), float(m[1][2]), float(m[1][3]),
        float(m[2][0]), float(m[2][1]), float(m[2][2]), float(m[2][3]),
    )


def _compose_se3(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    a00, a01, a02, a03, a10, a11, a12, a13, a20, a21, a22, a23 = a
    b00, b01, b02, b03, b10, b11, b12, b13, b20, b21, b22, b23 = b
    return (
        a00 * b00 + a01 * b10 + a02 * b20,
        a00 * b01 + a01 * b11 + a02 * b21,
        a00 * b02 + a01 * b12 + a02 * b22,
        a00 * b03 + a01 * b13 + a02 * b23 + a03,
        a10 * b00 + a11 * b10 + a12 * b20,
        a10 * b01 + a11 * b11 + a12 * b21,
        a10 * b02 + a11 * b12 + a12 * b22,
        a10 * b03 + a11 * b13 + a12 * b23 + a13,
        a20 * b00 + a21 * b10 + a22 * b20,
        a20 * b01 + a21 * b11 + a22 * b21,
        a20 * b02 + a21 * b12 + a22 * b22,
        a20 * b03 + a21 * b13 + a22 * b23 + a23,
    )


def _mul_rz(a: tuple[float, ...], c: float, s: float) -> tuple[float, ...]:
    a00, a01, a02, a03, a10, a11, a12, a13, a20, a21, a22, a23 = a
    return (
        a00 * c + a01 * s, -a00 * s + a01 * c, a02, a03,
        a10 * c + a11 * s, -a10 * s + a11 * c, a12, a13,
        a20 * c + a21 * s, -a20 * s + a21 * c, a22, a23,
    )


def _compose_se3_rz(a: tuple[float, ...], b: tuple[float, ...], c: float, s: float) -> tuple[float, ...]:
    return _mul_rz(_compose_se3(a, b), c, s)


_S0 = _flatten_se3(STATIC_TFS[0])
_S1 = _flatten_se3(STATIC_TFS[1])
_S2 = _flatten_se3(STATIC_TFS[2])
_S3 = _flatten_se3(STATIC_TFS[3])
_S4 = _flatten_se3(STATIC_TFS[4])


def _fk_fast(
    q0: float, q1: float, q2: float, q3: float, end_tf: tuple[float, ...]
) -> tuple[float, float, float, float]:
    """零锁零列表分配的 4-DOF SE(3) 正解（与 fk_deg 误差 <1e-9mm）。"""
    r0 = q0 * _DEG2RAD
    r1 = q1 * _DEG2RAD
    r2 = q2 * _DEG2RAD
    r3 = q3 * _DEG2RAD
    t = _mul_rz(_S0, math.cos(r0), math.sin(r0))
    t = _compose_se3_rz(t, _S1, math.cos(r1), math.sin(r1))
    t = _compose_se3_rz(t, _S2, math.cos(r2), math.sin(r2))
    t = _compose_se3_rz(t, _S3, math.cos(r3), math.sin(r3))
    e03, e13, e23 = end_tf[3], end_tf[7], end_tf[11]
    x_mm = (t[0] * e03 + t[1] * e13 + t[2] * e23 + t[3]) * 1000.0
    y_mm = (t[4] * e03 + t[5] * e13 + t[6] * e23 + t[7]) * 1000.0
    z_mm = (t[8] * e03 + t[9] * e13 + t[10] * e23 + t[11]) * 1000.0
    r22 = t[8] * end_tf[2] + t[9] * end_tf[6] + t[10] * end_tf[10]
    if r22 > 1.0:
        r22 = 1.0
    elif r22 < -1.0:
        r22 = -1.0
    return x_mm, y_mm, z_mm, math.degrees(math.asin(-r22))


def solve_ik(
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    pitch_deg: float = 90.0,
    roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
    *,
    _tip_tf: list[list[float]] | None = None,
) -> tuple[dict[int, int] | None, float, str]:
    """解指尖 (x, y, z, pitch) 逆解（采用动态三维球形外包络粗筛，由真实 URDF 限位与逆解精度最终裁决可达性）。"""
    ok_env, env_msg = check_spherical_reach(target_x_mm, target_y_mm, target_z_mm)
    if not ok_env:
        return None, 999.0, env_msg

    r_target = math.hypot(target_x_mm, target_y_mm)
    t_pitch = max(25.0, min(105.0, float(pitch_deg)))
    signed_roll = math.remainder(float(roll_deg), 360.0)
    q5_clamped = max(JOINT_LIMITS_DEG[4][0], min(JOINT_LIMITS_DEG[4][1], signed_roll))
    # 入口仅取 1 次 TCP 变换并预合成常数末端矩阵，消除循环内 800 次加锁与嵌套列表分配
    tip_tf_flat = _flatten_se3(_tip_tf if _tip_tf is not None else get_tcp_tip_tf())
    r5 = q5_clamped * _DEG2RAD
    end_tf = _compose_se3(_mul_rz(_S4, math.cos(r5), math.sin(r5)), tip_tf_flat)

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
    inv_eps = 1.0 / eps
    lim0, lim1, lim2, lim3 = JOINT_LIMITS_DEG[0], JOINT_LIMITS_DEG[1], JOINT_LIMITS_DEG[2], JOINT_LIMITS_DEG[3]
    lims = (lim0, lim1, lim2, lim3)

    for seed_idx, seed in enumerate(seeds):
        q0 = max(lim0[0], min(lim0[1], seed[0]))
        q1 = max(lim1[0], min(lim1[1], seed[1]))
        q2 = max(lim2[0], min(lim2[1], seed[2]))
        q3 = max(lim3[0], min(lim3[1], seed[3]))
        q = [q0, q1, q2, q3]
        for _ in range(40):
            x, y, z, p = _fk_fast(q[0], q[1], q[2], q[3], end_tf)
            ex = target_x_mm - x
            ey = target_y_mm - y
            ez = target_z_mm - z
            ep = t_pitch - p
            pos_err = math.sqrt(ex * ex + ey * ey + ez * ez)
            ang_err = abs(ep)
            if pos_err < 0.25 and ang_err < 0.3:
                break

            e = (ex, ey, ez, ep * 2.0)
            J = [[0.0] * 4 for _ in range(4)]
            for j in range(4):
                orig_qj = q[j]
                q[j] = orig_qj + eps
                xp, yp, zp, pp = _fk_fast(q[0], q[1], q[2], q[3], end_tf)
                q[j] = orig_qj
                J[0][j] = (xp - x) * inv_eps
                J[1][j] = (yp - y) * inv_eps
                J[2][j] = (zp - z) * inv_eps
                J[3][j] = ((pp - p) * 2.0) * inv_eps

            # 解 (J^T J + lam I) dq = J^T e
            A = [
                [
                    J[0][r] * J[0][c] + J[1][r] * J[1][c] + J[2][r] * J[2][c] + J[3][r] * J[3][c] + (lam if r == c else 0.0)
                    for c in range(4)
                ]
                + [J[0][r] * e[0] + J[1][r] * e[1] + J[2][r] * e[2] + J[3][r] * e[3]]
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
            actual_step = 0.0
            for j in range(4):
                lo_j, hi_j = lims[j]
                nq = q[j] + dq[j] * scale
                if nq < lo_j:
                    nq = lo_j
                elif nq > hi_j:
                    nq = hi_j
                diff = abs(nq - q[j])
                if diff > actual_step:
                    actual_step = diff
                q[j] = nq
            # 已收敛或被关节限位卡住无法继续改进时早停，避免空转剩余 30+ 轮
            if actual_step < 1e-3:
                break

        x, y, z, p = _fk_fast(q[0], q[1], q[2], q[3], end_tf)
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
    tip_tf = get_tcp_tip_tf()
    worse_streak = 0
    for p in candidates:
        sol, err, msg = solve_ik(
            target_x_mm,
            target_y_mm,
            target_z_mm,
            pitch_deg=p,
            roll_deg=roll_deg,
            seed_ticks=seed_ticks,
            _tip_tf=tip_tf,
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
                worse_streak = 0
            elif best_sol is not None and best_err <= 2.5 and score > best_score + 0.5:
                worse_streak += 1
                if worse_streak >= 3:
                    break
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
    roll_deg: float = 0.0,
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

    # 退让位移上限按真实全张口自适应：两爪完全张开时定爪最多可退到 (open_span/2 - 2mm)，
    # 固定 48mm 上限会在宽物（W>=88mm）时把设定定爪净隙整段吃掉，导致定爪落到物体腹部上沿顶撞。
    # 采用 58mm 保守上限（实机全张 115mm），仍由后续 clamp_xy_to_spherical_envelope 兜底可达性。
    try:
        _open_span = float(estimate_jaw_opening_mm(gripper_open_tick()))
    except Exception:
        _open_span = 115.0
    shift_cap = max(52.0, min(68.0, _open_span * 0.60 - 2.0))
    shift_dist = max(0.0, min(shift_cap, w * 0.5 + max(0.0, float(clearance_mm)))) if w > 1.0 else 0.0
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
            # 无法求参考逆解时用 J1 + J5 几何近似（J5=0° 向下俯仰时定爪在左 +Y、动爪沿 -Y 张开）
            q1_rad = -math.atan2(cmd_y, max(10.0, cmd_x))
            ang = -q1_rad + math.radians(roll_deg - 90.0)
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

        next_x, next_y = clamp_xy_to_spherical_envelope(
            float(target_x_mm) - ex * shift_dist - tilt_x,
            float(target_y_mm) - ey * shift_dist - tilt_y,
            target_z_mm,
        )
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
    preferred_roll_deg: float = 0.0,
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


def compute_held_axis_skew_deg(
    grasp_ticks: dict[int, int],
    axis_dx_mm: float,
    axis_dy_mm: float,
) -> float:
    """计算抓取时刻长条物体水平长轴在腕部局部系中相对 +Y_w（垂直于两爪张合轴）的偏角（deg，[-90, 90]）。

    正交抓取时偏角约为 0°；即使抓取时因死区或限位略偏，也会精确记录在腕部系内的真实夹角供放置对齐使用。
    """
    norm = math.hypot(float(axis_dx_mm), float(axis_dy_mm))
    if norm < 1e-6:
        return 0.0
    ox = float(axis_dx_mm) / norm
    oy = float(axis_dy_mm) / norm
    T = fk_wrist_tf_ticks(grasp_ticks)
    # 局部 +X_w 为动爪张开方向，局部 +Y_w 为垂直两爪张合方向（理想杆轴方向）
    lx = T[0][0] * ox + T[1][0] * oy
    ly = T[0][1] * ox + T[1][1] * oy
    if math.hypot(lx, ly) < 1e-6:
        return 0.0
    skew = math.degrees(math.atan2(lx, ly))
    # 杆件 180° 对称，折叠至 [-90, 90]
    while skew > 90.0:
        skew -= 180.0
    while skew < -90.0:
        skew += 180.0
    return round(skew, 2)


def solve_aligned_place_roll_deg(
    place_x_mm: float,
    place_y_mm: float,
    place_z_mm: float,
    target_axis_dx_mm: float,
    target_axis_dy_mm: float,
    *,
    held_axis_skew_deg: float = 0.0,
    held_length_mm: float = 0.0,
    pitch_deg: float = 90.0,
    current_roll_deg: float = 0.0,
    seed_ticks: dict[int, int] | None = None,
    roll_validator: Callable[[float], float | None] | None = None,
    min_axis_len_mm: float = 20.0,
    deadband_deg: float = 10.0,
    roll_limit_deg: float = 135.0,
) -> tuple[float, bool, float, float]:
    """求解将手持长条物体长轴对齐到目标容器/槽位长轴所需的放置腕角 roll_deg。

    - 利用 `fk_wrist_tf_ticks` 直接将腕部系杆轴 `(sin(skew), cos(skew), 0)` 投影至世界系，自动补偿
      从抓取位到放置位因底座 J1 偏航转动带来的物体朝向变化。
    - 利用杆件 180° 对称性在安全范围及可选 J5 盲区校验器 (`roll_validator`) 内选取转角最小解。
    - 同时计算目标俯仰下杆端相对抓点的垂直下垂量 `shaft_tip_drop_mm = |vz| * held_length_mm / 2`，
      用于抬高容器口沿安全净空，防止远端前倾时杆尾挂沿。
    返回 `(roll_deg, rotated, target_axis_len_mm, shaft_tip_drop_mm)`。
    """
    axis_len = math.hypot(float(target_axis_dx_mm), float(target_axis_dy_mm))
    pref = max(-roll_limit_deg, min(roll_limit_deg, float(current_roll_deg)))
    if axis_len < float(min_axis_len_mm):
        return round(pref, 1), False, round(axis_len, 1), 0.0

    ref_sol, _, _ = solve_ik_flexible_pitch(
        place_x_mm,
        place_y_mm,
        place_z_mm,
        preferred_pitch_deg=pitch_deg,
        roll_deg=pref,
        seed_ticks=seed_ticks,
    )
    if ref_sol is None:
        return round(pref, 1), False, round(axis_len, 1), 0.0

    skew_rad = math.radians(float(held_axis_skew_deg))
    sx = math.sin(skew_rad)
    sy = math.cos(skew_rad)

    def _shaft_world_at_roll(r_deg: float) -> tuple[float, float, float]:
        test_ticks = dict(ref_sol)
        test_ticks[5] = joint_deg_to_tick(5, r_deg)
        T = fk_wrist_tf_ticks(test_ticks)
        vx = T[0][0] * sx + T[0][1] * sy
        vy = T[1][0] * sx + T[1][1] * sy
        vz = T[2][0] * sx + T[2][1] * sy
        return vx, vy, vz

    def _shaft_xy_angle_at_roll(r_deg: float) -> float:
        vx, vy, _ = _shaft_world_at_roll(r_deg)
        return math.atan2(vy, vx)

    def _tip_drop(r_deg: float) -> float:
        if float(held_length_mm) <= 0.0:
            return 0.0
        _, _, vz = _shaft_world_at_roll(r_deg)
        return round(abs(vz) * float(held_length_mm) * 0.5, 1)

    probe_delta = 10.0 if pref + 10.0 <= roll_limit_deg else -10.0
    ang_ref = _shaft_xy_angle_at_roll(pref)
    ang_probe = _shaft_xy_angle_at_roll(pref + probe_delta)
    d_ang_deg = math.degrees(_wrap_pi(ang_probe - ang_ref))
    rate = d_ang_deg / probe_delta
    if abs(rate) < 0.25:
        return round(pref, 1), False, round(axis_len, 1), _tip_drop(pref)

    target_ang = math.atan2(float(target_axis_dy_mm), float(target_axis_dx_mm))
    target_angles = (target_ang, _wrap_pi(target_ang + math.pi))

    raw_candidates: list[float] = []
    for t_ang in target_angles:
        delta_world_deg = math.degrees(_wrap_pi(t_ang - ang_ref))
        base_roll = pref + delta_world_deg / rate
        for shift in (-360.0, 0.0, 360.0):
            cand = base_roll + shift
            if -roll_limit_deg <= cand <= roll_limit_deg:
                # 1 步闭环微调，消除非 90° 俯仰投影畸变
                ang_now = _shaft_xy_angle_at_roll(cand)
                best_t = min(target_angles, key=lambda ta: abs(_wrap_pi(ta - ang_now)))
                err_deg = math.degrees(_wrap_pi(best_t - ang_now))
                refined = max(-roll_limit_deg, min(roll_limit_deg, cand + err_deg / rate))
                if roll_validator is not None:
                    checked = roll_validator(refined)
                    if checked is None:
                        continue
                    refined = max(-roll_limit_deg, min(roll_limit_deg, float(checked)))
                raw_candidates.append(refined)

    if not raw_candidates:
        return round(pref, 1), False, round(axis_len, 1), _tip_drop(pref)

    # 优先选择对齐误差小且 J5 转动行程最小的解
    def _rank_key(r_deg: float) -> tuple[float, float]:
        ang_now = _shaft_xy_angle_at_roll(r_deg)
        align_err = min(abs(math.degrees(_wrap_pi(ta - ang_now))) for ta in target_angles)
        return (round(align_err, 1), abs(r_deg - pref))

    best_roll = min(raw_candidates, key=_rank_key)
    # 1 步全逆解闭环微调：消除大角度旋腕后因 TCP 偏心导致 J1 微调带来的 ~2~3° 世界系偏角
    sol_best, _, _ = solve_ik_flexible_pitch(
        place_x_mm,
        place_y_mm,
        place_z_mm,
        preferred_pitch_deg=pitch_deg,
        roll_deg=best_roll,
        seed_ticks=ref_sol,
    )
    if sol_best is not None:
        T_b = fk_wrist_tf_ticks(sol_best)
        b_vx = T_b[0][0] * sx + T_b[0][1] * sy
        b_vy = T_b[1][0] * sx + T_b[1][1] * sy
        b_ang = math.atan2(b_vy, b_vx)
        b_target = min(target_angles, key=lambda ta: abs(_wrap_pi(ta - b_ang)))
        b_err = math.degrees(_wrap_pi(b_target - b_ang))
        if abs(b_err) > 0.3:
            cand2 = max(-roll_limit_deg, min(roll_limit_deg, best_roll + b_err / rate))
            if roll_validator is not None:
                checked2 = roll_validator(cand2)
                if checked2 is not None:
                    best_roll = max(-roll_limit_deg, min(roll_limit_deg, float(checked2)))
            else:
                best_roll = cand2

    if abs(best_roll - pref) <= float(deadband_deg):
        return round(pref, 1), False, round(axis_len, 1), _tip_drop(pref)
    sol_final, _, _ = solve_ik_flexible_pitch(
        place_x_mm,
        place_y_mm,
        place_z_mm,
        preferred_pitch_deg=pitch_deg,
        roll_deg=best_roll,
        seed_ticks=ref_sol,
    )
    if sol_final is not None and float(held_length_mm) > 0.0:
        T_f = fk_wrist_tf_ticks(sol_final)
        f_vz = T_f[2][0] * sx + T_f[2][1] * sy
        final_drop = round(abs(f_vz) * float(held_length_mm) * 0.5, 1)
    else:
        final_drop = _tip_drop(best_roll)
    return round(best_roll, 1), True, round(axis_len, 1), final_drop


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
    # 径向微调，避开边界奇异（上限随当前高度的三维球面水平截面自适应）
    max_r_try = max(285.0, max_horizontal_reach_mm(new_z) - 20.0)
    step_order = (15.0, -15.0, 30.0, -30.0, 45.0, -45.0) if r_now < 185.0 else (-15.0, 15.0, -30.0, 30.0, -45.0, 45.0)
    for dr in step_order:
        r_try = max(105.0, min(max_r_try, r_now + dr))
        sol, err, msg = solve_ik_flexible_pitch(
            ux * r_try, uy * r_try, new_z, preferred_pitch_deg, roll_deg, seed_ticks
        )
        if sol is not None:
            return sol, err, msg
    return None, err, msg
