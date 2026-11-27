"""通用手眼标定抓取与放置运动原语（物体无关，自动适配桌面平面坡度、物体高度与末端标定）。"""
from __future__ import annotations

import logging
import math
from typing import Any, Callable

from so101 import kinematics, motion
from so101.domain.handeye import eval_table_z
from so101.hardware.servo_bus import ServoBus

logger = logging.getLogger(__name__)


def _clamp_xy(x_mm: float, y_mm: float) -> tuple[float, float]:
    return (
        max(kinematics.X_MIN_MM, min(kinematics.X_MAX_MM, float(x_mm))),
        max(kinematics.Y_MIN_MM, min(kinematics.Y_MAX_MM, float(y_mm))),
    )


def _compute_grasp_z(local_surface_z: float, object_height_mm: float) -> float:
    """根据局部桌面高度与物体估算高度计算安全抓取深度（落于物体下半部/腰部且不猛撞桌面）。"""
    h = max(4.0, min(140.0, float(object_height_mm)))
    # 扁平物体（如 10~18mm 电池/橡皮）抓在桌面以上 5~8mm；较高物体抓在中下部 42% 高度，最高不超过 +45mm
    offset = max(5.0, min(45.0, h * 0.42))
    return max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, round(local_surface_z + offset, 1)))


def _move_cart_step(
    bus: ServoBus,
    ticks: dict[int, int],
    *,
    tx: float,
    ty: float,
    tz: float,
    pitch_deg: float,
    roll_deg: float,
    keep_grip: bool,
    abort: Callable[[], bool],
    timeout_s: float = 5.0,
) -> tuple[dict[int, int], float, bool, bool, float]:
    """执行单段逆解安全移动，返回 (achieved_ticks, elapsed_s, aborted, blocked, ik_err_mm)。"""
    if abort():
        return ticks, 0.0, True, False, 0.0
    sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=ticks
    )
    if sol is None:
        raise RuntimeError(f"目标 ({tx:.1f}, {ty:.1f}, {tz:.1f})mm 逆解不可达: {msg}")
    target = dict(ticks)
    target.update(sol)
    if not keep_grip:
        target[6] = kinematics.gripper_open_tick()
    mr = motion.execute_safe_trajectory(bus, ticks, target, timeout_s=timeout_s, keep_vertical=False, abort_fn=abort)
    return dict(mr.achieved_ticks), mr.elapsed_s, mr.aborted, mr.blocked, round(err_mm, 1)


def execute_hover_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    target_x_mm: float,
    target_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    hover_clearance_mm: float = 95.0,
    object_width_mm: float = 25.0,
    roll_deg: float = -90.0,
    open_gripper: bool = True,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """安全抬升并垂直悬停于目标 (x, y) 正上方（自动按 SO-101 单动爪结构补偿定爪退让偏置）。"""
    abort = abort_fn or (lambda: False)
    obj_x, obj_y = _clamp_xy(target_x_mm, target_y_mm)
    local_z = eval_table_z(table_plane, obj_x, obj_y, surface_z_mm)
    clearance = max(45.0, min(170.0, float(hover_clearance_mm)))
    hover_z = min(kinematics.Z_MAX_MM, local_z + clearance)

    # SO-101 单动爪补偿：让“张开后的两爪开口中心”对准物体中心，定爪向反方向退让 W/2 + 4mm
    tx, ty, jaw_shift = kinematics.compensate_single_jaw_xy(
        obj_x,
        obj_y,
        hover_z,
        object_width_mm=object_width_mm,
        pitch_deg=90.0,
        roll_deg=roll_deg,
        seed_ticks=curr_ticks,
        clearance_mm=4.0,
    )

    ticks = dict(curr_ticks)
    curr_pose = kinematics.fk_ticks(ticks)
    total_s = 0.0
    blocked = False

    if open_gripper:
        g_open = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
        total_s += float(g_open["elapsed_s"])
        ticks = motion.read_arm_ticks(bus, ticks)
        curr_pose = kinematics.fk_ticks(ticks)

    # 若当前高度低于悬停净空且水平位移较大，先垂直抬升避免横扫桌面物体
    xy_dist = math.hypot(tx - curr_pose["x_mm"], ty - curr_pose["y_mm"])
    if xy_dist > 20.0 and curr_pose["z_mm"] < hover_z - 12.0:
        ticks, dt, aborted, blk, _ = _move_cart_step(
            bus, ticks,
            tx=curr_pose["x_mm"], ty=curr_pose["y_mm"], tz=hover_z,
            pitch_deg=90.0, roll_deg=roll_deg, keep_grip=not open_gripper, abort=abort, timeout_s=4.0,
        )
        total_s += dt
        blocked = blocked or blk
        if aborted:
            return {"ok": False, "aborted": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    ticks, dt, aborted, blk, ik_err = _move_cart_step(
        bus, ticks,
        tx=tx, ty=ty, tz=hover_z,
        pitch_deg=90.0, roll_deg=roll_deg, keep_grip=not open_gripper, abort=abort, timeout_s=5.0,
    )
    total_s += dt
    blocked = blocked or blk
    achieved = kinematics.fk_ticks(ticks)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "ik_error_mm": ik_err,
        "object_center_xy_mm": [round(obj_x, 1), round(obj_y, 1)],
        "target_xy_mm": [round(tx, 1), round(ty, 1)],
        "jaw_shift_mm": [jaw_shift[0], jaw_shift[1]],
        "object_width_mm": round(float(object_width_mm), 1),
        "local_table_z_mm": round(local_z, 1),
        "hover_z_mm": round(hover_z, 1),
        "achieved": achieved,
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_descend_and_pick(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    roll_deg: float | None = None,
    lift_clearance_mm: float = 95.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """保持当前悬停 (x, y) 不变：张爪 → 纯垂直下探到物体抓高 → 闭爪检测持物 → 垂直抬升。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])
    curr_pitch = float(curr_pose.get("pitch_deg", 90.0))
    # 保持下探与悬停俯仰平滑衔接（常规区保持 90°；外沿悬停倾角较大时温和过渡，避免 J2/J3/J4 大幅甩动撞桌或顶限位）
    descent_pitch = max(78.0, min(90.0, curr_pitch + 6.0))
    lift_pitch = max(72.0, min(descent_pitch, curr_pitch))
    local_z = eval_table_z(table_plane, px, py, surface_z_mm)
    grasp_z = _compute_grasp_z(local_z, object_height_mm)
    lift_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + lift_clearance_mm, grasp_z + 75.0))

    total_s = 0.0
    blocked = False

    # 1. 确保全张开再下探
    g_open = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_open["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 2. 纯垂直下探到抓取深度
    ticks, dt, aborted, blk, _ = _move_cart_step(
        bus, ticks,
        tx=px, ty=py, tz=grasp_z,
        pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=False, abort=abort, timeout_s=4.5,
    )
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 3. 闭爪并基于末端标定阈值检测是否真实夹住物体
    g_close = motion.execute_gripper(bus, open_gripper=False, abort_fn=abort)
    total_s += float(g_close["elapsed_s"])
    if g_close.get("aborted") or abort():
        return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
    holding = bool(g_close.get("holding", False))
    ticks = motion.read_arm_ticks(bus, ticks)

    # 4. 垂直抬升（若未抓到也安全抬回悬停高度，防止低空拖碰）
    ticks, dt, aborted, blk, _ = _move_cart_step(
        bus, ticks,
        tx=px, ty=py, tz=lift_z,
        pitch_deg=lift_pitch, roll_deg=use_roll, keep_grip=holding, abort=abort, timeout_s=4.5,
    )
    total_s += dt
    blocked = blocked or blk
    achieved = kinematics.fk_ticks(ticks)
    return {
        "ok": holding and not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "holding": holding,
        "gripper_tick": g_close.get("gripper_tick"),
        "gripper_pct": g_close.get("gripper_pct"),
        "grasp_z_mm": grasp_z,
        "local_table_z_mm": round(local_z, 1),
        "reason": "已稳稳夹起物体并垂直抬升" if holding else "闭爪后未检测到夹持物体（holding=false），已安全抬回悬停位",
        "achieved": achieved,
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_pick_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    object_width_mm: float = 25.0,
    roll_deg: float = -90.0,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用一步抓取：按单动爪偏置张爪悬停 → 垂直下探 → 夹持验证 → 垂直抬起。"""
    hover_res = execute_hover_xy(
        bus, curr_ticks,
        target_x_mm=pick_x_mm,
        target_y_mm=pick_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        hover_clearance_mm=max(90.0, float(object_height_mm) + 45.0),
        object_width_mm=object_width_mm,
        roll_deg=roll_deg,
        open_gripper=True,
        abort_fn=abort_fn,
    )
    total_s = float(hover_res.get("elapsed_s", 0.0))
    if not hover_res.get("ok"):
        return {**hover_res, "holding": False}

    ticks = motion.read_arm_ticks(bus, curr_ticks)
    pick_res = execute_descend_and_pick(
        bus, ticks,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        object_height_mm=object_height_mm,
        roll_deg=roll_deg,
        abort_fn=abort_fn,
    )
    pick_res["elapsed_s"] = round(total_s + float(pick_res.get("elapsed_s", 0.0)), 2)
    pick_res["pick_xy_used_mm"] = hover_res.get("target_xy_mm")
    pick_res["jaw_shift_mm"] = hover_res.get("jaw_shift_mm")
    return pick_res


def execute_place_here(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    place_height_mm: float = 28.0,
    roll_deg: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """就地轻放：保持当前水平位置 (x, y)，持物稳稳垂直下降到桌面附近 → 轻柔松爪 → 垂直抬升脱离。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    local_z = eval_table_z(table_plane, px, py, surface_z_mm)
    rel_h = max(8.0, min(140.0, float(place_height_mm)))
    drop_z = min(kinematics.Z_MAX_MM, local_z + rel_h)
    retreat_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 100.0, drop_z + 65.0))

    total_s = 0.0
    blocked = False

    # 1. 持物垂直慢降到贴近桌面高度（全程保持夹紧不提前张爪）
    ticks, dt, aborted, blk, _ = _move_cart_step(
        bus, ticks,
        tx=px, ty=py, tz=drop_z,
        pitch_deg=90.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=5.0,
    )
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 2. 落稳后松开夹爪
    g_rel = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 3. 纯垂直抬起离开物体，避免碰倒或碰滚（已释放后的退回微阻不视为放置失败）
    ticks, dt, aborted, _, _ = _move_cart_step(
        bus, ticks,
        tx=px, ty=py, tz=retreat_z,
        pitch_deg=85.0, roll_deg=use_roll, keep_grip=False, abort=abort, timeout_s=4.5,
    )
    total_s += dt
    achieved = kinematics.fk_ticks(ticks)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "placed": not aborted,
        "holding": False,
        "placed_xy_mm": [round(px, 1), round(py, 1)],
        "local_table_z_mm": round(local_z, 1),
        "drop_z_mm": round(drop_z, 1),
        "achieved": achieved,
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_place_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    place_x_mm: float,
    place_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    place_height_mm: float = 35.0,
    held_width_mm: float | None = None,
    roll_deg: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用放置：自动按持物宽度补偿单动爪偏置，让被夹物体中心正对目的地释放。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = kinematics.fk_ticks(ticks)
    dst_x, dst_y = _clamp_xy(place_x_mm, place_y_mm)
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    local_z = eval_table_z(table_plane, dst_x, dst_y, surface_z_mm)
    rel_h = max(8.0, min(175.0, float(place_height_mm)))
    drop_z = min(kinematics.Z_MAX_MM, local_z + rel_h)
    clear_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 115.0, drop_z + 30.0))

    # 若未显式传入持物宽度，直接由当前 6 号夹爪舵机实时张开刻度估算被夹物体宽度
    eff_held_w = (
        float(held_width_mm)
        if held_width_mm is not None
        else kinematics.estimate_jaw_opening_mm(ticks.get(6, kinematics.gripper_close_tick()))
    )
    dx, dy, place_shift = kinematics.compensate_single_jaw_xy(
        dst_x,
        dst_y,
        drop_z,
        object_width_mm=eff_held_w,
        pitch_deg=90.0,
        roll_deg=use_roll,
        seed_ticks=ticks,
        clearance_mm=0.0,
    )

    total_s = 0.0
    blocked = False

    # 1. 若当前偏低，先垂直抬起越过杯沿/障碍
    if curr_pose["z_mm"] < clear_z - 10.0:
        ticks, dt, aborted, blk, _ = _move_cart_step(
            bus, ticks,
            tx=curr_pose["x_mm"], ty=curr_pose["y_mm"], tz=clear_z,
            pitch_deg=82.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=4.5,
        )
        total_s += dt
        blocked = blocked or blk
        if aborted:
            return {"ok": False, "aborted": True, "placed": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 2. 高位平移至目的地正上方
    ticks, dt, aborted, blk, _ = _move_cart_step(
        bus, ticks,
        tx=dx, ty=dy, tz=clear_z,
        pitch_deg=82.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=5.0,
    )
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 3. 垂直降到释放高度
    ticks, dt, aborted, blk, _ = _move_cart_step(
        bus, ticks,
        tx=dx, ty=dy, tz=drop_z,
        pitch_deg=90.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=4.5,
    )
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 4. 松爪释放
    g_rel = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 5. 垂直抬升退出，避免碰倒杯子/物体（已释放后的退回微阻不视为放置失败）
    ticks, dt, aborted, _, _ = _move_cart_step(
        bus, ticks,
        tx=dx, ty=dy, tz=clear_z,
        pitch_deg=82.0, roll_deg=use_roll, keep_grip=False, abort=abort, timeout_s=4.5,
    )
    total_s += dt
    achieved = kinematics.fk_ticks(ticks)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "placed": not aborted,
        "holding": False,
        "destination_xy_mm": [round(dst_x, 1), round(dst_y, 1)],
        "placed_xy_mm": [round(dx, 1), round(dy, 1)],
        "jaw_shift_mm": [place_shift[0], place_shift[1]],
        "drop_z_mm": round(drop_z, 1),
        "achieved": achieved,
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_pick_and_place_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    place_x_mm: float,
    place_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    object_width_mm: float = 25.0,
    place_height_mm: float = 35.0,
    place_z_mm: float | None = None,
    roll_deg: float = -90.0,
    scan_ticks: dict[int, int] | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用确定性抓放流程：单动爪居中抓起 → 持物验证 → 居中放置释放 → 退回扫描位。"""
    abort = abort_fn or (lambda: False)
    pick_res = execute_pick_xy(
        bus, curr_ticks,
        pick_x_mm=pick_x_mm,
        pick_y_mm=pick_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        object_height_mm=object_height_mm,
        object_width_mm=object_width_mm,
        roll_deg=roll_deg,
        abort_fn=abort,
    )
    total_s = float(pick_res.get("elapsed_s", 0.0))
    if pick_res.get("aborted") or not pick_res.get("holding"):
        return {**pick_res, "placed": False}

    ticks = motion.read_arm_ticks(bus, curr_ticks)
    local_place_z = eval_table_z(table_plane, place_x_mm, place_y_mm, surface_z_mm)
    eff_place_h = (
        float(place_z_mm) - local_place_z
        if place_z_mm is not None
        else float(place_height_mm)
    )
    place_res = execute_place_xy(
        bus, ticks,
        place_x_mm=place_x_mm,
        place_y_mm=place_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        place_height_mm=eff_place_h,
        held_width_mm=object_width_mm,
        roll_deg=roll_deg,
        abort_fn=abort,
    )
    total_s += float(place_res.get("elapsed_s", 0.0))
    if place_res.get("aborted"):
        return {**place_res, "elapsed_s": round(total_s, 2)}

    ticks = motion.read_arm_ticks(bus, ticks)
    if scan_ticks:
        _, mr_home = motion.safe_move_to_preset(bus, ticks, scan_ticks, abort_fn=abort)
        ticks = dict(mr_home.achieved_ticks)
        total_s += mr_home.elapsed_s

    return {
        "ok": True,
        "holding": False,
        "placed": True,
        "picked_xy": pick_res.get("pick_xy_used_mm"),
        "placed_xy": place_res.get("placed_xy_mm"),
        "achieved": kinematics.fk_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
