"""基于手眼标定数据的安全确定性抓取放置状态机（真机 / 仿真通用）。"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable

from so101 import kinematics, motion
from so101.agent.state import state
from so101.domain.grasp_calib import apply_ball_offset, load_grasp_calibration, resolve_grasp_params
from so101.domain.vision import detect_tabletop_objects, load_handeye_calibration
from so101.hardware.camera_hub import camera_hub
from so101.hardware.servo_bus import ServoBus
from so101.repositories import agent_repo, settings_repo

logger = logging.getLogger(__name__)


def _clamp_xy(x_mm: float, y_mm: float) -> tuple[float, float]:
    return (
        max(kinematics.X_MIN_MM, min(kinematics.X_MAX_MM, float(x_mm))),
        max(kinematics.Y_MIN_MM, min(kinematics.Y_MAX_MM, float(y_mm))),
    )


def execute_pick_and_place_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    place_x_mm: float,
    place_y_mm: float,
    surface_z_mm: float = 0.0,
    place_z_mm: float | None = None,
    roll_deg: float = -90.0,
    scan_ticks: dict[int, int] | None = None,
    abort_fn: Callable[[], bool] | None = None,
    on_phase: Callable[[str, dict[str, Any], dict[int, int], bool], None] | None = None,
) -> dict[str, Any]:
    """执行确定性标定抓放流程：张爪 -> 悬停 -> 垂直下探 -> 夹持验证 -> 提球越杯沿 -> 落杯 -> 退回。"""
    abort = abort_fn or (lambda: False)
    gcalib = load_grasp_calibration()
    gparams = resolve_grasp_params(surface_z_mm=surface_z_mm, grasp_calib=gcalib, override_roll_deg=roll_deg)
    comp_px, comp_py = apply_ball_offset(pick_x_mm, pick_y_mm, gcalib)
    px, py = _clamp_xy(comp_px, comp_py)
    dx, dy = _clamp_xy(place_x_mm, place_y_mm)

    hover_z = min(kinematics.Z_MAX_MM, float(gparams["hover_z_mm"]))
    grasp_z = max(kinematics.Z_FLOOR_MM, float(gparams["grasp_z_mm"]))
    roll_deg = float(gparams["roll_deg"])
    drop_z = min(
        kinematics.Z_MAX_MM,
        float(place_z_mm) if place_z_mm is not None else (surface_z_mm + 115.0),
    )
    clear_z = min(kinematics.Z_MAX_MM, max(surface_z_mm + 145.0, drop_z + 25.0))

    ticks = dict(curr_ticks)
    total_s = 0.0
    holding = False

    def move_cart(tx: float, ty: float, tz: float, pitch: float, label: str, keep_grip: bool = True) -> bool:
        nonlocal ticks, total_s
        if abort():
            return False
        sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=pitch, roll_deg=roll_deg, seed_ticks=ticks
        )
        if sol is None:
            raise RuntimeError(f"{label} 逆解不可达 ({tx:.1f}, {ty:.1f}, {tz:.1f})mm: {msg}")
        target = dict(ticks)
        target.update(sol)
        if not keep_grip:
            target[6] = kinematics.gripper_open_tick()
        mr = motion.execute_safe_trajectory(bus, ticks, target, timeout_s=5.0, keep_vertical=False, abort_fn=abort)
        ticks = dict(mr.achieved_ticks)
        total_s += mr.elapsed_s
        if on_phase:
            on_phase(label, {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1), "ik_err_mm": round(err_mm, 1)}, ticks, holding)
        return not mr.aborted

    # 1. 张开夹爪
    if abort():
        return {"ok": False, "aborted": True, "elapsed_s": total_s}
    g_open = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_open["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)
    if on_phase:
        on_phase("1. 张开夹爪准备", g_open, ticks, False)

    # 2. 移至网球正上方悬停
    if not move_cart(px, py, hover_z, 90.0, "2. 移至目标上方悬停", keep_grip=False):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 3. 垂直下降到抓取高度
    if not move_cart(px, py, grasp_z, 90.0, "3. 垂直下降对准目标", keep_grip=False):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 4. 闭合夹爪并验证夹持
    g_close = motion.execute_gripper(bus, open_gripper=False, abort_fn=abort)
    total_s += float(g_close["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)
    holding = bool(g_close.get("holding", False))
    if on_phase:
        on_phase("4. 闭合夹爪抓取", g_close, ticks, holding)

    if not holding:
        # 未抓到：安全垂直抬起，避免盲目继续
        move_cart(px, py, hover_z, 90.0, "未检测到夹持，安全抬起", keep_grip=False)
        return {
            "ok": False,
            "holding": False,
            "reason": f"闭合后未检测到夹持物体 (tick={g_close.get('gripper_tick')})，已安全抬起",
            "achieved": kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }

    # 5. 垂直提球越过杯沿
    if not move_cart(px, py, clear_z, 82.0, "5. 提球越过杯沿"):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 6. 平移至杯口正上方
    if not move_cart(dx, dy, clear_z, 82.0, "6. 平移至纸杯正上方"):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 7. 垂直降到杯口释放高度
    if not move_cart(dx, dy, drop_z, 90.0, "7. 降入杯口释放位"):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 8. 松爪落入纸杯
    g_rel = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)
    holding = False
    if on_phase:
        on_phase("8. 松爪落入纸杯", g_rel, ticks, False)

    # 9. 垂直抬起退回
    if not move_cart(dx, dy, clear_z, 82.0, "9. 垂直抬起退回", keep_grip=False):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 10. 平滑返回扫描位或安全归位
    home_target = scan_ticks if scan_ticks else kinematics.SAFE_HOME_TICKS
    _, mr_home = motion.safe_move_to_preset(bus, ticks, home_target, abort_fn=abort)
    ticks = dict(mr_home.achieved_ticks)
    total_s += mr_home.elapsed_s
    if on_phase:
        on_phase("10. 返回高位扫描位", mr_home.achieved_pose, ticks, False)

    return {
        "ok": True,
        "holding": False,
        "picked_xy": [round(px, 1), round(py, 1)],
        "placed_xy": [round(dx, 1), round(dy, 1)],
        "achieved": kinematics.fk_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def run_calibrated_pick_place_session(
    session_id: str,
    *,
    get_bus: Callable[[], ServoBus],
    get_ticks: Callable[[], dict[int, int]],
    roll_deg: float = -90.0,
) -> None:
    """后台线程：执行完整的「回扫描位 -> 腕部视觉检测 -> 标定坐标抓球入杯 -> 复核」真机闭环。"""
    final_status = "failed"
    final_summary = "未完成抓取任务"
    step_no = 0
    primary_camera = settings_repo.get("camera_device") or "/dev/video6"

    def log_step(tool: str, thought: str, args: dict[str, Any], result: dict[str, Any], ticks: dict[int, int], holding: bool, jpg: bytes | None = None) -> None:
        nonlocal step_no
        step_no += 1
        pose = kinematics.fk_ticks(ticks)
        step_obj = {
            "step": step_no,
            "tool": tool,
            "args": args,
            "thought": thought,
            "result": result,
            "xyz": {"x": pose["x_mm"], "y": pose["y_mm"], "z": pose["z_mm"]},
            "holding": holding,
            "blocked": False,
            "latency_ms": 0,
            "move_s": float(result.get("elapsed_s", 0.0)) if isinstance(result, dict) else 0.0,
        }
        imgs = {"primary": jpg} if jpg else None
        state.append_step(session_id, step_obj, imgs)
        agent_repo.append_step(
            session_id,
            step_no,
            tool,
            args,
            thought,
            result,
            pose,
            holding=holding,
            blocked=False,
            latency_ms=0,
        )

    try:
        calib = load_handeye_calibration()
        if calib is None:
            raise RuntimeError("尚未完成手眼标定，请先前往「标定」页面完成 4 点标定")
        scan_ticks_raw = calib.get("scan_ticks")
        scan_ticks = (
            {int(k): int(v) for k, v in scan_ticks_raw.items()}
            if isinstance(scan_ticks_raw, dict) and len(scan_ticks_raw) >= 5
            else None
        )
        surface_z = float(calib.get("surface_z_mm") or 0.0)
        bus = get_bus()
        curr = get_ticks()

        # 1. 回到标定扫描位
        if scan_ticks is not None:
            _, mr_scan = motion.safe_move_to_preset(bus, curr, scan_ticks, abort_fn=state.abort_event.is_set)
            curr = dict(mr_scan.achieved_ticks)
            if mr_scan.aborted:
                final_status, final_summary = "aborted", "用户急停中断"
                return
            time.sleep(0.25)

        # 2. 拍摄并检测网球与纸杯
        jpg = camera_hub.capture_fresh_jpeg(device=primary_camera, after_seq=0, timeout_s=3.5)
        det = detect_tabletop_objects(jpg, calib)
        ball = det["ball"]
        cup = det["cup"]
        log_step(
            "scan_detect",
            f"在标定扫描位完成识别：网球={'已找到' if ball.get('found') else '未找到'}，纸杯={'已找到' if cup.get('found') else '未找到'}",
            {"surface_z_mm": surface_z},
            det,
            curr,
            False,
            jpg,
        )

        if not ball.get("found") or ball.get("x_mm") is None:
            final_status = "failed"
            final_summary = "扫描位未检测到荧光黄网球，请确认网球位于标定区域内"
            return
        if not cup.get("found") or cup.get("x_mm") is None:
            final_status = "failed"
            final_summary = "扫描位未检测到酒红色纸杯，请确认纸杯位于标定区域内"
            return

        # 3. 执行确定性抓球入杯
        def on_phase(label: str, info: dict[str, Any], tks: dict[int, int], hld: bool) -> None:
            frame = None
            try:
                frame = camera_hub.capture_fresh_jpeg(device=primary_camera, after_seq=0, timeout_s=0.6)
            except Exception:
                pass
            log_step("calibrated_pick_place", label, info, info, tks, hld, frame)

        res = execute_pick_and_place_xy(
            bus,
            curr,
            pick_x_mm=float(ball["x_mm"]),
            pick_y_mm=float(ball["y_mm"]),
            place_x_mm=float(cup["x_mm"]),
            place_y_mm=float(cup["y_mm"]),
            surface_z_mm=surface_z,
            roll_deg=roll_deg,
            scan_ticks=scan_ticks,
            abort_fn=state.abort_event.is_set,
            on_phase=on_phase,
        )
        if res.get("aborted"):
            final_status, final_summary = "aborted", "用户触发急停中断"
        elif res.get("ok"):
            final_status = "success"
            final_summary = f"真机闭环完成：已将网球 ({ball['x_mm']}, {ball['y_mm']})mm 抓取并放入纸杯 ({cup['x_mm']}, {cup['y_mm']})mm"
        else:
            final_status = "failed"
            final_summary = str(res.get("reason") or "抓取失败")
    except Exception as exc:
        logger.exception("标定闭环抓取异常")
        final_status = "error"
        final_summary = str(exc)
    finally:
        state.finish(final_status, final_summary, error="" if final_status == "success" else final_summary)
        agent_repo.finish_session(session_id, final_status, final_summary, step_no)


def execute_pick_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    surface_z_mm: float = 0.0,
    roll_deg: float | None = None,
    camera_device: str | None = None,
    abort_fn: Callable[[], bool] | None = None,
    on_phase: Callable[[str, dict[str, Any], dict[int, int], bool], None] | None = None,
) -> dict[str, Any]:
    """单目标标定抓取并垂直抬起（自动应用抓球精校参数与悬停像素靶心微调）。"""
    abort = abort_fn or (lambda: False)
    gcalib = load_grasp_calibration()
    gparams = resolve_grasp_params(surface_z_mm=surface_z_mm, grasp_calib=gcalib, override_roll_deg=roll_deg)
    comp_px, comp_py = apply_ball_offset(pick_x_mm, pick_y_mm, gcalib)
    px, py = _clamp_xy(comp_px, comp_py)

    hover_z = min(kinematics.Z_MAX_MM, float(gparams["hover_z_mm"]))
    grasp_z = max(kinematics.Z_FLOOR_MM, float(gparams["grasp_z_mm"]))
    lift_z = min(kinematics.Z_MAX_MM, max(hover_z, grasp_z + 85.0))
    use_roll = float(gparams["roll_deg"])
    hover_uv = gparams.get("hover_target_uv")

    ticks = dict(curr_ticks)
    total_s = 0.0
    holding = False

    def move_cart(tx: float, ty: float, tz: float, label: str, keep_grip: bool = True) -> bool:
        nonlocal ticks, total_s
        if abort():
            return False
        sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=90.0, roll_deg=use_roll, seed_ticks=ticks
        )
        if sol is None:
            raise RuntimeError(f"{label} 逆解不可达 ({tx:.1f}, {ty:.1f}, {tz:.1f})mm: {msg}")
        target = dict(ticks)
        target.update(sol)
        if not keep_grip:
            target[6] = kinematics.gripper_open_tick()
        mr = motion.execute_safe_trajectory(bus, ticks, target, timeout_s=5.0, keep_vertical=False, abort_fn=abort)
        ticks = dict(mr.achieved_ticks)
        total_s += mr.elapsed_s
        if on_phase:
            on_phase(label, {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1), "ik_err_mm": round(err_mm, 1)}, ticks, holding)
        return not mr.aborted

    # 1. 张爪
    g_open = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_open["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 2. 飞至悬停位
    if not move_cart(px, py, hover_z, "1. 移至网球上方悬停", keep_grip=False):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 2.5 若已标定悬停像素靶心，进行最多 2 次轻柔视觉伺服微调（仅在偏差 12~120px 时微调，每步 <= 18mm）
    servo_notes: list[str] = []
    if hover_uv is not None and camera_device:
        tu, tv = hover_uv
        for it in range(2):
            if abort():
                return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}
            try:
                jpg = camera_hub.capture_fresh_jpeg(
                    device=camera_device,
                    after_seq=camera_hub.current_seq(camera_device),
                    timeout_s=1.5,
                )
                det_h = detect_tabletop_objects(jpg, None)
                b_h = det_h.get("ball") or {}
                if not b_h.get("found"):
                    break
                du = float(b_h["u"]) - tu
                dv = float(b_h["v"]) - tv
                if abs(du) < 12.0 and abs(dv) < 12.0:
                    servo_notes.append(f"iter{it+1}: 已对齐(du={du:.1f},dv={dv:.1f})")
                    break
                # 悬停高度 ~100mm 时约 0.25 mm/px，保守增益 0.22 且限幅 18mm
                step_x = max(-18.0, min(18.0, -dv * 0.22))
                step_y = max(-18.0, min(18.0, -du * 0.22))
                px, py = _clamp_xy(px + step_x, py + step_y)
                servo_notes.append(f"iter{it+1}: du={du:.1f},dv={dv:.1f}->dxy=({step_x:.1f},{step_y:.1f})")
                if not move_cart(px, py, hover_z, f"1.{it+1} 悬停像素靶心微调", keep_grip=False):
                    return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}
            except Exception as exc:
                logger.warning("悬停视觉伺服跳过: %s", exc)
                break

    # 3. 纯垂直下探到精校抓取高度
    if not move_cart(px, py, grasp_z, "2. 垂直下探至抓取高度", keep_grip=False):
        return {"ok": False, "aborted": True, "elapsed_s": round(total_s, 2)}

    # 4. 闭合夹爪并检测持物
    g_close = motion.execute_gripper(bus, open_gripper=False, abort_fn=abort)
    total_s += float(g_close["elapsed_s"])
    holding = bool(g_close.get("holding", False))
    ticks = motion.read_arm_ticks(bus, ticks)
    if on_phase:
        on_phase("3. 闭合夹爪", g_close, ticks, holding)

    # 5. 垂直抬升
    if not move_cart(px, py, lift_z, "4. 垂直抬起确认", keep_grip=True):
        return {"ok": False, "aborted": True, "holding": holding, "elapsed_s": round(total_s, 2)}

    return {
        "ok": holding,
        "holding": holding,
        "reason": "已稳稳抓起网球并抬升" if holding else "闭爪后未检测到夹持物体（holding=false）",
        "pick_xy_used_mm": [round(px, 1), round(py, 1)],
        "grasp_z_mm": round(grasp_z, 1),
        "roll_deg": round(use_roll, 1),
        "grasp_calibrated": bool(gparams["calibrated"]),
        "servo_notes": servo_notes,
        "achieved": kinematics.fk_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
