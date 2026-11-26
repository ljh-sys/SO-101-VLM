"""闭环执行器。"""
from __future__ import annotations

import base64
import json
import logging
import math
import time
from typing import Any, Callable

from so101 import kinematics
from so101.agent.harness import HarnessMetrics, LoopGuard, validate_tool_call
from so101.agent.prompts import build_system_prompt, format_step_history, prune_message_images
from so101.agent.sim import DryRunArm
from so101.agent.state import state
from so101.agent.tools import AGENT_TOOLS
from so101.agent.verifier import verify_done
from so101.domain.agent import AgentRunSpec
from so101.domain.pose import MotionResult
from so101.hardware.camera_hub import camera_hub
from so101.domain.vision import detect_tabletop_objects, load_handeye_calibration
from so101.hardware.mujoco_sim import mujoco_sim
from so101.motion.calibrated_pick import execute_pick_and_place_xy, execute_pick_xy
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import call_llm_step
from so101.motion import (
    execute_gripper,
    execute_safe_trajectory,
    read_arm_ticks,
    safe_move_to_preset,
)
from so101.repositories import agent_repo, settings_repo

logger = logging.getLogger(__name__)


def _placeholder_jpeg() -> bytes:
    return (
        b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00H\x00H\x00\x00\xff\xdb"
        b"\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n\x0c\x14\r\x0c"
        b"\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d\x1a\x1c\x1c $.' \",#\x1c\x1c"
        b"(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00"
        b"\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00\x00\x00\x00\x00\x00"
        b"\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08\t\n\x0b\xff\xda\x00\x08\x01\x01\x00\x00"
        b"?\x00\xbf\x00\xff\xd9"
    )


def capture_fresh_frame(
    device: str | None = None,
    after_seq: int = 0,
    timeout_s: float = 3.0,
    allow_placeholder: bool = False,
) -> bytes:
    """取一帧新图像（仿真试跑优先使用 MuJoCo 腕部仿真相机）。"""
    if allow_placeholder and mujoco_sim.available:
        try:
            return mujoco_sim.get_jpeg(camera="wrist", timeout_s=timeout_s)
        except Exception as sim_exc:
            logger.warning("MuJoCo 腕部相机取帧失败 (%s)，回退真实相机或占位图", sim_exc)
    try:
        return camera_hub.capture_fresh_jpeg(device=device, after_seq=after_seq, timeout_s=timeout_s)
    except Exception as exc:
        if allow_placeholder:
            logger.warning("Dry-Run 模式下相机不可用 (%s)，使用占位图", exc)
            return _placeholder_jpeg()
        raise RuntimeError(f"相机采集失败，已安全中止（避免盲目动作）: {exc}") from exc


def run_closed_loop(
    session_id: str,
    spec: AgentRunSpec,
    cfg: dict[str, str],
    *,
    get_bus: Callable[[], ServoBus],
    get_ticks: Callable[[], dict[int, int]],
    append_step: Callable[[str, dict[str, Any], dict[str, bytes] | None], None],
) -> None:
    cruise_z = kinematics.DEFAULT_CRUISE_Z
    grasp_z = kinematics.DEFAULT_GRASP_Z

    def _rotation(key: str) -> int:
        try:
            return int(settings_repo.get(key) or 0)
        except ValueError:
            return 0

    primary_rotation = _rotation("camera_rotation")
    secondary_rotation = _rotation("camera2_rotation")
    primary_camera = settings_repo.get("camera_device") or "/dev/video0"
    secondary_camera = ""
    dry_arm: DryRunArm | None = None
    bus: ServoBus | None = None
    final_status = "failed"
    final_summary = "未完成任务"

    try:
        if spec.dry_run:
            try:
                init_ticks = get_ticks()
            except Exception as exc:
                logger.warning("Dry-Run 初始化位置读取失败，使用安全归位: %s", exc)
                init_ticks = dict(kinematics.SAFE_HOME_TICKS)
            dry_arm = DryRunArm(init_ticks)
        else:
            bus = get_bus()
            init_ticks = get_ticks()
        handeye_calib = load_handeye_calibration()
        surface_z_mm: float | None = None
        loop_guard = LoopGuard()
        metrics = HarnessMetrics()
        scan_ticks_map: dict[int, int] | None = None
        if handeye_calib is not None:
            if handeye_calib.get("surface_z_mm") is not None:
                surface_z_mm = float(handeye_calib["surface_z_mm"])
                grasp_z = surface_z_mm + 20.0
                cruise_z = min(kinematics.Z_MAX_MM, max(cruise_z, surface_z_mm + 95.0))
            raw_st = handeye_calib.get("scan_ticks")
            if isinstance(raw_st, dict) and len(raw_st) >= 5:
                scan_ticks_map = {int(k): int(v) for k, v in raw_st.items()}
                if bus is not None:
                    _, mr_scan = safe_move_to_preset(bus, init_ticks, scan_ticks_map, abort_fn=state.abort_event.is_set)
                    init_ticks = dict(mr_scan.achieved_ticks)

        def read_ticks_now() -> dict[int, int]:
            if dry_arm is not None:
                return dry_arm.snapshot_ticks()
            assert bus is not None
            return read_arm_ticks(bus, init_ticks)

        close_commanded = False
        last_holding = False
        ever_held = False
        placed_ok = False
        last_blocked = False

        def execute_tool(
            tool_name: str, args: dict[str, Any], curr_ticks: dict[int, int]
        ) -> tuple[dict[str, Any], float, bool, bool, bool]:
            """执行单个工具调用（先经 Harness 参数与安全护栏校验）。"""
            nonlocal close_commanded, last_holding, ever_held, placed_ok, last_blocked
            curr_pose = kinematics.fk_ticks(curr_ticks)
            val = validate_tool_call(tool_name, args, surface_z_mm=surface_z_mm)
            if not val.ok:
                metrics.guardrail_blocks += 1
                return {
                    "ok": False,
                    "guardrail_blocked": True,
                    "error": val.error,
                    "achieved": curr_pose,
                }, 0.0, False, False, last_holding
            args = val.sanitized_args
            if tool_name == "done":
                ok = bool(args.get("success", False))
                summary = str(args.get("summary") or ("任务已完成" if ok else "任务停止"))
                if not ok:
                    return {
                        "ok": True,
                        "done": True,
                        "success": False,
                        "verify_ok": True,
                        "summary": summary,
                    }, 0.0, True, False, last_holding
                pose_now = kinematics.fk_ticks(read_ticks_now())
                check = verify_done(
                    success=True,
                    instruction=spec.instruction,
                    blocked=last_blocked,
                    aborted=state.abort_event.is_set(),
                    close_commanded=close_commanded,
                    last_holding=last_holding,
                    ever_held=ever_held,
                    z_mm=pose_now["z_mm"],
                    grasp_z=grasp_z,
                    placed_ok=placed_ok,
                )
                if not check.ok:
                    return {
                        "ok": True,
                        "done": False,
                        "success": False,
                        "verify_ok": False,
                        "reason": check.reason,
                        "evidence": check.evidence,
                        "summary": check.reason,
                    }, 0.0, False, False, last_holding
                return {
                    "ok": True,
                    "done": True,
                    "success": True,
                    "verify_ok": True,
                    "reason": check.reason,
                    "evidence": check.evidence,
                    "summary": summary,
                }, 0.0, True, True, last_holding

            if tool_name == "scan_tabletop":
                move_s = 0.0
                if scan_ticks_map is not None:
                    if dry_arm is not None:
                        mr_sc = dry_arm.move_to_ticks(scan_ticks_map)
                        move_s = mr_sc.elapsed_s
                    elif bus is not None:
                        _, mr_sc = safe_move_to_preset(
                            bus, curr_ticks, scan_ticks_map, abort_fn=state.abort_event.is_set
                        )
                        move_s = mr_sc.elapsed_s
                new_ticks = read_ticks_now()
                det_out: dict[str, Any] = {"calibrated": handeye_calib is not None}
                if handeye_calib is not None:
                    try:
                        scan_jpg = capture_fresh_frame(
                            device=primary_camera,
                            after_seq=camera_hub.current_seq(primary_camera),
                            timeout_s=2.5,
                            allow_placeholder=spec.dry_run,
                        )
                        det_out.update(detect_tabletop_objects(scan_jpg, handeye_calib))
                    except Exception as exc:
                        det_out["error"] = f"扫描检测失败: {exc}"
                else:
                    det_out["error"] = "尚未完成手眼标定，无法将像素映射为机械臂坐标"
                return {
                    "ok": "error" not in det_out,
                    "achieved": kinematics.fk_ticks(new_ticks),
                    "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
                    **det_out,
                }, round(move_s, 2), False, False, last_holding

            if tool_name == "pick_xy":
                surface_z_val = float(surface_z_mm) if surface_z_mm is not None else 0.0
                if dry_arm is not None:
                    ever_held = True
                    close_commanded = True
                    last_holding = True
                    last_blocked = False
                    new_ticks = read_ticks_now()
                    return {
                        "ok": True,
                        "dry_run": True,
                        "holding": True,
                        "pick_xy_used_mm": [args["pick_x_mm"], args["pick_y_mm"]],
                        "achieved": kinematics.fk_ticks(new_ticks),
                        "elapsed_s": 0.9,
                    }, 0.9, False, False, True
                if bus is None:
                    return {"ok": False, "error": "pick_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, last_holding
                res_p = execute_pick_xy(
                    bus,
                    curr_ticks,
                    pick_x_mm=float(args["pick_x_mm"]),
                    pick_y_mm=float(args["pick_y_mm"]),
                    surface_z_mm=surface_z_val,
                    roll_deg=float(args["roll_deg"]) if args.get("roll_deg") is not None else None,
                    camera_device=primary_camera,
                    abort_fn=state.abort_event.is_set,
                )
                close_commanded = True
                last_holding = bool(res_p.get("holding", False))
                ever_held = ever_held or last_holding
                last_blocked = bool(res_p.get("blocked", False))
                return res_p, float(res_p.get("elapsed_s", 0.0)), False, False, last_holding

            if tool_name == "pick_and_place_xy":
                surface_z_val = float(surface_z_mm) if surface_z_mm is not None else 0.0
                if dry_arm is not None:
                    # Dry-Run 仿真闭环：模拟完整抓放并返回扫描位
                    if scan_ticks_map is not None:
                        dry_arm.move_to_ticks(scan_ticks_map)
                    ever_held = True
                    placed_ok = True
                    close_commanded = False
                    last_holding = False
                    last_blocked = False
                    new_ticks = read_ticks_now()
                    return {
                        "ok": True,
                        "dry_run": True,
                        "holding": False,
                        "placed": True,
                        "pick_xy_mm": [args["pick_x_mm"], args["pick_y_mm"]],
                        "place_xy_mm": [args["place_x_mm"], args["place_y_mm"]],
                        "achieved": kinematics.fk_ticks(new_ticks),
                        "elapsed_s": 1.2,
                    }, 1.2, False, False, False
                if bus is None:
                    return {"ok": False, "error": "pick_and_place_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, last_holding
                res_pp = execute_pick_and_place_xy(
                    bus,
                    curr_ticks,
                    pick_x_mm=float(args["pick_x_mm"]),
                    pick_y_mm=float(args["pick_y_mm"]),
                    place_x_mm=float(args["place_x_mm"]),
                    place_y_mm=float(args["place_y_mm"]),
                    surface_z_mm=surface_z_val,
                    place_z_mm=float(args["place_z_mm"]) if args.get("place_z_mm") is not None else None,
                    roll_deg=float(args.get("roll_deg", -90.0)),
                    scan_ticks=scan_ticks_map,
                    abort_fn=state.abort_event.is_set,
                )
                last_blocked = bool(res_pp.get("blocked", False))
                if res_pp.get("ok"):
                    ever_held = True
                    placed_ok = True
                    close_commanded = False
                    last_holding = False
                else:
                    close_commanded = True
                    last_holding = False
                return res_pp, float(res_pp.get("elapsed_s", 0.0)), False, False, False

            if tool_name == "open_gripper":
                close_commanded = False
                last_holding = False
                last_blocked = False
                res = (
                    dry_arm.gripper(True)
                    if dry_arm is not None
                    else execute_gripper(bus, open_gripper=True, abort_fn=state.abort_event.is_set)  # type: ignore[arg-type]
                )
                new_ticks = read_ticks_now()
                return {
                    "achieved": kinematics.fk_ticks(new_ticks),
                    "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
                    **res,
                }, float(res["elapsed_s"]), False, False, False

            if tool_name == "close_gripper":
                close_commanded = True
                last_blocked = False
                res = (
                    dry_arm.gripper(False)
                    if dry_arm is not None
                    else execute_gripper(bus, open_gripper=False, abort_fn=state.abort_event.is_set)  # type: ignore[arg-type]
                )
                last_holding = bool(res["holding"])
                ever_held = ever_held or last_holding
                new_ticks = read_ticks_now()
                return {
                    "achieved": kinematics.fk_ticks(new_ticks),
                    "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
                    **res,
                }, float(res["elapsed_s"]), False, False, bool(res["holding"])

            if tool_name == "park_out_of_view":
                if dry_arm is not None:
                    mr = dry_arm.move_to_ticks(kinematics.PARK_OUT_OF_VIEW_TICKS)
                else:
                    assert bus is not None
                    _, mr = safe_move_to_preset(
                        bus, curr_ticks, kinematics.PARK_OUT_OF_VIEW_TICKS, abort_fn=state.abort_event.is_set
                    )
                last_blocked = bool(mr.blocked)
                return {
                    "parked": True,
                    "blocked": mr.blocked,
                    "aborted": mr.aborted,
                    "achieved": mr.achieved_pose,
                    "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
                }, mr.elapsed_s, False, False, last_holding

            safe_clear_z = min(kinematics.Z_MAX_MM, max(cruise_z, grasp_z + 48.0))

            def run_ticks(src_ticks: dict[int, int], dst_ticks: dict[int, int]) -> MotionResult:
                if dry_arm is not None:
                    return dry_arm.move_to_ticks(dst_ticks)
                assert bus is not None
                return execute_safe_trajectory(
                    bus,
                    src_ticks,
                    dst_ticks,
                    timeout_s=4.5,
                    keep_vertical=False,
                    abort_fn=state.abort_event.is_set,
                )

            target_xyz_meta: dict[str, float] | None = None
            ik_err = 0.0
            safety_note = ""
            total_elapsed = 0.0

            if tool_name == "move_joints":
                joint_map = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll"}
                updates = {sid: float(args[k]) for sid, k in joint_map.items() if args.get(k) is not None}
                grip_pct = float(args["gripper_pct"]) if args.get("gripper_pct") is not None else None
                if not updates and grip_pct is None:
                    return {"error": "move_joints 至少需指定一个关节角度或 gripper_pct", "achieved": curr_pose}, 0.0, False, False, False
                target_ticks = kinematics.clamp_joint_targets(updates, grip_pct, curr_ticks)
                if grip_pct is not None:
                    close_commanded = grip_pct < 60.0
                mr = run_ticks(curr_ticks, target_ticks)
                total_elapsed = mr.elapsed_s
            else:
                # 计算 move_to / move_relative 的目标坐标
                if tool_name == "move_to":
                    tx = float(args.get("x_mm", curr_pose["x_mm"]))
                    ty = float(args.get("y_mm", curr_pose["y_mm"]))
                    tz = float(args.get("z_mm", curr_pose["z_mm"]))
                    pitch = float(args.get("pitch_deg", 90.0))
                    roll = float(args.get("roll_deg", 0.0))
                elif tool_name == "move_relative":
                    direction = str(args.get("direction", "")).strip().lower()
                    dist = max(5.0, min(120.0, float(args.get("distance_mm", 20.0))))
                    tx, ty = curr_pose["x_mm"], curr_pose["y_mm"]
                    tz = max(kinematics.Z_FLOOR_MM, curr_pose["z_mm"])
                    pitch = 90.0 if curr_pose["pitch_deg"] > 65.0 else curr_pose["pitch_deg"]
                    roll = curr_pose["roll_deg"]
                    if direction in ("forward", "向前"):
                        tx += dist
                    elif direction in ("backward", "向后"):
                        tx -= dist
                    elif direction in ("left", "向左"):
                        ty += dist
                    elif direction in ("right", "向右"):
                        ty -= dist
                    elif direction in ("up", "向上", "抬起"):
                        tz += dist
                    elif direction in ("down", "向下", "下探"):
                        tz -= dist
                    else:
                        return {"error": f"不支持的移动方向: {direction}", "achieved": curr_pose}, 0.0, False, False, False
                else:
                    return {"error": f"未知工具: {tool_name}", "achieved": curr_pose}, 0.0, False, False, False

                xy_dist = math.hypot(tx - curr_pose["x_mm"], ty - curr_pose["y_mm"])
                low_zone_z = safe_clear_z - 5.0
                # 低空横移前先抬升，避免撞滚球体
                if not close_commanded and xy_dist > 15.0 and (curr_pose["z_mm"] < low_zone_z or tz < low_zone_z):
                    step_ticks = dict(curr_ticks)
                    if curr_pose["z_mm"] < low_zone_z:
                        sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
                            curr_pose["x_mm"], curr_pose["y_mm"], safe_clear_z, pitch, roll, step_ticks
                        )
                        if sol_up is not None:
                            up_target = {**step_ticks, **sol_up, 6: kinematics.GRIPPER_OPEN}
                            mr_up = run_ticks(step_ticks, up_target)
                            total_elapsed += mr_up.elapsed_s
                            step_ticks = mr_up.achieved_ticks
                    # 低空侧移时保持安全净空
                    travel_z = safe_clear_z if (tool_name == "move_relative" or tz >= low_zone_z) else tz
                    if tool_name == "move_relative" and tz < low_zone_z:
                        tz = safe_clear_z
                        safety_note = f"为防低空横扫撞滚球体，已先抬升至安全净空高度 Z={safe_clear_z:.1f}mm 再平移，请观察新画面后垂直下探"
                    if tz < low_zone_z:
                        # 先在安全高度平移，再垂直下探
                        sol_xy, _, msg_xy = kinematics.solve_ik_flexible_pitch(tx, ty, safe_clear_z, pitch, roll, step_ticks)
                        if sol_xy is not None:
                            mr_xy = run_ticks(step_ticks, {**step_ticks, **sol_xy, 6: kinematics.GRIPPER_OPEN})
                            total_elapsed += mr_xy.elapsed_s
                            step_ticks = mr_xy.achieved_ticks
                    sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                        tx, ty, travel_z if tz >= low_zone_z else tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=step_ticks
                    )
                    if sol is None:
                        cur_after = kinematics.fk_ticks(step_ticks)
                        return {
                            "unreachable": True,
                            "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                            "achieved": cur_after,
                        }, round(total_elapsed, 2), False, False, False
                    target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
                    target_ticks = {**step_ticks, **sol, 6: kinematics.GRIPPER_OPEN}
                    mr = run_ticks(step_ticks, target_ticks)
                    total_elapsed += mr.elapsed_s
                else:
                    sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                        tx, ty, tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=curr_ticks
                    )
                    if sol is None:
                        return {
                            "unreachable": True,
                            "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                            "achieved": curr_pose,
                        }, 0.0, False, False, False

                    target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
                    target_ticks = dict(curr_ticks)
                    target_ticks.update(sol)
                    # 接近抓取高度时自动张爪，避免顶飞球体
                    if not close_commanded and tz <= grasp_z + 25.0:
                        target_ticks[6] = kinematics.GRIPPER_OPEN
                    mr = run_ticks(curr_ticks, target_ticks)
                    total_elapsed = mr.elapsed_s

            holding_now = (
                close_commanded
                and kinematics.GRIPPER_HOLD_MIN <= mr.achieved_ticks.get(6, kinematics.GRIPPER_OPEN) <= kinematics.GRIPPER_HOLD_MAX
            )
            last_holding = holding_now
            ever_held = ever_held or holding_now
            last_blocked = bool(mr.blocked)
            ap = mr.achieved_pose
            mismatch_mm = (
                round(
                    math.sqrt(
                        (ap["x_mm"] - target_xyz_meta["x_mm"]) ** 2
                        + (ap["y_mm"] - target_xyz_meta["y_mm"]) ** 2
                        + (ap["z_mm"] - target_xyz_meta["z_mm"]) ** 2
                    ),
                    1,
                )
                if target_xyz_meta is not None
                else 0.0
            )
            out: dict[str, Any] = {
                "unreachable": False,
                "blocked": mr.blocked,
                "aborted": mr.aborted,
                "ik_error_mm": ik_err,
                "position_mismatch_mm": mismatch_mm,
                "achieved": ap,
                "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
                "holding": holding_now,
            }
            if target_xyz_meta is not None:
                out["target"] = target_xyz_meta
            if safety_note:
                out["safety_note"] = safety_note
            return out, round(total_elapsed, 2), False, False, holding_now

        system_prompt = build_system_prompt(
            spec.instruction,
            camera_view=spec.camera_view,
            dry_run=spec.dry_run,
            secondary_camera=bool(secondary_camera),
            camera2_view=spec.camera2_view,
            camera_rotation=primary_rotation,
            camera2_rotation=secondary_rotation,
            cruise_z_mm=cruise_z,
            grasp_z_mm=grasp_z,
        )
        if handeye_calib is not None and not spec.dry_run:
            try:
                probe_jpg = capture_fresh_frame(device=primary_camera, after_seq=0, timeout_s=2.5, allow_placeholder=False)
                det0 = detect_tabletop_objects(probe_jpg, handeye_calib)
                extra = [
                    "\n【手眼标定已生效 — 优先直接调用 pick_and_place_xy 工具】",
                    f"- 已标定桌面高度 surface_z = {det0.get('surface_z_mm')} mm。",
                ]
                if det0["ball"].get("found") and det0["ball"].get("x_mm") is not None:
                    extra.append(f"- 实时检测到荧光黄网球：({det0['ball']['x_mm']}, {det0['ball']['y_mm']}) mm。")
                if det0["cup"].get("found") and det0["cup"].get("x_mm") is not None:
                    extra.append(f"- 实时检测到酒红色纸杯：({det0['cup']['x_mm']}, {det0['cup']['y_mm']}) mm。")
                extra.append("- 若指令只要求抓起网球抬起，请直接调用 pick_xy(pick_x_mm, pick_y_mm) 一步完成；")
                extra.append("- 若指令要求将网球放入纸杯，请直接调用 pick_and_place_xy 一次完成，无需反复 move_relative 试探。")
                system_prompt += "\n".join(extra)
            except Exception as exc:
                logger.warning("初始标定检测注入失败: %s", exc)
        messages: list[dict[str, Any]] = [{"role": "system", "content": system_prompt}]

        step_idx = 0
        last_seq_primary = camera_hub.current_seq(primary_camera)
        last_seq_secondary = camera_hub.current_seq(secondary_camera) if secondary_camera else 0
        no_tool_strikes = 0
        done_rejects = 0
        last_motion_alert = ""

        while True:
            if state.abort_event.is_set():
                final_status = "aborted"
                final_summary = "用户主动触发急停中断"
                break

            with state.lock:
                motion_used = float(state.data["motion_s"])
            if motion_used >= spec.max_motion_s:
                final_status = "failed"
                final_summary = f"达到总运动时间预算上限 ({spec.max_motion_s:.0f}s)"
                break

            # 等上一步运动结束后再取新帧
            img_primary = capture_fresh_frame(
                device=primary_camera,
                after_seq=last_seq_primary if step_idx > 0 else 0,
                timeout_s=2.5,
                allow_placeholder=spec.dry_run,
            )
            last_seq_primary = camera_hub.current_seq(primary_camera)
            b64_primary = base64.b64encode(img_primary).decode("utf-8")

            img_secondary: bytes | None = None
            secondary_error = ""
            if secondary_camera:
                try:
                    img_secondary = capture_fresh_frame(
                        device=secondary_camera,
                        after_seq=last_seq_secondary if step_idx > 0 else 0,
                        timeout_s=2.5,
                        allow_placeholder=spec.dry_run,
                    )
                    last_seq_secondary = camera_hub.current_seq(secondary_camera)
                except RuntimeError as exc:
                    secondary_error = str(exc)
                    logger.warning("第二相机取帧失败: %s", exc)

            curr_ticks = read_ticks_now()
            curr_pose = kinematics.fk_ticks(curr_ticks)
            curr_joints = kinematics.joints_deg_from_ticks(curr_ticks)
            holding_est = (
                close_commanded
                and kinematics.GRIPPER_HOLD_MIN <= curr_ticks.get(6, kinematics.GRIPPER_OPEN) <= kinematics.GRIPPER_HOLD_MAX
            )
            alert_line = f"- {last_motion_alert}\n" if last_motion_alert else ""
            with state.lock:
                history_text = format_step_history(list(state.data["steps"]))
            state_text = (
                f"第 {step_idx + 1} 步观测：\n"
                f"【本次执行上下文】\n"
                f"- 用户任务：{spec.instruction}\n"
                f"- 已完成步骤（最近 6 步）：\n{history_text}\n"
                f"- 当前指尖位姿：{json.dumps(curr_pose, ensure_ascii=False)}\n"
                f"- 当前关节角度：{json.dumps(curr_joints, ensure_ascii=False)}\n"
                f"- 夹爪估计持物：{holding_est} (开度 {curr_pose['gripper_pct']}%)\n"
                f"- 剩余运动时间预算：{max(0.0, spec.max_motion_s - motion_used):.1f}s\n"
                f"{alert_line}"
                "请先回顾本次执行上下文中的历史步骤与工具结果，再结合最新画面与状态，调用 1 个最合适的控制工具。"
            )
            last_motion_alert = ""

            content: list[dict[str, Any]] = [
                {"type": "text", "text": state_text},
                {"type": "text", "text": "【主视角】"},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64_primary}"}},
            ]
            if secondary_camera:
                if img_secondary is not None:
                    b64_secondary = base64.b64encode(img_secondary).decode("utf-8")
                    content.append({"type": "text", "text": "【第二视角】"})
                    content.append(
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64_secondary}"}}
                    )
                else:
                    content.append({"type": "text", "text": f"【第二视角不可用】{secondary_error}"})
            messages.append({"role": "user", "content": content})

            llm_res = call_llm_step(cfg, prune_message_images(messages, keep_last=2), AGENT_TOOLS)
            # 模型只输出文字时补一次工具调用
            if not llm_res["tool_name"] and not state.abort_event.is_set():
                nudge_msgs = messages + [
                    {
                        "role": "user",
                        "content": "不要输出大段文字分析或公式推导，请立即调用 1 个最合适的工具（move_relative / move_to / open_gripper / close_gripper / park_out_of_view / done）。",
                    }
                ]
                retry_res = call_llm_step(cfg, prune_message_images(nudge_msgs, keep_last=2), AGENT_TOOLS)
                if retry_res["tool_name"]:
                    llm_res = retry_res

            step_idx += 1
            tool_name = llm_res["tool_name"]
            tool_args = llm_res["tool_args"]
            thought = llm_res["thought"]
            latency_ms = llm_res["latency_ms"]

            if state.abort_event.is_set():
                final_status = "aborted"
                final_summary = "模型推理期间收到急停指令"
                break

            if not tool_name:
                no_tool_strikes += 1
                # 历史里不保留大段文字
                messages.append({"role": "assistant", "content": "（上一轮仅输出文本未触发工具）"})
                messages.append(
                    {
                        "role": "user",
                        "content": "请务必直接调用 1 个工具（如 move_relative / move_to / open_gripper / close_gripper / done），不要再输出纯文本。",
                    }
                )
                no_tool_record = {
                    "step": step_idx,
                    "tool": "no_tool",
                    "args": {},
                    "thought": thought,
                    "result": {"error": "未输出工具调用"},
                    "xyz": {"x": curr_pose["x_mm"], "y": curr_pose["y_mm"], "z": curr_pose["z_mm"]},
                    "holding": holding_est,
                    "blocked": False,
                    "latency_ms": latency_ms,
                    "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
                }
                step_images = {"primary": img_primary}
                if img_secondary is not None:
                    step_images["secondary"] = img_secondary
                    no_tool_record["image2_url"] = (
                        f"/api/agent/step_image/{session_id}/{step_idx}?camera=secondary"
                    )
                append_step(session_id, no_tool_record, step_images)
                if no_tool_strikes >= 3:
                    final_status = "failed"
                    final_summary = "大模型连续 3 次未返回有效工具调用"
                    break
                continue

            no_tool_strikes = 0
            metrics.record_llm(latency_ms)
            tool_out, move_s, is_done, done_ok, holding_now = execute_tool(tool_name, tool_args, curr_ticks)
            metrics.record_tool(tool_name, move_s)
            guard_alert = loop_guard.record(
                tool_name,
                tool_args,
                blocked=bool(tool_out.get("blocked", False)),
                unreachable=bool(tool_out.get("unreachable", False)),
            )

            if tool_name == "close_gripper" and not holding_now:
                last_motion_alert = (
                    "【抓空重追提醒】上步闭爪未夹住（holding=false），易滚物体可能已被轻碰并滚离原位！"
                    "请先张开夹爪并升回安全净空高度，依据本次最新画面重新确定物体当前新位置。"
                )
            elif tool_out.get("blocked"):
                last_motion_alert = (
                    "【阻挡告警】上步运动受阻（blocked=true），物体可能被碰滚移位或触底，请先抬高并以最新画面重新定位。"
                )
            elif tool_out.get("guardrail_blocked"):
                last_motion_alert = (
                    f"【安全护栏拦截】{tool_out.get('error', '')}。请修正工具参数后重试。"
                )
            elif tool_name == "done" and tool_out.get("verify_ok") is False:
                metrics.verify_rejects += 1
                last_motion_alert = (
                    f"【完成校验未通过】{tool_out.get('reason', '')}。请继续修正后再调用 done(success=true)。"
                )
            if guard_alert:
                last_motion_alert = f"{last_motion_alert}\n{guard_alert}".strip()

            with state.lock:
                state.data["motion_s"] = round(float(state.data["motion_s"]) + move_s, 2)
                state.data["harness_metrics"] = metrics.to_dict()

            after_pose = tool_out.get("achieved") or kinematics.fk_ticks(read_ticks_now())
            blocked_flag = bool(tool_out.get("blocked", False))

            step_record = {
                "step": step_idx,
                "tool": tool_name,
                "args": tool_args,
                "thought": thought,
                "result": tool_out,
                "xyz": {
                    "x": after_pose.get("x_mm", 0.0),
                    "y": after_pose.get("y_mm", 0.0),
                    "z": after_pose.get("z_mm", 0.0),
                },
                "holding": holding_now,
                "blocked": blocked_flag,
                "latency_ms": latency_ms,
                "move_s": move_s,
                "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
            }
            step_images = {"primary": img_primary}
            if img_secondary is not None:
                step_images["secondary"] = img_secondary
                step_record["image2_url"] = (
                    f"/api/agent/step_image/{session_id}/{step_idx}?camera=secondary"
                )
            append_step(session_id, step_record, step_images)

            try:
                agent_repo.add_step(
                    session_id=session_id,
                    step_index=step_idx,
                    tool_name=tool_name,
                    tool_args_json=json.dumps(tool_args, ensure_ascii=False),
                    thought=thought,
                    result_json=json.dumps(tool_out, ensure_ascii=False),
                    tcp_xyz=(
                        float(step_record["xyz"]["x"]),
                        float(step_record["xyz"]["y"]),
                        float(step_record["xyz"]["z"]),
                    ),
                    holding=holding_now,
                    blocked=blocked_flag,
                    latency_ms=latency_ms,
                )
            except Exception as exc:
                logger.warning("记录 agent_step 失败: %s", exc)

            if is_done:
                final_status = "success" if done_ok else "failed"
                final_summary = str(tool_out.get("summary", ""))
                break

            if tool_name == "done" and tool_out.get("verify_ok") is False:
                done_rejects += 1
                if done_rejects >= 2:
                    final_status = "failed"
                    final_summary = f"完成校验连续未通过: {tool_out.get('reason', '')}"
                    break

            # 把执行结果回传给模型
            if llm_res["has_native_tool_call"]:
                messages.append(llm_res["assistant_message"])
                messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": llm_res["tool_call_id"],
                        "content": json.dumps(tool_out, ensure_ascii=False),
                    }
                )
            else:
                messages.append(llm_res["assistant_message"])
                messages.append(
                    {
                        "role": "user",
                        "content": f"工具 `{tool_name}` 执行结果: {json.dumps(tool_out, ensure_ascii=False)}",
                    }
                )

    except Exception as exc:
        logger.exception("Agent 闭环执行异常")
        final_status = "error"
        final_summary = f"执行异常: {exc}"
        with state.lock:
            state.data["error"] = str(exc)
    finally:
        try:
            agent_repo.finish_session(
                session_id, final_status, final_summary, int(state.data["step_count"])
            )
        except Exception:
            pass
        with state.lock:
            state.data["running"] = False
            state.data["status"] = final_status
            state.data["summary"] = final_summary
            state.data["elapsed_s"] = round(time.monotonic() - state.data["started_at"], 1)
            state.running = False
