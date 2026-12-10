"""Agent 工具调度层：参数校验、物理防摔/防空放护栏、运动原语分发与失败归因。"""
from __future__ import annotations

import math
import re
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from so101 import kinematics
from so101.agent.harness import HarnessMetrics, classify_failure_tag, validate_tool_call
from so101.agent.sim import DryRunArm
from so101.agent.state import state
from so101.agent.verifier import verify_done
from so101.domain.agent import AgentRunSpec
from so101.domain.handeye import eval_table_z
from so101.domain.pose import MotionResult
from so101.domain.rgbd_perception import (
    analyze_hover_target_3d,
    measure_container_rim_3d,
    measure_scan_target_3d,
)
from so101.domain.vision import (
    correct_ray_height_parallax,
    estimate_object_footprint_mm,
    norm_pixel_to_robot_xyz,
)
from so101.hardware.servo_bus import ServoBus
from so101.motion import execute_gripper, execute_safe_trajectory, read_arm_ticks, safe_move_to_preset
from so101.motion.trajectory import reachable_grasp_roll
from so101.motion.calibrated_pick import (
    compute_fixed_jaw_clearance_mm,
    execute_descend_and_pick,
    execute_hover_xy,
    execute_pick_and_place_xy,
    execute_pick_xy,
    execute_place_here,
    execute_place_xy,
)


@dataclass
class SessionContext:
    """单次 Agent 闭环会话的可变运行上下文（替代大闭包 nonlocal 状态）。"""

    spec: AgentRunSpec
    bus: ServoBus | None
    dry_arm: DryRunArm | None
    init_ticks: dict[int, int]
    handeye_calib: dict[str, Any] | None
    surface_z_mm: float | None
    table_plane: list[float] | None
    scan_ticks_map: dict[int, int] | None
    cruise_z: float
    grasp_z: float
    get_home_ticks: Callable[[], dict[int, int] | None] | None = None
    metrics: HarnessMetrics = field(default_factory=HarnessMetrics)
    at_scan_pose: bool = False
    close_commanded: bool = False
    last_holding: bool = False
    ever_held: bool = False
    placed_ok: bool = False
    last_blocked: bool = False
    at_home_after_task: bool = False
    held_object_width_mm: float | None = None
    held_object_height_mm: float | None = None
    held_object_length_mm: float | None = None
    held_axis_skew_deg: float = 0.0
    held_axis_known: bool = False
    pending_pick_axis_world_xy: tuple[float, float] | None = None
    pending_pick_length_mm: float | None = None
    pending_off_center_grasp: bool = False
    size_measured_by_homography: bool = False
    has_initial_empty_scan: bool = False
    saved_place_uv: tuple[float, float] | None = None
    saved_place_target_height_mm: float | None = None
    saved_place_axis_uv: tuple[float, float, float, float] | None = None
    last_hover_target_xy: tuple[float, float] | None = None
    scan_raw_primary: bytes | None = None
    scan_depth_frame: Any = None
    primary_camera: str | None = None
    elevation_map: Any = None
    hover_depth_frame: Any = None
    hover_3d_refinement: dict[str, Any] | None = None
    depth_measured_height_mm: float | None = None
    last_pick_obj_xy_mm: tuple[float, float] | None = None
    abort_event: threading.Event | None = None
    refine_pixel_fn: Callable[..., dict[str, Any] | None] | None = None
    refine_pick_fn: Callable[..., dict[str, Any] | None] | None = None
    active_instruction: str = ""
    consecutive_empty_grasps: int = 0
    last_grasp_height_mm: float | None = None
    last_descent_contact: bool = False
    next_subtask_needs_rescan: bool = False
    _place_prefetch: dict[str, Any] | None = field(default=None, repr=False)
    _refined_place_cache: list[dict[str, Any]] = field(default_factory=list, repr=False)
    _place_cache_lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
    _place_cache_epoch: int = field(default=0, repr=False)

    def abort_fn(self) -> Callable[[], bool]:
        return (self.abort_event or state.abort_event).is_set

    def clear_hover_state(self) -> None:
        """清空悬停期缓存（避免移动/重扫后旧的 3D 精对准或实测高度误污染后续下探）。"""
        self.last_hover_target_xy = None
        self.hover_depth_frame = None
        self.hover_3d_refinement = None
        self.depth_measured_height_mm = None
        self.pending_pick_axis_world_xy = None
        self.pending_pick_length_mm = None
        self.pending_off_center_grasp = False

    def clear_held_object_state(self) -> None:
        """清空当前持物尺寸与长轴朝向状态（在释放、清空或子任务切换时调用）。"""
        self.held_object_width_mm = None
        self.held_object_height_mm = None
        self.held_object_length_mm = None
        self.held_axis_skew_deg = 0.0
        self.held_axis_known = False

    def clear_place_cache(self, *, clear_prefetch: bool = True) -> None:
        """线程安全地清空放置点精读缓存，并递增代次阻止旧后台线程结果回写污染。"""
        with self._place_cache_lock:
            self._place_cache_epoch += 1
            self._refined_place_cache.clear()
            if clear_prefetch:
                self._place_prefetch = None

    def _lookup_place_cache(
        self, u0: float, v0: float, target_height_mm: float = 0.0
    ) -> dict[str, Any] | None:
        with self._place_cache_lock:
            for item in self._refined_place_cache:
                if (
                    math.hypot(float(item["u0"]) - float(u0), float(item["v0"]) - float(v0)) <= 35.0
                    and abs(float(item["target_h"]) - float(target_height_mm)) <= 15.0
                ):
                    return {
                        "ok": True,
                        "status": "cache_hit",
                        "u": item["u"],
                        "v": item["v"],
                        "latency_ms": 0,
                        "wait_ms": 0,
                        "prefetched": True,
                        "why": item.get("why", ""),
                    }
        return None

    def _store_place_cache(
        self,
        u0: float,
        v0: float,
        target_height_mm: float,
        res: dict[str, Any] | None,
        *,
        expected_epoch: int | None = None,
    ) -> None:
        if not isinstance(res, dict) or not res.get("ok"):
            return
        with self._place_cache_lock:
            if expected_epoch is not None and expected_epoch != self._place_cache_epoch:
                return
            for item in self._refined_place_cache:
                if (
                    math.hypot(float(item["u0"]) - float(u0), float(item["v0"]) - float(v0)) <= 35.0
                    and abs(float(item["target_h"]) - float(target_height_mm)) <= 15.0
                ):
                    return
            self._refined_place_cache.append(
                {
                    "u0": float(u0),
                    "v0": float(v0),
                    "target_h": float(target_height_mm),
                    "u": float(res["u"]),
                    "v": float(res["v"]),
                    "why": str(res.get("why") or ""),
                }
            )

    def start_place_prefetch(
        self, u0: float, v0: float, why_text: str = "", target_height_mm: float = 0.0
    ) -> None:
        """在后台线程并行执行放置点局部放大精读，与抓取运动完全重叠（同容器命中缓存 0ms 返回）。"""
        if self.dry_arm is not None or not self.scan_raw_primary or self.refine_pixel_fn is None:
            return
        cached = self._lookup_place_cache(u0, v0, target_height_mm)
        if cached is not None:
            done = threading.Event()
            done.set()
            self._place_prefetch = {
                "u0": float(u0),
                "v0": float(v0),
                "target_h": float(target_height_mm),
                "done": done,
                "result": cached,
            }
            return
        raw_jpg = self.scan_raw_primary
        fn = self.refine_pixel_fn
        with self._place_cache_lock:
            epoch = self._place_cache_epoch
        done = threading.Event()
        entry: dict[str, Any] = {
            "u0": float(u0),
            "v0": float(v0),
            "target_h": float(target_height_mm),
            "done": done,
            "result": None,
        }
        self._place_prefetch = entry

        def _run() -> None:
            try:
                res = fn(raw_jpg, float(u0), float(v0), why_text, float(target_height_mm))
                entry["result"] = res
                self._store_place_cache(u0, v0, target_height_mm, res, expected_epoch=epoch)
            except Exception:
                entry["result"] = None
            finally:
                done.set()

        threading.Thread(target=_run, daemon=True).start()

    def peek_place_pixel(
        self, u0: float, v0: float, target_height_mm: float = 0.0
    ) -> tuple[bool, dict[str, Any] | None]:
        """非阻塞检查放置点精读是否已就绪（0ms），用于抓起后立刻起飞、飞行与后台精读并行重叠。"""
        cached = self._lookup_place_cache(u0, v0, target_height_mm)
        if cached is not None:
            return True, cached
        pref = self._place_prefetch
        if (
            isinstance(pref, dict)
            and abs(float(pref["u0"]) - float(u0)) <= 45.0
            and abs(float(pref["v0"]) - float(v0)) <= 45.0
        ):
            done_ev: threading.Event = pref["done"]
            if done_ev.is_set():
                res = pref.get("result")
                if isinstance(res, dict):
                    out = dict(res)
                    out["prefetched"] = True
                    out["wait_ms"] = 0
                    return True, out
                return True, {"ok": False, "status": "empty", "prefetched": True, "wait_ms": 0}
        return False, None

    def resolve_place_pixel(
        self,
        u0: float,
        v0: float,
        why_text: str = "",
        target_height_mm: float = 0.0,
        *,
        max_wait_s: float = 8.0,
    ) -> dict[str, Any] | None:
        """优先命中缓存或后台已并行的精读结果；支持短超时收口避免机械臂在空中干等。"""
        if self.dry_arm is not None or not self.scan_raw_primary or self.refine_pixel_fn is None:
            return None
        cached = self._lookup_place_cache(u0, v0, target_height_mm)
        if cached is not None:
            return cached
        abort_ev = self.abort_event or state.abort_event
        t0 = time.monotonic()
        pref = self._place_prefetch
        if (
            isinstance(pref, dict)
            and abs(float(pref["u0"]) - float(u0)) <= 45.0
            and abs(float(pref["v0"]) - float(v0)) <= 45.0
        ):
            done_ev: threading.Event = pref["done"]
            wait_deadline = time.monotonic() + max(0.0, float(max_wait_s))
            while not done_ev.is_set():
                if abort_ev.is_set():
                    return {"ok": False, "status": "aborted", "prefetched": True, "wait_ms": int((time.monotonic() - t0) * 1000)}
                rem = wait_deadline - time.monotonic()
                if rem <= 0.0:
                    return {"ok": False, "status": "wait_timeout", "prefetched": True, "wait_ms": int((time.monotonic() - t0) * 1000)}
                done_ev.wait(min(0.05, rem))
            res = pref.get("result")
            if isinstance(res, dict):
                out = dict(res)
                out["prefetched"] = True
                out["wait_ms"] = int((time.monotonic() - t0) * 1000)
                return out
            return {"ok": False, "status": "empty", "prefetched": True, "wait_ms": int((time.monotonic() - t0) * 1000)}

        if max_wait_s <= 0.6:
            return {"ok": False, "status": "not_prefetched", "prefetched": False, "wait_ms": 0}
        res = self.refine_pixel_fn(self.scan_raw_primary, float(u0), float(v0), why_text, float(target_height_mm))
        self._store_place_cache(u0, v0, target_height_mm, res)
        if isinstance(res, dict):
            out = dict(res)
            out["prefetched"] = False
            out["wait_ms"] = int((time.monotonic() - t0) * 1000)
            return out
        return {"ok": False, "status": "empty", "prefetched": False, "wait_ms": int((time.monotonic() - t0) * 1000)}

    def read_ticks_now(self) -> dict[int, int]:
        if self.dry_arm is not None:
            return self.dry_arm.snapshot_ticks()
        assert self.bus is not None
        return read_arm_ticks(self.bus, self.init_ticks)

    def run_ticks(self, src_ticks: dict[int, int], dst_ticks: dict[int, int]) -> MotionResult:
        if self.dry_arm is not None:
            return self.dry_arm.move_to_ticks(dst_ticks)
        assert self.bus is not None
        return execute_safe_trajectory(
            self.bus,
            src_ticks,
            dst_ticks,
            timeout_s=4.5,
            keep_vertical=False,
            abort_fn=self.abort_fn(),
        )


_COVER_OR_STACK_RE = re.compile(r"盖|罩|扣|叠|堆|摞|cover|stack", re.IGNORECASE)
_CONTAINER_INSTR_RE = re.compile(
    r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container",
    re.IGNORECASE,
)
_OPEN_CONTAINER_DROP_RE = re.compile(
    r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container|drop",
    re.IGNORECASE,
)


def _workspace_reach_error(
    x_mm: float,
    y_mm: float,
    z_mm: float | None = None,
    *,
    margin_mm: float = 10.0,
) -> str | None:
    """检查手眼换算出的桌面坐标是否超出机械臂三维球形可达包络，避免静默截断造成假到位。"""
    ok_env, env_msg = kinematics.check_spherical_reach(x_mm, y_mm, z_mm, margin_mm=margin_mm)
    if not ok_env:
        return (
            f"换算后的桌面坐标超出机械臂物理三维球形工作区（{env_msg}）；"
            "若读取了高容器/物体顶部口沿，请改读底部与桌面接触处中心，否则说明物体过远无法触及。"
        )
    return None


def _is_depth_height_plausible(
    d_h: float,
    footprint_meta: dict[str, float] | None,
    vlm_h: float | None,
) -> bool:
    """结合 2D 单应脚印跨度与 VLM 估值过滤极端异常深度物高（如夹爪/杯沿/噪点导致的 115~134mm 或 19mm 误报）。"""
    if d_h < 4.0 or d_h > 165.0:
        return False
    if footprint_meta is not None:
        fp_long = float(footprint_meta.get("long_mm", 0.0))
        fp_short = float(footprint_meta.get("short_mm", 0.0))
        if fp_long > 5.0 and d_h > fp_long * 1.65 + 14.0 and (vlm_h is None or d_h > float(vlm_h) * 1.55 + 14.0):
            return False
        if fp_short >= 35.0 and vlm_h is not None and float(vlm_h) >= 45.0:
            if d_h < fp_short * 0.42 and d_h < float(vlm_h) * 0.45:
                return False
    elif vlm_h is not None and float(vlm_h) >= 10.0:
        if d_h > float(vlm_h) * 2.15 + 22.0:
            return False
    return True


def _fuse_homography_object_size(
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    args: dict[str, Any],
    obj_w: float,
    obj_h_opt: float | None,
    *,
    preserve_local_width: bool = False,
) -> tuple[float, float | None, dict[str, float] | None]:
    """用标定单应矩阵实测的物体像素跨度 (span_u, span_v) 校准 VLM 估算的物理宽高，避免任意未知物体被估大擦顶。

    当 `preserve_local_width=True`（如斜放细长物或头重脚轻物体的偏心局部抓点）时，仅保留「防估大压顶」截断，
    禁止用轴对齐外接框短边反向把细长物/局部抓点宽度拉胖。
    """
    fp = estimate_object_footprint_mm(
        calib, u_norm, v_norm, args.get("span_u"), args.get("span_v")
    )
    if fp is None:
        return obj_w, obj_h_opt, None
    meas_short = float(fp["short_mm"])
    meas_long = float(fp["long_mm"])
    fused_w = float(obj_w)
    if fused_w > meas_short * 1.40 + 6.0 or (not preserve_local_width and fused_w < meas_short * 0.45):
        fused_w = round(max(6.0, min(90.0, meas_short)), 1)
    fused_h = obj_h_opt
    if fused_h is not None and fused_h > meas_long * 1.55 + 8.0:
        fused_h = round(max(6.0, min(140.0, meas_long * 1.30 + 4.0)), 1)
    return fused_w, fused_h, fp


def _extract_place_axis_uv(args: dict[str, Any]) -> tuple[float, float, float, float] | None:
    keys = ("place_axis_u1", "place_axis_v1", "place_axis_u2", "place_axis_v2")
    if all(args.get(k) is not None for k in keys):
        return (
            round(float(args["place_axis_u1"]), 1),
            round(float(args["place_axis_v1"]), 1),
            round(float(args["place_axis_u2"]), 1),
            round(float(args["place_axis_v2"]), 1),
        )
    return None


def _is_off_center_grasp(
    args: dict[str, Any],
    calib: dict[str, Any] | None,
    tx: float,
    ty: float,
    center_height_mm: float,
) -> bool:
    """判断本次抓取是否为有意偏离几何中心的平衡/重心抓点（显式标记或抓点偏离长轴中点 >=12mm）。"""
    if bool(args.get("off_center_grasp")):
        return True
    axis_keys = ("axis_u1", "axis_v1", "axis_u2", "axis_v2")
    if calib is None or not all(args.get(k) is not None for k in axis_keys):
        return False
    raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(calib, float(args["axis_u1"]), float(args["axis_v1"]))
    raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(calib, float(args["axis_u2"]), float(args["axis_v2"]))
    x1, y1, _ = correct_ray_height_parallax(calib, raw_x1, raw_y1, z1, object_center_height_mm=center_height_mm)
    x2, y2, _ = correct_ray_height_parallax(calib, raw_x2, raw_y2, z2, object_center_height_mm=center_height_mm)
    axis_len = math.hypot(x2 - x1, y2 - y1)
    if axis_len < 30.0:
        return False
    mid_x, mid_y = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    return math.hypot(tx - mid_x, ty - mid_y) >= 12.0


def _resolve_auto_grasp_roll(
    ctx: SessionContext,
    args: dict[str, Any],
    *,
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    center_height_mm: float,
    curr_ticks: dict[int, int],
) -> tuple[float, dict[str, Any] | None]:
    """若提供了长条物体首尾像素端点 axis_u1..v2，则由手眼矩阵与运动学自动求解垂直抓取腕角 roll_deg。"""
    base_roll = float(args.get("roll_deg", -90.0))
    axis_keys = ("axis_u1", "axis_v1", "axis_u2", "axis_v2")
    if ctx.handeye_calib is None or not all(args.get(k) is not None for k in axis_keys):
        return base_roll, None

    raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["axis_u1"]), float(args["axis_v1"]))
    raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["axis_u2"]), float(args["axis_v2"]))
    x1, y1, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x1, raw_y1, z1, object_center_height_mm=center_height_mm
    )
    x2, y2, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x2, raw_y2, z2, object_center_height_mm=center_height_mm
    )
    dx_mm, dy_mm = x2 - x1, y2 - y1
    solved_roll, rotated, axis_len = kinematics.solve_perpendicular_roll_deg(
        target_x_mm,
        target_y_mm,
        target_z_mm,
        dx_mm,
        dy_mm,
        pitch_deg=90.0,
        preferred_roll_deg=base_roll,
        seed_ticks=curr_ticks,
    )
    return solved_roll, {
        "roll_deg": solved_roll,
        "rotated": rotated,
        "axis_len_mm": axis_len,
        "axis_dx_mm": round(dx_mm, 1),
        "axis_dy_mm": round(dy_mm, 1),
    }


def _record_held_axis_from_grasp(
    ctx: SessionContext,
    grasp_ticks: dict[int, int],
    *,
    hover_ref_meta: dict[str, Any] | None = None,
) -> None:
    """在抓取成功确认后记录手持长条物体的长度与腕部系内真实偏角，供放置时对齐容器长边。"""
    axis_xy = ctx.pending_pick_axis_world_xy
    axis_len = ctx.pending_pick_length_mm
    if (axis_xy is None or not axis_len or axis_len < 25.0) and isinstance(hover_ref_meta, dict):
        el = float(hover_ref_meta.get("elongation", 0.0) or 0.0)
        hl = float(hover_ref_meta.get("length_mm", 0.0) or 0.0)
        maj = hover_ref_meta.get("major_axis_xy")
        if el >= 1.55 and hl >= 35.0 and isinstance(maj, (list, tuple)) and len(maj) == 2:
            axis_xy = (float(maj[0]) * hl, float(maj[1]) * hl)
            axis_len = hl
    if axis_xy is not None and axis_len is not None and float(axis_len) >= 25.0:
        ctx.held_axis_skew_deg = kinematics.compute_held_axis_skew_deg(grasp_ticks, axis_xy[0], axis_xy[1])
        ctx.held_object_length_mm = round(float(axis_len), 1)
        ctx.held_axis_known = True
    else:
        ctx.held_axis_skew_deg = 0.0
        ctx.held_object_length_mm = None
        ctx.held_axis_known = False


def _resolve_auto_place_roll(
    ctx: SessionContext,
    args: dict[str, Any],
    *,
    place_x_mm: float,
    place_y_mm: float,
    place_z_mm: float,
    place_target_height_mm: float,
    curr_ticks: dict[int, int],
) -> tuple[float | None, float, dict[str, Any] | None]:
    """当手持长条物体且提供了目标容器长轴 `place_axis_u1..v2` 时，自动解算对齐放置腕角与杆端倾斜下垂量。"""
    if args.get("roll_deg") is not None:
        return round(float(args["roll_deg"]), 1), 0.0, None
    place_axis = _extract_place_axis_uv(args) or ctx.saved_place_axis_uv
    if place_axis is None or ctx.handeye_calib is None:
        return None, 0.0, None
    eff_w = float(ctx.held_object_width_mm or 25.0)
    held_len = float(ctx.held_object_length_mm or 0.0)
    if not ctx.held_axis_known and held_len < max(1.7 * eff_w, 35.0):
        return None, 0.0, None

    u1, v1, u2, v2 = place_axis
    raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u1, v1)
    raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u2, v2)
    x1, y1, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x1, raw_y1, z1, object_center_height_mm=place_target_height_mm
    )
    x2, y2, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x2, raw_y2, z2, object_center_height_mm=place_target_height_mm
    )
    curr_pose = kinematics.fk_ticks(curr_ticks)
    start_j5 = int(curr_ticks.get(5, kinematics.POSITION_CENTER))
    solved_roll, rotated, target_axis_len, tip_drop = kinematics.solve_aligned_place_roll_deg(
        place_x_mm,
        place_y_mm,
        place_z_mm,
        x2 - x1,
        y2 - y1,
        held_axis_skew_deg=ctx.held_axis_skew_deg,
        held_length_mm=held_len,
        pitch_deg=90.0,
        current_roll_deg=float(curr_pose["roll_deg"]),
        seed_ticks=curr_ticks,
        roll_validator=lambda cand: reachable_grasp_roll(start_j5, cand),
    )
    return solved_roll, tip_drop, {
        "roll_deg": solved_roll,
        "rotated": rotated,
        "place_axis_len_mm": target_axis_len,
        "shaft_tip_drop_mm": tip_drop,
        "held_axis_skew_deg": ctx.held_axis_skew_deg,
    }


def dispatch_tool_call(
    ctx: SessionContext,
    tool_name: str,
    raw_args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> tuple[dict[str, Any], float, bool, bool, bool]:
    """执行单个工具调用并统一附加失败归因标签 `failure_tag`。"""
    out, move_s, is_done, done_ok, holding_now = _dispatch_inner(ctx, tool_name, raw_args, curr_ticks)
    tag = classify_failure_tag(tool_name, out)
    if tag:
        out["failure_tag"] = tag
    return out, move_s, is_done, done_ok, holding_now


def _dispatch_inner(
    ctx: SessionContext,
    tool_name: str,
    args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> tuple[dict[str, Any], float, bool, bool, bool]:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    val = validate_tool_call(tool_name, args, surface_z_mm=ctx.surface_z_mm)
    if not val.ok:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "ungraspable": val.ungraspable,
            "error": val.error,
            "achieved": curr_pose,
        }, 0.0, False, False, ctx.last_holding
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
            }, 0.0, True, False, ctx.last_holding
        pose_now = kinematics.fk_ticks(ctx.read_ticks_now())
        check = verify_done(
            success=True,
            instruction=ctx.active_instruction or ctx.spec.instruction,
            blocked=ctx.last_blocked,
            aborted=ctx.abort_fn()(),
            close_commanded=ctx.close_commanded,
            last_holding=ctx.last_holding,
            ever_held=ctx.ever_held,
            z_mm=pose_now["z_mm"],
            grasp_z=ctx.grasp_z,
            placed_ok=ctx.placed_ok,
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
            }, 0.0, False, False, ctx.last_holding
        return {
            "ok": True,
            "done": True,
            "success": True,
            "verify_ok": True,
            "reason": check.reason,
            "evidence": check.evidence,
            "summary": summary,
        }, 0.0, True, True, ctx.last_holding

    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_live = ctx.last_holding or (ctx.close_commanded and kinematics.is_gripper_holding(curr_g_tick))

    # 防摔硬护栏
    if holding_live and tool_name in ("hover_pixel", "descend_and_pick", "pick_pixel", "pick_xy", "pick_and_place_xy"):
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "holding": True,
            "error": (
                f"安全拦截：当前夹爪正持物（tick={curr_g_tick}, holding=true），严禁调用 `{tool_name}` 张爪导致物体从高空摔落！"
                "若要将手中物体稳稳放到桌面，请调用 `place_here(place_height_mm=...)`；若要放到指定位置/杯中，请调用 `place_pixel`；"
                "若画面确认爪内实际为空（疑似误判持物），请先调用 `close_gripper` 闭合自检清除误判，再继续抓取。"
            ),
            "achieved": curr_pose,
        }, 0.0, False, False, True

    # 防空飞放置硬护栏
    if not holding_live and tool_name in ("place_pixel", "place_here"):
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "holding": False,
            "placed": False,
            "error": (
                f"安全拦截：当前夹爪为空（tick={curr_g_tick}, holding=false），并未夹起物体，严禁空爪调用 `{tool_name}` 飞向放置点！"
                "请先观察最新画面，微调对准后重新调用 `descend_and_pick`（或调用 `scan_tabletop` 重新定位），确认 `holding=true` 后再放置。"
            ),
            "achieved": curr_pose,
        }, 0.0, False, False, False

    if tool_name == "scan_tabletop":
        # 防遮挡硬护栏：若本任务已在空爪扫描位拍过无遮挡全景图（已永久保留在上下文第 1 帧）或已预记录放置坐标，
        # 严禁持物回扫描位隔着被夹物体重读被遮挡的杯口/盘子（会导致 30~50mm 偏位！）
        if holding_live and (ctx.has_initial_empty_scan or ctx.saved_place_uv is not None):
            ctx.metrics.guardrail_blocks += 1
            saved_hint = (
                f"后端已记住空爪扫描位预记录的放置目标坐标 (u={ctx.saved_place_uv[0]}, v={ctx.saved_place_uv[1]})，"
                if ctx.saved_place_uv is not None
                else "上下文第 1 帧已永久保留空爪无遮挡扫描位高清原图，"
            )
            return {
                "ok": False,
                "guardrail_blocked": True,
                "holding": True,
                "saved_place_uv": list(ctx.saved_place_uv) if ctx.saved_place_uv is not None else None,
                "error": (
                    f"防遮挡拦截：当前腕部夹爪正持物（会严重遮挡腕部相机镜头导致杯口坐标偏位 30~50mm），禁止调用 `scan_tabletop`！"
                    f"{saved_hint}请直接从中读取精确目的地 (u, v) 并调用 `place_pixel(u, v, place_height_mm=...)`。"
                ),
                "achieved": curr_pose,
            }, 0.0, False, False, True

        move_s = 0.0
        ctx.clear_hover_state()
        ctx.size_measured_by_homography = False
        if ctx.scan_ticks_map is not None:
            scan_target = dict(ctx.scan_ticks_map)
            scan_target[6] = curr_g_tick
            if ctx.dry_arm is not None:
                mr_sc = ctx.dry_arm.move_to_ticks(scan_target)
                move_s = mr_sc.elapsed_s
                ctx.at_scan_pose = True
                ctx.last_blocked = False
            elif ctx.bus is not None:
                _, mr_sc = safe_move_to_preset(
                    ctx.bus,
                    curr_ticks,
                    scan_target,
                    abort_fn=ctx.abort_fn(),
                    enable_gravity_trim=True,
                    settle_after_s=0.14,
                )
                move_s = mr_sc.elapsed_s
                ctx.at_scan_pose = (not mr_sc.aborted) and (not mr_sc.blocked)
                ctx.last_blocked = bool(mr_sc.blocked)
        new_ticks = ctx.read_ticks_now()
        return {
            "ok": ctx.handeye_calib is not None,
            "calibrated": ctx.handeye_calib is not None,
            "at_scan_pose": ctx.at_scan_pose,
            "surface_z_mm": ctx.surface_z_mm,
            "holding": holding_live,
            "placed": ctx.placed_ok,
            "note": "已回到标定扫描位，下一帧将提供带 0..1000 网格的新画面。"
            if ctx.handeye_calib is not None
            else "尚未完成手眼标定，请使用 move_relative / move_to 视觉对准。",
            "achieved": kinematics.fk_ticks(new_ticks),
            "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
        }, round(move_s, 2), False, False, holding_live

    if tool_name == "place_here":
        place_h = float(args.get("place_height_mm", 28.0))
        ctx.at_scan_pose = False
        if ctx.dry_arm is not None:
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.last_blocked = False
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
            ctx.held_object_height_mm = None
            new_ticks = ctx.read_ticks_now()
            return {
                "ok": True,
                "dry_run": True,
                "placed": True,
                "holding": False,
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 0.9,
            }, 0.9, False, False, False
        if ctx.bus is None:
            return {"ok": False, "error": "place_here 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
        res_ph = execute_place_here(
            ctx.bus,
            curr_ticks,
            surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
            table_plane=ctx.table_plane,
            place_height_mm=place_h,
            abort_fn=ctx.abort_fn(),
        )
        ctx.last_blocked = bool(res_ph.get("blocked", False))
        if res_ph.get("ok"):
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
        return res_ph, float(res_ph.get("elapsed_s", 0.0)), False, False, False

    if tool_name == "go_home":
        if ctx.get_home_ticks is not None:
            raw_home = ctx.get_home_ticks()
            if not raw_home:
                return {
                    "ok": False,
                    "at_home": False,
                    "blocked": True,
                    "aborted": False,
                    "holding": holding_live,
                    "error": "尚未示教初始位姿，请先前往「主页 → 示教序列」示教并记录一次初始位姿后再执行安全归位。",
                    "achieved": curr_pose,
                }, 0.0, False, False, holding_live
            home_target = dict(raw_home)
        else:
            home_target = {**kinematics.SAFE_HOME_TICKS, 6: kinematics.gripper_open_tick()}
        if holding_live:
            home_target[6] = curr_g_tick
        ctx.at_scan_pose = False
        if ctx.dry_arm is not None:
            mr_h = ctx.dry_arm.move_to_ticks(home_target)
        else:
            assert ctx.bus is not None
            _, mr_h = safe_move_to_preset(
                ctx.bus, curr_ticks, home_target, abort_fn=ctx.abort_fn()
            )
        ctx.last_blocked = bool(mr_h.blocked)
        if not mr_h.aborted and not mr_h.blocked:
            ctx.at_home_after_task = True
        return {
            "ok": not mr_h.aborted,
            "at_home": not mr_h.aborted and not mr_h.blocked,
            "blocked": mr_h.blocked,
            "aborted": mr_h.aborted,
            "holding": holding_live,
            "achieved": mr_h.achieved_pose,
            "joints_deg": kinematics.joints_deg_from_ticks(mr_h.achieved_ticks),
        }, mr_h.elapsed_s, False, False, holding_live

    if tool_name == "hover_pixel":
        if ctx.handeye_calib is None:
            return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
        if ctx.dry_arm is None and not ctx.at_scan_pose and not ctx.has_initial_empty_scan:
            ctx.metrics.guardrail_blocks += 1
            return {
                "ok": False,
                "guardrail_blocked": True,
                "error": "当前未处于标定扫描位且缺少本阶段空爪扫描图，严禁直接对非扫描位画面做单应投影！请先调用 `scan_tabletop` 回到标定扫描位后再调用 `hover_pixel`。",
                "achieved": curr_pose,
            }, 0.0, False, False, ctx.last_holding
        clearance = float(args.get("height_above_table_mm", 95.0))
        obj_w = float(args.get("object_width_mm", 25.0))
        vlm_h_orig = float(args["object_height_mm"]) if args.get("object_height_mm") is not None else None
        obj_h_opt = vlm_h_orig
        u_init = float(args["u"])
        v_init = float(args["v"])
        u_use, v_use = u_init, v_init
        # 0ms 抢跑：刚进入 hover_pixel 即后台并行拉起放置点 3x 放大精读，与扫描 3D、悬停飞行、近距伺服和垂降抓物全程重叠
        if args.get("place_u") is not None and args.get("place_v") is not None:
            ctx.saved_place_uv = (round(float(args["place_u"]), 1), round(float(args["place_v"]), 1))
            ctx.saved_place_target_height_mm = (
                round(float(args["place_target_height_mm"]), 1)
                if args.get("place_target_height_mm") is not None
                else None
            )
            ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
            ctx.start_place_prefetch(
                ctx.saved_place_uv[0],
                ctx.saved_place_uv[1],
                str(args.get("why") or ""),
                target_height_mm=float(ctx.saved_place_target_height_mm or 0.0),
            )
        elif _extract_place_axis_uv(args) is not None:
            ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
        pick_refine_meta: dict[str, Any] | None = None
        has_axis_arg = all(args.get(k) is not None for k in ("axis_u1", "axis_v1", "axis_u2", "axis_v2"))
        explicit_off_center = bool(args.get("off_center_grasp"))
        # 若 VLM 报出物体网格跨度 (span_u, span_v)，先用标定单应矩阵实测物理尺寸校准，杜绝未知小物体被估大；
        # 若为斜放细长物或偏心重心抓点，仅截断估大，不让轴对齐外接框短边反向拉胖局部抓宽
        obj_w, obj_h_opt, footprint_meta = _fuse_homography_object_size(
            ctx.handeye_calib,
            u_init,
            v_init,
            args,
            obj_w,
            obj_h_opt,
            preserve_local_width=(has_axis_arg or explicit_off_center),
        )
        # 若当前机身配对深度双目相机可用且扫描位深度图有效，用真实 3D 点云实测高度与短边宽度覆盖 VLM 估值
        depth_target_meta: dict[str, Any] | None = None
        depth_measured_h: float | None = None
        if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
            depth_res = measure_scan_target_3d(
                ctx.scan_depth_frame,
                ctx.handeye_calib,
                u_init,
                v_init,
                span_u_norm=args.get("span_u"),
                span_v_norm=args.get("span_v"),
            )
            depth_target_meta = depth_res
            if depth_res.get("reliable"):
                d_h = float(depth_res["height_mm"])
                d_w = float(depth_res["width_mm"])
                if not _is_depth_height_plausible(d_h, footprint_meta, vlm_h_orig):
                    depth_res = {**depth_res, "reliable": False, "reason": "height_conflicts_with_footprint"}
                    depth_target_meta = depth_res
                else:
                    # 若单应跨度与深度宽度同时存在且深度被边缘遮挡显著压窄，避免把大物体预张口误收窄
                    if footprint_meta is not None and not (has_axis_arg or explicit_off_center):
                        fp_short = float(footprint_meta["short_mm"])
                        if d_w < fp_short * 0.72 and d_h > fp_short * 1.8:
                            d_w = max(d_w, fp_short * 0.90)
                    obj_h_opt = round(max(5.0, min(150.0, d_h)), 1)
                    if explicit_off_center:
                        # 偏心重心抓点：仅防局部宽度估大，不用整物聚类宽度拉胖局部抓宽
                        if d_w < obj_w:
                            obj_w = round(max(6.0, min(100.0, d_w)), 1)
                    else:
                        obj_w = round(max(6.0, min(100.0, d_w)), 1)
                    depth_measured_h = obj_h_opt
                    # 自动抬高悬停净空下限：兼顾防高物擦顶与 D405 72mm+ 黄金立体测距区
                    clearance = round(max(clearance, min(152.0, obj_h_opt + 46.0)), 1)
        # 立体物体视觉中心距桌面高度 h ≈ height/2（未传 height 时按宽度保守估计，上限 35mm）
        center_h = (obj_h_opt * 0.5) if obj_h_opt is not None else min(35.0, obj_w * 0.45)
        raw_tx0, raw_ty0, local_z0 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_init, v_init)
        tx0, ty0, _ = correct_ray_height_parallax(
            ctx.handeye_calib, raw_tx0, raw_ty0, local_z0, object_center_height_mm=center_h
        )
        off_center_grasp = _is_off_center_grasp(args, ctx.handeye_calib, tx0, ty0, center_h)
        # 抓空后重定位时，自动用扫描位原图做局部 4x 放大精读，将第二次定位锁定至 ±2mm 内（常规首抓零额外耗时）；
        # 若为有意偏心重心抓点，禁止几何中心精读把抓点拉回整物几何中点
        if (
            not off_center_grasp
            and ctx.consecutive_empty_grasps >= 1
            and ctx.dry_arm is None
            and ctx.scan_raw_primary
            and ctx.refine_pick_fn is not None
            and (obj_w <= 95.0 or (obj_h_opt is not None and obj_h_opt <= 95.0))
        ):
            pref_pick = ctx.refine_pick_fn(
                ctx.scan_raw_primary, u_init, v_init, str(args.get("why") or ""), object_width_mm=obj_w
            )
            if isinstance(pref_pick, dict):
                pick_refine_meta = pref_pick
                if pref_pick.get("ok"):
                    u_use = float(pref_pick["u"])
                    v_use = float(pref_pick["v"])
        raw_tx, raw_ty, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
        tx, ty, parallax_shift = correct_ray_height_parallax(
            ctx.handeye_calib, raw_tx, raw_ty, local_z, object_center_height_mm=center_h
        )
        reach_err = _workspace_reach_error(tx, ty, local_z)
        if reach_err is not None:
            return {
                "ok": False,
                "unreachable": True,
                "pixel_uv": [args["u"], args["v"]],
                "object_center_xy_mm": [tx, ty],
                "error": reach_err,
                "achieved": curr_pose,
            }, 0.0, False, False, False

        roll_val, auto_roll_meta = _resolve_auto_grasp_roll(
            ctx,
            args,
            target_x_mm=tx,
            target_y_mm=ty,
            target_z_mm=local_z + clearance,
            center_height_mm=center_h,
            curr_ticks=curr_ticks,
        )
        ctx.at_scan_pose = False
        ctx.placed_ok = False
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.held_object_width_mm = obj_w
        ctx.held_object_height_mm = float(obj_h_opt) if obj_h_opt is not None else float(args.get("object_height_mm", 35.0))
        ctx.depth_measured_height_mm = depth_measured_h
        ctx.pending_off_center_grasp = off_center_grasp
        if auto_roll_meta is not None and float(auto_roll_meta.get("axis_len_mm", 0.0)) >= 25.0:
            ctx.pending_pick_axis_world_xy = (
                float(auto_roll_meta["axis_dx_mm"]),
                float(auto_roll_meta["axis_dy_mm"]),
            )
            ctx.pending_pick_length_mm = float(auto_roll_meta["axis_len_mm"])
        else:
            ctx.pending_pick_axis_world_xy = None
            ctx.pending_pick_length_mm = None
        ctx.size_measured_by_homography = (footprint_meta is not None) or bool(
            depth_target_meta and depth_target_meta.get("reliable")
        )
        if ctx.dry_arm is not None:
            open_span_mm = kinematics.estimate_jaw_opening_mm(kinematics.gripper_open_tick())
            dry_clear = compute_fixed_jaw_clearance_mm(obj_w, open_span_mm)
            cmd_x, cmd_y, jaw_shift = kinematics.compensate_single_jaw_xy(
                tx, ty, local_z + clearance, object_width_mm=obj_w, pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks, clearance_mm=dry_clear
            )
            ctx.last_hover_target_xy = (cmd_x, cmd_y)
            sol_h, err_h, msg_h = kinematics.solve_ik_flexible_pitch(
                cmd_x, cmd_y, local_z + clearance, preferred_pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks
            )
            if sol_h is None or err_h > 6.0:
                return {
                    "ok": False,
                    "dry_run": True,
                    "unreachable": True,
                    "pixel_uv": [args["u"], args["v"]],
                    "object_center_xy_mm": [tx, ty],
                    "target_xy_mm": [cmd_x, cmd_y],
                    "error": msg_h if sol_h is None else f"悬停逆解误差过大 ({err_h:.1f}mm)",
                    "achieved": curr_pose,
                }, 0.0, False, False, False
            ctx.dry_arm.move_to_ticks({**curr_ticks, **sol_h, 6: kinematics.gripper_open_tick()})
            new_ticks = ctx.read_ticks_now()
            out_dry: dict[str, Any] = {
                "ok": True,
                "dry_run": True,
                "pixel_uv": [args["u"], args["v"]],
                "object_center_xy_mm": [tx, ty],
                "parallax_shift_mm": [parallax_shift[0], parallax_shift[1]],
                "target_xy_mm": [cmd_x, cmd_y],
                "jaw_shift_mm": [jaw_shift[0], jaw_shift[1]],
                "roll_deg": roll_val,
                "local_table_z_mm": local_z,
                "hover_z_mm": round(local_z + clearance, 1),
                "achieved": kinematics.fk_ticks(new_ticks),
            }
            if auto_roll_meta is not None:
                out_dry["auto_roll"] = auto_roll_meta
            return out_dry, 0.8, False, False, False
        if ctx.bus is None:
            return {"ok": False, "error": "hover_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
        hover_corridor_obs = 0.0
        if ctx.elevation_map is not None:
            try:
                hover_corridor_obs = float(
                    ctx.elevation_map.query_corridor_max_z(
                        (curr_pose["x_mm"], curr_pose["y_mm"]), (tx, ty), half_width_mm=34.0
                    )
                )
            except Exception:
                hover_corridor_obs = 0.0
        res_h = execute_hover_xy(
            ctx.bus,
            curr_ticks,
            target_x_mm=tx,
            target_y_mm=ty,
            surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
            table_plane=ctx.table_plane,
            hover_clearance_mm=clearance,
            object_width_mm=obj_w,
            roll_deg=roll_val,
            open_gripper=True,
            corridor_obstacle_z_mm=hover_corridor_obs if hover_corridor_obs > 15.0 else None,
            abort_fn=ctx.abort_fn(),
        )
        if hover_corridor_obs > 15.0:
            res_h["corridor_obstacle_z_mm"] = hover_corridor_obs
        res_h["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
        res_h["parallax_shift_mm"] = [parallax_shift[0], parallax_shift[1]]
        res_h["roll_deg"] = roll_val
        if footprint_meta is not None:
            res_h["homography_footprint_mm"] = footprint_meta
        if depth_target_meta is not None:
            res_h["depth_3d_measure"] = depth_target_meta
            res_h["depth_measured"] = bool(depth_target_meta.get("reliable"))
        if pick_refine_meta is not None:
            if pick_refine_meta.get("ok"):
                res_h["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
                res_h["pick_refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
            res_h["pick_refine_status"] = str(pick_refine_meta.get("status") or "fallback")
        if auto_roll_meta is not None:
            res_h["auto_roll"] = auto_roll_meta
        raw_tgt = res_h.get("target_xy_mm")
        ctx.last_hover_target_xy = (
            (float(raw_tgt[0]), float(raw_tgt[1]))
            if res_h.get("ok") and isinstance(raw_tgt, (list, tuple)) and len(raw_tgt) == 2
            else None
        )
        ctx.last_blocked = bool(res_h.get("blocked", False))
        ctx.hover_depth_frame = None
        ctx.hover_3d_refinement = None
        ctx.last_pick_obj_xy_mm = (tx, ty)

        # 阶段 2：悬停 7-15cm 黄金区自动近距 3D 精对准（零 VLM 延迟），自动锁真实质心、尺寸与细长物主轴 roll_deg
        if res_h.get("ok") and not res_h.get("aborted") and ctx.primary_camera:
            try:
                from so101.hardware.camera_hub import camera_hub as _cam_hub
                from so101.hardware.depth_cam import depth_hub as _dep_hub

                _, cw, ch, crot = _cam_hub.get_camera_params_for_device(ctx.primary_camera)
                h_dframe = _dep_hub.capture_for_rgb(
                    ctx.primary_camera,
                    width=cw,
                    height=ch,
                    rotate=crot,
                    min_timestamp=time.monotonic(),
                    timeout_s=0.8,
                    temporal_frames=2,
                )
                if h_dframe is not None:
                    ctx.hover_depth_frame = h_dframe
                    hover_ticks_now = ctx.read_ticks_now()
                    h3d = analyze_hover_target_3d(
                        h_dframe,
                        hover_ticks_now,
                        ctx.handeye_calib,
                        (tx, ty),
                        preferred_roll_deg=roll_val,
                        expected_obj_height_mm=obj_h_opt,
                        off_center_grasp=off_center_grasp,
                    )
                    if h3d.get("reliable") and not _is_depth_height_plausible(
                        float(h3d.get("height_mm", 0.0)), footprint_meta, vlm_h_orig
                    ):
                        h3d = {**h3d, "reliable": False, "reason": "height_conflicts_with_footprint"}
                    res_h["hover_3d_servo"] = h3d
                    if not h3d.get("reliable"):
                        # 悬停 3D 检出异常/与脚印冲突时同步清空扫描期物高保护，防止错误高度带入下探
                        if h3d.get("reason") in (
                            "height_exceeds_tip_z",
                            "height_conflicts_with_footprint",
                            "no_hover_foreground",
                            "too_few_cluster_points",
                        ):
                            ctx.depth_measured_height_mm = None
                    elif float(h3d.get("delta_norm_mm", 999.0)) <= 36.0:
                        delta_norm_h3 = float(h3d.get("delta_norm_mm", 999.0))
                        # 悬停位 5 点手眼单应中心已达 ±2mm 精度；T_wrist_cam 经扫描位推导在悬停大俯仰角下存在系统性 XY 偏置，
                        # 因此保持单应中心 (tx, ty) 不被拉偏，专注采纳 D405 精准的 3D 物高、物宽、自动 roll_deg 与前景在位确认
                        ref_cx, ref_cy = tx, ty
                        h3d["xy_shift_applied"] = False
                        ref_w = float(h3d["width_mm"])
                        ref_h = float(h3d["height_mm"])
                        # 偏心重心抓点：若局部 3D 宽度明显大于 VLM 局部抓宽，保留更紧致的局部抓宽，避免拉宽偏位
                        if off_center_grasp and ref_w > obj_w * 1.30 + 6.0:
                            ref_w = obj_w
                            h3d["width_mm"] = ref_w
                        # 悬停 3D 宽度与单应脚印交叉保护：若悬停宽度明显虚胖，优先回落至单应短边
                        if footprint_meta is not None and not off_center_grasp:
                            fp_long = float(footprint_meta["long_mm"])
                            fp_short = float(footprint_meta["short_mm"])
                            if ref_w > fp_long * 1.25 + 8.0:
                                ref_w = round(max(fp_short, min(ref_w, fp_long)), 1)
                                h3d["width_mm"] = ref_w
                        ref_roll = float(h3d["recommended_roll_deg"]) if h3d.get("recommended_roll_deg") is not None else roll_val
                        open_span_now = kinematics.estimate_jaw_opening_mm(kinematics.gripper_open_tick())
                        ref_clear = compute_fixed_jaw_clearance_mm(ref_w, open_span_now)
                        ref_tx, ref_ty, _ = kinematics.compensate_single_jaw_xy(
                            ref_cx,
                            ref_cy,
                            float(res_h.get("hover_z_mm", local_z + clearance)),
                            object_width_mm=ref_w,
                            pitch_deg=90.0,
                            roll_deg=ref_roll,
                            seed_ticks=hover_ticks_now,
                            clearance_mm=ref_clear,
                        )
                        if _workspace_reach_error(ref_tx, ref_ty) is None:
                            ctx.last_hover_target_xy = (ref_tx, ref_ty)
                            ctx.last_pick_obj_xy_mm = (ref_cx, ref_cy)
                            ctx.held_object_width_mm = ref_w
                            ctx.held_object_height_mm = ref_h
                            ctx.depth_measured_height_mm = ref_h
                            ctx.size_measured_by_homography = True
                            ctx.hover_3d_refinement = {
                                **h3d,
                                "refined_target_xy_mm": [round(ref_tx, 1), round(ref_ty, 1)],
                                "refined_roll_deg": ref_roll,
                            }
                            # D405 高置信 3D 锁定：直接无缝垂降抓取（若携带 place_height_mm 则一并接力投放），省去整轮 3~5s VLM 悬停复核！
                            auto_descend_ok = (
                                args.get("auto_descend", True) is not False
                                and not off_center_grasp
                                and ctx.consecutive_empty_grasps == 0
                                and not res_h.get("blocked")
                                and not ctx.abort_fn()()
                                and float(h3d.get("valid_ratio", 0.0)) >= 0.45
                                and int(h3d.get("fg_points", 0)) >= 120
                                and delta_norm_h3 <= 34.0
                                and 8.0 <= ref_h <= 115.0
                                and 8.0 <= ref_w <= 82.0
                                and not bool(h3d.get("is_hollow_container"))
                            )
                            if auto_descend_ok:
                                auto_dp_args: dict[str, Any] = {
                                    "object_height_mm": ref_h,
                                    "why": "D405高置信3D锁定自动垂降抓取",
                                    "_fast_approach": True,
                                }
                                if args.get("place_height_mm") is not None:
                                    auto_dp_args["place_height_mm"] = float(args["place_height_mm"])
                                    if args.get("place_target_height_mm") is not None:
                                        auto_dp_args["place_target_height_mm"] = float(args["place_target_height_mm"])
                                elif ctx.saved_place_uv is not None:
                                    # 若 VLM 已在首步给出 place_u/v（非罩盖/堆叠），自动依据口沿高度与 D405 实测物高推导安全释放高度，直接 1 步接力投放省去 S2 往返！
                                    active_instr_h = ctx.active_instruction or ctx.spec.instruction
                                    if not _COVER_OR_STACK_RE.search(active_instr_h):
                                        est_rim_h = float(ctx.saved_place_target_height_mm or 0.0)
                                        if ctx.scan_depth_frame is not None and ctx.handeye_calib is not None:
                                            rim_auto = measure_container_rim_3d(
                                                ctx.scan_depth_frame,
                                                ctx.handeye_calib,
                                                ctx.saved_place_uv[0],
                                                ctx.saved_place_uv[1],
                                            )
                                            if rim_auto.get("reliable") and rim_auto.get("is_elevated"):
                                                r_h = float(rim_auto["rim_height_mm"])
                                                if est_rim_h <= 5.0 and r_h >= 18.0:
                                                    est_rim_h = r_h
                                                elif est_rim_h > 5.0 and abs(r_h - est_rim_h) <= 30.0:
                                                    est_rim_h = r_h
                                        if est_rim_h >= 15.0:
                                            auto_place_h = round(min(170.0, max(est_rim_h + 26.0, est_rim_h + ref_h * 0.55)), 1)
                                            auto_dp_args["place_height_mm"] = auto_place_h
                                            auto_dp_args["place_target_height_mm"] = round(est_rim_h, 1)
                                        elif not _CONTAINER_INSTR_RE.search(active_instr_h):
                                            auto_place_h = round(max(18.0, min(65.0, ref_h * 0.55 + 6.0)), 1)
                                            auto_dp_args["place_height_mm"] = auto_place_h
                                            auto_dp_args["place_target_height_mm"] = 0.0
                                dp_out, dp_move_s, dp_done, dp_succ, dp_hold = dispatch_tool_call(
                                    ctx, "descend_and_pick", auto_dp_args, hover_ticks_now
                                )
                                h_s = float(res_h.get("elapsed_s", 0.0))
                                merged_out = {
                                    **res_h,
                                    **dp_out,
                                    "auto_descend": True,
                                    "hover_elapsed_s": round(h_s, 2),
                                    "elapsed_s": round(h_s + float(dp_move_s), 2),
                                }
                                return merged_out, round(h_s + float(dp_move_s), 2), dp_done, dp_succ, dp_hold
            except Exception as exc:
                logger.debug("悬停近距 3D 精对准跳过: %s", exc)
            # 兜底极速闭环：若悬停镜头过近触发盲区/无前景，但扫描位 D405 已高置信实测目标 3D 尺寸且 5 点单应已居中，直接自动垂降抓取（不白等 S2）
            if (
                args.get("auto_descend", True) is not False
                and not off_center_grasp
                and ctx.consecutive_empty_grasps == 0
                and not res_h.get("blocked")
                and not ctx.abort_fn()()
                and isinstance(depth_target_meta, dict)
                and depth_target_meta.get("reliable")
                and float(depth_target_meta.get("valid_ratio", 0.0)) >= 0.65
                and int(depth_target_meta.get("fg_points", 0)) >= 500
                and obj_h_opt is not None
                and 8.0 <= float(obj_h_opt) <= 115.0
                and 8.0 <= float(obj_w) <= 82.0
                and isinstance(res_h.get("hover_3d_servo"), dict)
                and res_h["hover_3d_servo"].get("reason") in ("no_hover_foreground", "inside_min_stereo_range")
            ):
                scan_ref_h = float(obj_h_opt)
                ctx.depth_measured_height_mm = scan_ref_h
                auto_dp_args_fb: dict[str, Any] = {
                    "object_height_mm": scan_ref_h,
                    "why": "扫描位D405高置信锁定自动垂降抓取",
                    "_fast_approach": True,
                }
                if args.get("place_height_mm") is not None:
                    auto_dp_args_fb["place_height_mm"] = float(args["place_height_mm"])
                    if args.get("place_target_height_mm") is not None:
                        auto_dp_args_fb["place_target_height_mm"] = float(args["place_target_height_mm"])
                elif ctx.saved_place_uv is not None:
                    active_instr_fb = ctx.active_instruction or ctx.spec.instruction
                    if not _COVER_OR_STACK_RE.search(active_instr_fb):
                        est_rim_fb = float(ctx.saved_place_target_height_mm or 0.0)
                        if ctx.scan_depth_frame is not None and ctx.handeye_calib is not None:
                            rim_fb = measure_container_rim_3d(
                                ctx.scan_depth_frame,
                                ctx.handeye_calib,
                                ctx.saved_place_uv[0],
                                ctx.saved_place_uv[1],
                            )
                            if rim_fb.get("reliable") and rim_fb.get("is_elevated"):
                                r_h = float(rim_fb["rim_height_mm"])
                                if est_rim_fb <= 5.0 and r_h >= 18.0:
                                    est_rim_fb = r_h
                                elif est_rim_fb > 5.0 and abs(r_h - est_rim_fb) <= 30.0:
                                    est_rim_fb = r_h
                        if est_rim_fb >= 15.0:
                            auto_dp_args_fb["place_height_mm"] = round(min(170.0, max(est_rim_fb + 26.0, est_rim_fb + scan_ref_h * 0.55)), 1)
                            auto_dp_args_fb["place_target_height_mm"] = round(est_rim_fb, 1)
                        elif not _CONTAINER_INSTR_RE.search(active_instr_fb):
                            auto_dp_args_fb["place_height_mm"] = round(max(18.0, min(65.0, scan_ref_h * 0.55 + 6.0)), 1)
                            auto_dp_args_fb["place_target_height_mm"] = 0.0
                hover_ticks_fb = ctx.read_ticks_now()
                dp_out, dp_move_s, dp_done, dp_succ, dp_hold = dispatch_tool_call(
                    ctx, "descend_and_pick", auto_dp_args_fb, hover_ticks_fb
                )
                h_s = float(res_h.get("elapsed_s", 0.0))
                merged_fb = {
                    **res_h,
                    **dp_out,
                    "auto_descend": True,
                    "auto_descend_source": "scan_3d_verified",
                    "hover_elapsed_s": round(h_s, 2),
                    "elapsed_s": round(h_s + float(dp_move_s), 2),
                }
                return merged_fb, round(h_s + float(dp_move_s), 2), dp_done, dp_succ, dp_hold
        return res_h, float(res_h.get("elapsed_s", 0.0)), False, False, False

    if tool_name == "descend_and_pick":
        surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
        obj_h = float(args.get("object_height_mm", 25.0))
        eff_obj_h = obj_h
        auto_lowered_h: float | None = None
        depth_guarded_h: float | None = None
        depth_h_ref = ctx.depth_measured_height_mm
        ctx.depth_measured_height_mm = None
        # 若上步已通过 D405 双目深度可靠实测物体高度，且未处于抓空降深重试，同时防御 VLM 大幅估高与大幅估低
        if (
            depth_h_ref is not None
            and ctx.consecutive_empty_grasps == 0
            and (
                eff_obj_h > depth_h_ref * 1.35 + 5.0
                or eff_obj_h < depth_h_ref * 0.65 - 5.0
            )
        ):
            eff_obj_h = round(depth_h_ref, 1)
            depth_guarded_h = eff_obj_h
        # 纯单目回退：若上步通过标定单应矩阵实测物理尺寸，防止下探时 VLM 再次大幅估高导致擦顶
        elif (
            ctx.size_measured_by_homography
            and ctx.held_object_height_mm is not None
            and eff_obj_h > ctx.held_object_height_mm * 1.45 + 6.0
        ):
            eff_obj_h = round(ctx.held_object_height_mm, 1)
            auto_lowered_h = eff_obj_h
        # 小物品抓空自动降深兜底：若上次未触桌抓空且本步仍重复过高估算高度，自动温和降深 38%，防指尖反复擦过小果/小块顶部
        if (
            ctx.consecutive_empty_grasps >= 1
            and not ctx.last_descent_contact
            and ctx.last_grasp_height_mm is not None
            and obj_h >= max(24.0, ctx.last_grasp_height_mm - 3.0)
        ):
            eff_obj_h = max(12.0, round(min(eff_obj_h, ctx.last_grasp_height_mm) * 0.62, 1))
            auto_lowered_h = eff_obj_h
        hover_ref_meta = ctx.hover_3d_refinement
        ctx.hover_3d_refinement = None
        if args.get("roll_deg") is not None:
            roll_opt = float(args["roll_deg"])
        elif isinstance(hover_ref_meta, dict) and hover_ref_meta.get("recommended_roll_deg") is not None:
            roll_opt = float(hover_ref_meta["recommended_roll_deg"])
        else:
            roll_opt = None
        place_h_opt = float(args["place_height_mm"]) if args.get("place_height_mm") is not None else None
        hover_tgt_xy = ctx.last_hover_target_xy
        ctx.last_hover_target_xy = None
        if args.get("place_u") is not None and args.get("place_v") is not None:
            new_pu = round(float(args["place_u"]), 1)
            new_pv = round(float(args["place_v"]), 1)
            prev_uv = ctx.saved_place_uv
            ctx.saved_place_uv = (new_pu, new_pv)
            if args.get("place_target_height_mm") is not None:
                ctx.saved_place_target_height_mm = round(float(args["place_target_height_mm"]), 1)
            elif prev_uv is not None and (abs(prev_uv[0] - new_pu) > 45.0 or abs(prev_uv[1] - new_pv) > 45.0):
                ctx.saved_place_target_height_mm = None
            if _extract_place_axis_uv(args) is not None:
                ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
            elif prev_uv is not None and (abs(prev_uv[0] - new_pu) > 45.0 or abs(prev_uv[1] - new_pv) > 45.0):
                ctx.saved_place_axis_uv = None
            pref_cur = ctx._place_prefetch
            if isinstance(pref_cur, dict) and (
                abs(float(pref_cur["u0"]) - new_pu) > 45.0 or abs(float(pref_cur["v0"]) - new_pv) > 45.0
            ):
                ctx._place_prefetch = None
        elif _extract_place_axis_uv(args) is not None:
            ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
        can_chain_place = bool(
            place_h_opt is not None
            and ctx.saved_place_uv is not None
            and ctx.handeye_calib is not None
        )
        abort_ev = ctx.abort_event or state.abort_event
        ctx.at_scan_pose = False
        ctx.placed_ok = False
        if ctx.dry_arm is not None:
            ctx.ever_held = True
            ctx.last_blocked = False
            _record_held_axis_from_grasp(ctx, ctx.read_ticks_now(), hover_ref_meta=hover_ref_meta)
            if can_chain_place:
                assert ctx.saved_place_uv is not None and ctx.handeye_calib is not None and place_h_opt is not None
                u_pl, v_pl = ctx.saved_place_uv
                dx, dy, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_pl, v_pl)
                dry_place_target_h = float(
                    args.get("place_target_height_mm")
                    if args.get("place_target_height_mm") is not None
                    else (ctx.saved_place_target_height_mm or 0.0)
                )
                dry_place_roll, dry_tip_drop, dry_place_align = _resolve_auto_place_roll(
                    ctx,
                    args,
                    place_x_mm=dx,
                    place_y_mm=dy,
                    place_z_mm=local_z + float(place_h_opt),
                    place_target_height_mm=dry_place_target_h,
                    curr_ticks=ctx.read_ticks_now(),
                )
                ctx.placed_ok = True
                ctx.close_commanded = False
                ctx.last_holding = False
                ctx.clear_held_object_state()
                ctx.saved_place_axis_uv = None
                new_ticks = ctx.read_ticks_now()
                out_dp_dry: dict[str, Any] = {
                    "ok": True,
                    "dry_run": True,
                    "holding": False,
                    "placed": True,
                    "chained_place": True,
                    "object_height_mm": obj_h,
                    "pixel_uv": [u_pl, v_pl],
                    "placed_xy_mm": [dx, dy],
                    "local_table_z_mm": local_z,
                    "achieved": kinematics.fk_ticks(new_ticks),
                    "elapsed_s": 1.6,
                }
                if dry_place_align is not None:
                    out_dp_dry["place_align"] = dry_place_align
                    if dry_place_roll is not None:
                        out_dp_dry["roll_deg"] = dry_place_roll
                    if dry_tip_drop > 0.0:
                        out_dp_dry["shaft_tip_drop_mm"] = dry_tip_drop
                return out_dp_dry, 1.6, False, False, False
            ctx.close_commanded = True
            ctx.last_holding = True
            new_ticks = ctx.read_ticks_now()
            return {
                "ok": True,
                "dry_run": True,
                "holding": True,
                "object_height_mm": obj_h,
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 0.9,
            }, 0.9, False, False, True
        if ctx.bus is None:
            return {"ok": False, "error": "descend_and_pick 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
        # 抓放无缝接力时一次直爬至越障净空高度，避免先停在 95mm 再二次爬升到 160mm 导致停顿
        chain_lift_clearance = 95.0
        if can_chain_place and place_h_opt is not None:
            est_w = float(ctx.held_object_width_mm or 25.0)
            est_prot = max(15.0, est_w * 0.50, eff_obj_h * 0.58)
            chain_lift_clearance = min(180.0, max(95.0, float(place_h_opt) + est_prot + 42.0))
        res_dp = execute_descend_and_pick(
            ctx.bus,
            curr_ticks,
            surface_z_mm=surface_z_val,
            table_plane=ctx.table_plane,
            object_height_mm=eff_obj_h,
            object_width_mm=ctx.held_object_width_mm,
            roll_deg=roll_opt,
            lift_clearance_mm=chain_lift_clearance,
            settle_after_lift_s=0.0 if can_chain_place else 0.14,
            target_xy_mm=hover_tgt_xy,
            max_target_xy_shift_mm=28.0 if hover_ref_meta is not None else 12.0,
            fast_approach=bool(args.get("_fast_approach") or (depth_h_ref is not None)),
            abort_fn=abort_ev.is_set,
        )
        if auto_lowered_h is not None:
            res_dp["auto_lowered_object_height_mm"] = auto_lowered_h
        if depth_guarded_h is not None:
            res_dp["depth_guarded_object_height_mm"] = depth_guarded_h
        ctx.last_holding = bool(res_dp.get("holding", False))
        ctx.close_commanded = ctx.last_holding
        if ctx.last_holding and res_dp.get("gripper_tick") is not None:
            # 夹稳后用 6 号舵机实时编码器实测宽度覆盖 VLM 预估宽度，消除放置补偿的估算偏差
            ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_dp["gripper_tick"]))
            ctx.held_object_height_mm = eff_obj_h
            _record_held_axis_from_grasp(ctx, ctx.read_ticks_now(), hover_ref_meta=hover_ref_meta)
            ctx.consecutive_empty_grasps = 0
            ctx.last_grasp_height_mm = None
            ctx.last_descent_contact = False
        elif not ctx.last_holding:
            # 抓空重试若未重新 hover_pixel，保留已测物宽以维持自适应预张口，仅清高度避免干扰自动降深逻辑
            ctx.held_object_height_mm = None
            if not res_dp.get("aborted") and not res_dp.get("unreachable"):
                ctx.consecutive_empty_grasps += 1
                ctx.last_grasp_height_mm = eff_obj_h
                ctx.last_descent_contact = bool(res_dp.get("descent_contact", False))
                # 抓空未挪动时保留原标定悬停 XY，避免连续重抓因轻微机械欠程累积漂移
                if hover_tgt_xy is not None:
                    ctx.last_hover_target_xy = hover_tgt_xy
        ctx.ever_held = ctx.ever_held or ctx.last_holding
        ctx.last_blocked = bool(res_dp.get("blocked", False))
        total_elapsed = float(res_dp.get("elapsed_s", 0.0))

        # 抓放无缝接力：抬升二次持物复核通过后零等待立即起飞，后台 3x 精读若仍在跑则与水平飞行完全并行重叠！
        if can_chain_place and ctx.last_holding and not res_dp.get("aborted") and not abort_ev.is_set():
            assert ctx.saved_place_uv is not None and ctx.handeye_calib is not None and place_h_opt is not None
            u_init, v_init = ctx.saved_place_uv
            u_use, v_use = u_init, v_init
            eff_w_est = float(ctx.held_object_width_mm or 30.0)
            active_instr = ctx.active_instruction or ctx.spec.instruction
            is_container_instr = bool(_CONTAINER_INSTR_RE.search(active_instr))
            if args.get("place_target_height_mm") is not None:
                place_target_h = float(args["place_target_height_mm"])
            elif ctx.saved_place_target_height_mm is not None:
                place_target_h = float(ctx.saved_place_target_height_mm)
            elif is_container_instr and place_h_opt >= 65.0:
                # 兜底：若模型未显式传 place_target_height_mm，按释放指尖高度扣除被夹物突出高度反推容器口沿高度
                place_target_h = round(max(0.0, place_h_opt - max(25.0, eff_w_est * 0.55)), 1)
            else:
                place_target_h = 0.0

            depth_rim_meta: dict[str, Any] | None = None
            eff_place_h_chain = float(place_h_opt)
            if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
                depth_rim_meta = measure_container_rim_3d(ctx.scan_depth_frame, ctx.handeye_calib, u_init, v_init)
                if depth_rim_meta.get("reliable"):
                    if depth_rim_meta.get("is_elevated"):
                        rim_h = float(depth_rim_meta["rim_height_mm"])
                        if (
                            args.get("place_target_height_mm") is None
                            and ctx.saved_place_target_height_mm is None
                        ) or (
                            float(depth_rim_meta.get("valid_ratio", 0.0)) >= 0.45
                            and abs(place_target_h - rim_h) > 12.0
                        ):
                            place_target_h = rim_h
                        min_safe_drop = round(rim_h + max(15.0, min(35.0, eff_w_est * 0.45)), 1)
                        if eff_place_h_chain < min_safe_drop:
                            eff_place_h_chain = min_safe_drop
                    elif not is_container_instr and float(depth_rim_meta.get("valid_ratio", 0.0)) >= 0.55:
                        place_target_h = 0.0

            # 非阻塞检查精读是否已就绪；若尚未完成不原地发呆，立即向初估点起飞，高空抵达后再收口精读结果
            ready_now, refine_meta = ctx.peek_place_pixel(u_init, v_init, target_height_mm=place_target_h)
            refine_cb: Callable[[], tuple[float, float, dict[str, Any] | None] | None] | None = None
            if ready_now and isinstance(refine_meta, dict) and refine_meta.get("ok"):
                u_use = float(refine_meta["u"])
                v_use = float(refine_meta["v"])
            elif not ready_now and ctx.dry_arm is None and ctx.scan_raw_primary and ctx.refine_pixel_fn is not None:
                # 若尚未触发预取（如 descend_and_pick 才传 place_u/v），立即后台启动与飞行并行
                if ctx._place_prefetch is None:
                    ctx.start_place_prefetch(
                        u_init, v_init, str(args.get("why") or ""), target_height_mm=place_target_h
                    )
                calib_ref = ctx.handeye_calib

                def _late_refine_cb() -> tuple[float, float, dict[str, Any] | None] | None:
                    late_res = ctx.resolve_place_pixel(
                        u_init,
                        v_init,
                        str(args.get("why") or ""),
                        target_height_mm=place_target_h,
                        max_wait_s=0.55,
                    )
                    if isinstance(late_res, dict) and late_res.get("ok"):
                        lu, lv = float(late_res["u"]), float(late_res["v"])
                        r_dx, r_dy, r_lz = norm_pixel_to_robot_xyz(calib_ref, lu, lv)
                        c_dx, c_dy, c_par = correct_ray_height_parallax(
                            calib_ref, r_dx, r_dy, r_lz, object_center_height_mm=place_target_h
                        )
                        if _workspace_reach_error(c_dx, c_dy) is None:
                            late_res["_parallax"] = c_par
                            return c_dx, c_dy, late_res
                    return None

                refine_cb = _late_refine_cb

            if not abort_ev.is_set():
                raw_dx, raw_dy, local_z_pl = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
                dx, dy, place_parallax = correct_ray_height_parallax(
                    ctx.handeye_calib,
                    raw_dx,
                    raw_dy,
                    local_z_pl,
                    object_center_height_mm=place_target_h,
                )
                if _workspace_reach_error(dx, dy) is None:
                    post_pick_ticks = ctx.read_ticks_now()
                    fuse_scan = ctx.scan_ticks_map if ctx.next_subtask_needs_rescan else None
                    chain_cur_pose = kinematics.fk_ticks(post_pick_ticks)
                    chain_corridor_obs = 0.0
                    if ctx.elevation_map is not None:
                        try:
                            chain_corridor_obs = float(
                                ctx.elevation_map.query_corridor_max_z(
                                    (chain_cur_pose["x_mm"], chain_cur_pose["y_mm"]),
                                    (dx, dy),
                                    half_width_mm=max(36.0, eff_w_est * 0.65 + 14.0),
                                )
                            )
                        except Exception:
                            chain_corridor_obs = 0.0
                    chain_place_roll, chain_tip_drop, chain_place_align = _resolve_auto_place_roll(
                        ctx,
                        args,
                        place_x_mm=dx,
                        place_y_mm=dy,
                        place_z_mm=local_z_pl + eff_place_h_chain,
                        place_target_height_mm=place_target_h,
                        curr_ticks=post_pick_ticks,
                    )
                    res_pl = execute_place_xy(
                        ctx.bus,
                        post_pick_ticks,
                        place_x_mm=dx,
                        place_y_mm=dy,
                        surface_z_mm=surface_z_val,
                        table_plane=ctx.table_plane,
                        place_height_mm=eff_place_h_chain,
                        held_width_mm=ctx.held_object_width_mm,
                        held_height_mm=ctx.held_object_height_mm,
                        shaft_tip_drop_mm=chain_tip_drop,
                        target_height_mm=place_target_h,
                        roll_deg=chain_place_roll,
                        abort_fn=abort_ev.is_set,
                        refine_xy_callback=refine_cb,
                        post_release_scan_ticks=fuse_scan,
                        corridor_obstacle_z_mm=chain_corridor_obs if chain_corridor_obs > 15.0 else None,
                    )
                    if chain_place_align is not None:
                        res_pl["place_align"] = chain_place_align
                    if chain_corridor_obs > 15.0:
                        res_pl["corridor_obstacle_z_mm"] = chain_corridor_obs
                    late_meta = res_pl.pop("_late_refine_meta", None)
                    if isinstance(late_meta, dict) and late_meta.get("ok"):
                        refine_meta = late_meta
                        u_use = float(late_meta["u"])
                        v_use = float(late_meta["v"])
                        if "_parallax" in late_meta:
                            place_parallax = late_meta.pop("_parallax")
                    total_elapsed = round(total_elapsed + float(res_pl.get("elapsed_s", 0.0)), 2)
                    res_pl["chained_place"] = True
                    res_pl["pick_grasp_z_mm"] = res_dp.get("grasp_z_mm")
                    res_pl["pick_gripper_tick"] = res_dp.get("gripper_tick")
                    res_pl["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
                    res_pl["place_target_height_mm"] = round(place_target_h, 1)
                    res_pl["place_parallax_shift_mm"] = [place_parallax[0], place_parallax[1]]
                    if depth_rim_meta is not None:
                        res_pl["depth_rim_3d"] = depth_rim_meta
                    res_pl["elapsed_s"] = total_elapsed
                    if res_pl.get("ok"):
                        res_pl["reason"] = "已稳稳夹起物体并无缝接力投放到目标位置（placed=true，松爪抬离后当前为空爪状态，请确认画面落位后立即调用 done）"
                    if isinstance(refine_meta, dict) and refine_meta.get("ok"):
                        res_pl["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
                        res_pl["refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
                        res_pl["refine_status"] = str(refine_meta.get("status") or "ok")
                        res_pl["refine_latency_ms"] = int(refine_meta.get("latency_ms", 0))
                        res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                        res_pl["refine_prefetched"] = bool(refine_meta.get("prefetched", False))
                        if refine_meta.get("why"):
                            res_pl["refine_why"] = str(refine_meta["why"])
                    elif isinstance(refine_meta, dict):
                        res_pl["refine_status"] = str(refine_meta.get("status") or "fallback")
                        res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                        if refine_meta.get("latency_ms") is not None:
                            res_pl["refine_latency_ms"] = int(refine_meta["latency_ms"])
                    ctx.last_blocked = ctx.last_blocked or bool(res_pl.get("blocked", False))
                    if res_pl.get("ok"):
                        ctx.placed_ok = True
                        ctx.close_commanded = False
                        ctx.last_holding = False
                        ctx.clear_held_object_state()
                        ctx.saved_place_axis_uv = None
                        if res_pl.get("at_scan_pose"):
                            ctx.at_scan_pose = True
                            ctx.has_initial_empty_scan = True
                    else:
                        ctx.last_holding = bool(res_pl.get("holding", True))
                        ctx.close_commanded = ctx.last_holding
                    return res_pl, total_elapsed, False, False, ctx.last_holding

        return res_dp, total_elapsed, False, False, ctx.last_holding

    if tool_name == "pick_pixel":
        if ctx.handeye_calib is None:
            return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
        if ctx.dry_arm is None and not ctx.at_scan_pose and not ctx.has_initial_empty_scan:
            ctx.metrics.guardrail_blocks += 1
            return {
                "ok": False,
                "guardrail_blocked": True,
                "error": "当前未处于标定扫描位且缺少本阶段空爪扫描图，严禁直接对非扫描位画面做单应投影！请先调用 `scan_tabletop` 回到标定扫描位后再调用 `pick_pixel`。",
                "achieved": curr_pose,
            }, 0.0, False, False, ctx.last_holding
        obj_h = float(args.get("object_height_mm", 25.0))
        obj_w = float(args.get("object_width_mm", 25.0))
        has_axis_pp = all(args.get(k) is not None for k in ("axis_u1", "axis_v1", "axis_u2", "axis_v2"))
        explicit_off_center_pp = bool(args.get("off_center_grasp"))
        obj_w, fused_h, footprint_pp = _fuse_homography_object_size(
            ctx.handeye_calib,
            float(args["u"]),
            float(args["v"]),
            args,
            obj_w,
            obj_h,
            preserve_local_width=(has_axis_pp or explicit_off_center_pp),
        )
        if fused_h is not None:
            obj_h = fused_h
        depth_pp_meta: dict[str, Any] | None = None
        if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
            depth_pp_res = measure_scan_target_3d(
                ctx.scan_depth_frame,
                ctx.handeye_calib,
                float(args["u"]),
                float(args["v"]),
                span_u_norm=args.get("span_u"),
                span_v_norm=args.get("span_v"),
            )
            depth_pp_meta = depth_pp_res
            if depth_pp_res.get("reliable"):
                d_h = float(depth_pp_res["height_mm"])
                d_w = float(depth_pp_res["width_mm"])
                vlm_pp_h = float(args["object_height_mm"]) if args.get("object_height_mm") is not None else None
                if not _is_depth_height_plausible(d_h, footprint_pp, vlm_pp_h):
                    depth_pp_meta = {**depth_pp_res, "reliable": False, "reason": "height_conflicts_with_footprint"}
                else:
                    if footprint_pp is not None and not (has_axis_pp or explicit_off_center_pp):
                        fp_short = float(footprint_pp["short_mm"])
                        if d_w < fp_short * 0.72 and d_h > fp_short * 1.8:
                            d_w = max(d_w, fp_short * 0.90)
                    obj_h = round(max(5.0, min(150.0, d_h)), 1)
                    if explicit_off_center_pp:
                        if d_w < obj_w:
                            obj_w = round(max(6.0, min(100.0, d_w)), 1)
                    else:
                        obj_w = round(max(6.0, min(100.0, d_w)), 1)
        raw_px, raw_py, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["u"]), float(args["v"]))
        px, py, parallax_shift = correct_ray_height_parallax(
            ctx.handeye_calib, raw_px, raw_py, local_z, object_center_height_mm=obj_h * 0.5
        )
        reach_err = _workspace_reach_error(px, py)
        if reach_err is not None:
            return {
                "ok": False,
                "unreachable": True,
                "pixel_uv": [args["u"], args["v"]],
                "pick_xy_used_mm": [px, py],
                "error": reach_err,
                "achieved": curr_pose,
            }, 0.0, False, False, False
        roll_val, auto_roll_meta = _resolve_auto_grasp_roll(
            ctx,
            args,
            target_x_mm=px,
            target_y_mm=py,
            target_z_mm=local_z + max(55.0, obj_h + 35.0),
            center_height_mm=obj_h * 0.5,
            curr_ticks=curr_ticks,
        )
        ctx.at_scan_pose = False
        ctx.placed_ok = False
        ctx.clear_hover_state()
        ctx.last_pick_obj_xy_mm = (px, py)
        ctx.held_object_width_mm = obj_w
        if auto_roll_meta is not None and float(auto_roll_meta.get("axis_len_mm", 0.0)) >= 25.0:
            ctx.pending_pick_axis_world_xy = (
                float(auto_roll_meta["axis_dx_mm"]),
                float(auto_roll_meta["axis_dy_mm"]),
            )
            ctx.pending_pick_length_mm = float(auto_roll_meta["axis_len_mm"])
        if ctx.dry_arm is not None:
            ctx.ever_held = True
            ctx.close_commanded = True
            ctx.last_holding = True
            ctx.last_blocked = False
            new_ticks = ctx.read_ticks_now()
            _record_held_axis_from_grasp(ctx, new_ticks)
            out_pp_dry: dict[str, Any] = {
                "ok": True,
                "dry_run": True,
                "holding": True,
                "pixel_uv": [args["u"], args["v"]],
                "pick_xy_used_mm": [px, py],
                "roll_deg": roll_val,
                "local_table_z_mm": local_z,
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 1.0,
            }
            if auto_roll_meta is not None:
                out_pp_dry["auto_roll"] = auto_roll_meta
            return out_pp_dry, 1.0, False, False, True
        if ctx.bus is None:
            return {"ok": False, "error": "pick_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
        pick_corridor_obs = 0.0
        if ctx.elevation_map is not None:
            try:
                pick_corridor_obs = float(
                    ctx.elevation_map.query_corridor_max_z(
                        (curr_pose["x_mm"], curr_pose["y_mm"]), (px, py), half_width_mm=34.0
                    )
                )
            except Exception:
                pick_corridor_obs = 0.0
        res_ppix = execute_pick_xy(
            ctx.bus,
            curr_ticks,
            pick_x_mm=px,
            pick_y_mm=py,
            surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
            table_plane=ctx.table_plane,
            object_height_mm=obj_h,
            object_width_mm=obj_w,
            roll_deg=roll_val,
            corridor_obstacle_z_mm=pick_corridor_obs if pick_corridor_obs > 15.0 else None,
            abort_fn=ctx.abort_fn(),
        )
        if pick_corridor_obs > 15.0:
            res_ppix["corridor_obstacle_z_mm"] = pick_corridor_obs
        if depth_pp_meta is not None:
            res_ppix["depth_3d_measure"] = depth_pp_meta
            res_ppix["depth_measured"] = bool(depth_pp_meta.get("reliable"))
        res_ppix["pixel_uv"] = [args["u"], args["v"]]
        res_ppix["roll_deg"] = roll_val
        if auto_roll_meta is not None:
            res_ppix["auto_roll"] = auto_roll_meta
        ctx.last_holding = bool(res_ppix.get("holding", False))
        ctx.close_commanded = ctx.last_holding
        if ctx.last_holding and res_ppix.get("gripper_tick") is not None:
            ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_ppix["gripper_tick"]))
            ctx.held_object_height_mm = obj_h
            _record_held_axis_from_grasp(ctx, ctx.read_ticks_now())
        elif not ctx.last_holding:
            ctx.clear_held_object_state()
        ctx.ever_held = ctx.ever_held or ctx.last_holding
        ctx.last_blocked = bool(res_ppix.get("blocked", False))
        return res_ppix, float(res_ppix.get("elapsed_s", 0.0)), False, False, ctx.last_holding

    if tool_name == "place_pixel":
        if ctx.handeye_calib is None:
            return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
        abort_ev = ctx.abort_event or state.abort_event
        u_init = float(args["u"])
        v_init = float(args["v"])
        u_use, v_use = u_init, v_init
        place_h = float(args.get("place_height_mm", 35.0))
        eff_w_est = float(ctx.held_object_width_mm or 30.0)
        active_instr = ctx.active_instruction or ctx.spec.instruction
        is_container_instr = bool(_CONTAINER_INSTR_RE.search(active_instr))
        if args.get("place_target_height_mm") is not None:
            place_target_h = float(args["place_target_height_mm"])
        elif ctx.saved_place_target_height_mm is not None:
            place_target_h = float(ctx.saved_place_target_height_mm)
        elif is_container_instr and place_h >= 65.0:
            place_target_h = round(max(0.0, place_h - max(25.0, eff_w_est * 0.55)), 1)
        else:
            place_target_h = 0.0
        depth_rim_meta_pl: dict[str, Any] | None = None
        if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
            depth_rim_meta_pl = measure_container_rim_3d(ctx.scan_depth_frame, ctx.handeye_calib, u_init, v_init)
            if depth_rim_meta_pl.get("reliable"):
                if depth_rim_meta_pl.get("is_elevated"):
                    rim_h = float(depth_rim_meta_pl["rim_height_mm"])
                    if (
                        args.get("place_target_height_mm") is None
                        and ctx.saved_place_target_height_mm is None
                    ) or (
                        float(depth_rim_meta_pl.get("valid_ratio", 0.0)) >= 0.45
                        and abs(place_target_h - rim_h) > 12.0
                    ):
                        place_target_h = rim_h
                    min_safe_drop = round(rim_h + max(15.0, min(35.0, eff_w_est * 0.45)), 1)
                    if place_h < min_safe_drop:
                        place_h = min_safe_drop
                elif not is_container_instr and float(depth_rim_meta_pl.get("valid_ratio", 0.0)) >= 0.55:
                    place_target_h = 0.0
        refine_meta: dict[str, Any] | None = None
        refine_cb_pl: Callable[[], tuple[float, float, dict[str, Any] | None] | None] | None = None
        # 非阻塞检查精读缓存/后台预取；未就绪时立即起飞与精读并行重叠，绝不原地发呆等待
        if ctx.dry_arm is None and ctx.scan_raw_primary and ctx.refine_pixel_fn is not None:
            ready_pl, peek_res = ctx.peek_place_pixel(u_init, v_init, target_height_mm=place_target_h)
            if ready_pl and isinstance(peek_res, dict):
                refine_meta = peek_res
                if peek_res.get("ok"):
                    u_use = float(peek_res["u"])
                    v_use = float(peek_res["v"])
            else:
                ctx.start_place_prefetch(
                    u_init, v_init, str(args.get("why") or ""), target_height_mm=place_target_h
                )
                calib_pl = ctx.handeye_calib

                def _late_refine_pl() -> tuple[float, float, dict[str, Any] | None] | None:
                    late_r = ctx.resolve_place_pixel(
                        u_init,
                        v_init,
                        str(args.get("why") or ""),
                        target_height_mm=place_target_h,
                        max_wait_s=0.65,
                    )
                    if isinstance(late_r, dict) and late_r.get("ok"):
                        lu, lv = float(late_r["u"]), float(late_r["v"])
                        r_dx, r_dy, r_lz = norm_pixel_to_robot_xyz(calib_pl, lu, lv)
                        c_dx, c_dy, c_par = correct_ray_height_parallax(
                            calib_pl, r_dx, r_dy, r_lz, object_center_height_mm=place_target_h
                        )
                        if _workspace_reach_error(c_dx, c_dy) is None:
                            late_r["_parallax"] = c_par
                            return c_dx, c_dy, late_r
                    return None

                refine_cb_pl = _late_refine_pl

        raw_dx, raw_dy, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
        dx, dy, place_parallax = correct_ray_height_parallax(
            ctx.handeye_calib,
            raw_dx,
            raw_dy,
            local_z,
            object_center_height_mm=place_target_h,
        )
        reach_err = _workspace_reach_error(dx, dy)
        if reach_err is not None:
            return {
                "ok": False,
                "unreachable": True,
                "holding": True,
                "placed": False,
                "initial_uv": [round(u_init, 1), round(v_init, 1)],
                "pixel_uv": [round(u_use, 1), round(v_use, 1)],
                "destination_xy_mm": [dx, dy],
                "error": reach_err,
                "achieved": curr_pose,
            }, 0.0, False, False, True
        ctx.at_scan_pose = False
        pl_roll_val, pl_tip_drop, pl_align_meta = _resolve_auto_place_roll(
            ctx,
            args,
            place_x_mm=dx,
            place_y_mm=dy,
            place_z_mm=local_z + place_h,
            place_target_height_mm=place_target_h,
            curr_ticks=curr_ticks,
        )
        if ctx.dry_arm is not None:
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.last_blocked = False
            ctx.clear_held_object_state()
            ctx.saved_place_axis_uv = None
            new_ticks = ctx.read_ticks_now()
            out_pl_dry: dict[str, Any] = {
                "ok": True,
                "dry_run": True,
                "placed": True,
                "holding": False,
                "pixel_uv": [round(u_use, 1), round(v_use, 1)],
                "place_target_height_mm": round(place_target_h, 1),
                "place_parallax_shift_mm": [place_parallax[0], place_parallax[1]],
                "placed_xy_mm": [dx, dy],
                "local_table_z_mm": local_z,
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 1.0,
            }
            if pl_align_meta is not None:
                out_pl_dry["place_align"] = pl_align_meta
                if pl_roll_val is not None:
                    out_pl_dry["roll_deg"] = pl_roll_val
                if pl_tip_drop > 0.0:
                    out_pl_dry["shaft_tip_drop_mm"] = pl_tip_drop
            return out_pl_dry, 1.0, False, False, False
        if ctx.bus is None:
            return {"ok": False, "error": "place_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
        fuse_scan_pl = ctx.scan_ticks_map if ctx.next_subtask_needs_rescan else None
        pl_corridor_obs = 0.0
        if ctx.elevation_map is not None:
            try:
                pl_corridor_obs = float(
                    ctx.elevation_map.query_corridor_max_z(
                        (curr_pose["x_mm"], curr_pose["y_mm"]),
                        (dx, dy),
                        half_width_mm=max(36.0, eff_w_est * 0.65 + 14.0),
                    )
                )
            except Exception:
                pl_corridor_obs = 0.0
        res_pl = execute_place_xy(
            ctx.bus,
            curr_ticks,
            place_x_mm=dx,
            place_y_mm=dy,
            surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
            table_plane=ctx.table_plane,
            place_height_mm=place_h,
            held_width_mm=ctx.held_object_width_mm,
            held_height_mm=ctx.held_object_height_mm,
            shaft_tip_drop_mm=pl_tip_drop,
            target_height_mm=place_target_h,
            roll_deg=pl_roll_val,
            abort_fn=abort_ev.is_set,
            refine_xy_callback=refine_cb_pl,
            post_release_scan_ticks=fuse_scan_pl,
            corridor_obstacle_z_mm=pl_corridor_obs if pl_corridor_obs > 15.0 else None,
        )
        if pl_align_meta is not None:
            res_pl["place_align"] = pl_align_meta
        if pl_corridor_obs > 15.0:
            res_pl["corridor_obstacle_z_mm"] = pl_corridor_obs
        late_meta_pl = res_pl.pop("_late_refine_meta", None)
        if isinstance(late_meta_pl, dict) and late_meta_pl.get("ok"):
            refine_meta = late_meta_pl
            u_use = float(late_meta_pl["u"])
            v_use = float(late_meta_pl["v"])
            if "_parallax" in late_meta_pl:
                place_parallax = late_meta_pl.pop("_parallax")
        res_pl["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
        res_pl["place_target_height_mm"] = round(place_target_h, 1)
        res_pl["place_parallax_shift_mm"] = [place_parallax[0], place_parallax[1]]
        if depth_rim_meta_pl is not None:
            res_pl["depth_rim_3d"] = depth_rim_meta_pl
        if refine_meta is not None:
            if refine_meta.get("ok"):
                res_pl["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
                res_pl["refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
                res_pl["refine_status"] = str(refine_meta.get("status") or "ok")
                res_pl["refine_latency_ms"] = int(refine_meta.get("latency_ms", 0))
                res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                res_pl["refine_prefetched"] = bool(refine_meta.get("prefetched", False))
                if refine_meta.get("why"):
                    res_pl["refine_why"] = str(refine_meta["why"])
            else:
                res_pl["refine_status"] = str(refine_meta.get("status") or "fallback")
                res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                if refine_meta.get("latency_ms") is not None:
                    res_pl["refine_latency_ms"] = int(refine_meta["latency_ms"])
        ctx.last_blocked = bool(res_pl.get("blocked", False))
        if res_pl.get("ok"):
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.clear_held_object_state()
            ctx.saved_place_axis_uv = None
            if res_pl.get("at_scan_pose"):
                ctx.at_scan_pose = True
                ctx.has_initial_empty_scan = True
        return res_pl, float(res_pl.get("elapsed_s", 0.0)), False, False, False

    if tool_name == "pick_xy":
        surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
        obj_h = float(args.get("object_height_mm", 25.0))
        obj_w = float(args.get("object_width_mm", 25.0))
        roll_val = float(args.get("roll_deg", -90.0))
        ctx.at_scan_pose = False
        ctx.held_object_width_mm = obj_w
        if ctx.dry_arm is not None:
            ctx.ever_held = True
            ctx.close_commanded = True
            ctx.last_holding = True
            ctx.last_blocked = False
            new_ticks = ctx.read_ticks_now()
            return {
                "ok": True,
                "dry_run": True,
                "holding": True,
                "pick_xy_used_mm": [args["pick_x_mm"], args["pick_y_mm"]],
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 0.9,
            }, 0.9, False, False, True
        if ctx.bus is None:
            return {"ok": False, "error": "pick_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, ctx.last_holding
        res_p = execute_pick_xy(
            ctx.bus,
            curr_ticks,
            pick_x_mm=float(args["pick_x_mm"]),
            pick_y_mm=float(args["pick_y_mm"]),
            surface_z_mm=surface_z_val,
            table_plane=ctx.table_plane,
            object_height_mm=obj_h,
            object_width_mm=obj_w,
            roll_deg=roll_val,
            abort_fn=ctx.abort_fn(),
        )
        ctx.last_holding = bool(res_p.get("holding", False))
        ctx.close_commanded = ctx.last_holding
        if ctx.last_holding and res_p.get("gripper_tick") is not None:
            ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_p["gripper_tick"]))
            ctx.held_object_height_mm = obj_h
        elif not ctx.last_holding:
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
        ctx.ever_held = ctx.ever_held or ctx.last_holding
        ctx.last_blocked = bool(res_p.get("blocked", False))
        return res_p, float(res_p.get("elapsed_s", 0.0)), False, False, ctx.last_holding

    if tool_name == "pick_and_place_xy":
        surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
        obj_h = float(args.get("object_height_mm", 25.0))
        obj_w = float(args.get("object_width_mm", 25.0))
        place_h = float(args.get("place_height_mm", 35.0))
        ctx.at_scan_pose = False
        if ctx.dry_arm is not None:
            if ctx.scan_ticks_map is not None:
                ctx.dry_arm.move_to_ticks(ctx.scan_ticks_map)
                ctx.at_scan_pose = True
            ctx.ever_held = True
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.last_blocked = False
            new_ticks = ctx.read_ticks_now()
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
        if ctx.bus is None:
            return {"ok": False, "error": "pick_and_place_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, ctx.last_holding
        res_pp = execute_pick_and_place_xy(
            ctx.bus,
            curr_ticks,
            pick_x_mm=float(args["pick_x_mm"]),
            pick_y_mm=float(args["pick_y_mm"]),
            place_x_mm=float(args["place_x_mm"]),
            place_y_mm=float(args["place_y_mm"]),
            surface_z_mm=surface_z_val,
            table_plane=ctx.table_plane,
            object_height_mm=obj_h,
            object_width_mm=obj_w,
            place_height_mm=place_h,
            place_z_mm=float(args["place_z_mm"]) if args.get("place_z_mm") is not None else None,
            roll_deg=float(args.get("roll_deg", -90.0)),
            scan_ticks=ctx.scan_ticks_map,
            abort_fn=ctx.abort_fn(),
        )
        ctx.last_blocked = bool(res_pp.get("blocked", False))
        if res_pp.get("ok"):
            ctx.ever_held = True
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
            if ctx.scan_ticks_map is not None and not res_pp.get("blocked"):
                ctx.at_scan_pose = True
        else:
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
        return res_pp, float(res_pp.get("elapsed_s", 0.0)), False, False, False

    if tool_name == "open_gripper":
        if holding_live and ctx.surface_z_mm is not None:
            local_z_now = eval_table_z(ctx.table_plane, curr_pose["x_mm"], curr_pose["y_mm"], ctx.surface_z_mm)
            height_above = curr_pose["z_mm"] - local_z_now
            is_container_drop = bool(_OPEN_CONTAINER_DROP_RE.search(ctx.active_instruction or ctx.spec.instruction))
            if height_above > 80.0 and not is_container_drop:
                ctx.metrics.guardrail_blocks += 1
                return {
                    "ok": False,
                    "guardrail_blocked": True,
                    "holding": True,
                    "error": (
                        f"高空防摔拦截：当前持物距桌面高达 {height_above:.0f}mm，直接张爪会让物体摔落！"
                        "请调用 `place_here(place_height_mm=30)` 稳稳下降到桌面后再松爪。"
                    ),
                    "achieved": curr_pose,
                }, 0.0, False, False, True
        was_holding_before_open = holding_live
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.last_blocked = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
        res = (
            ctx.dry_arm.gripper(True)
            if ctx.dry_arm is not None
            else execute_gripper(ctx.bus, open_gripper=True, abort_fn=ctx.abort_fn())  # type: ignore[arg-type]
        )
        if was_holding_before_open:
            ctx.placed_ok = True
        new_ticks = ctx.read_ticks_now()
        return {
            "achieved": kinematics.fk_ticks(new_ticks),
            "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
            "placed": was_holding_before_open,
            **res,
        }, float(res["elapsed_s"]), False, False, False

    if tool_name == "close_gripper":
        ctx.close_commanded = True
        ctx.last_blocked = False
        res = (
            ctx.dry_arm.gripper(False)
            if ctx.dry_arm is not None
            else execute_gripper(ctx.bus, open_gripper=False, abort_fn=ctx.abort_fn())  # type: ignore[arg-type]
        )
        ctx.last_holding = bool(res["holding"])
        ctx.ever_held = ctx.ever_held or ctx.last_holding
        if ctx.last_holding and res.get("gripper_tick") is not None:
            ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(res["gripper_tick"])
        elif not ctx.last_holding:
            # 闭合复核确认为空爪时，立即清除遗留的持物/闭合标记，解除护栏锁定
            ctx.close_commanded = False
            ctx.held_object_width_mm = None
            ctx.held_object_height_mm = None
        new_ticks = ctx.read_ticks_now()
        return {
            "achieved": kinematics.fk_ticks(new_ticks),
            "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
            **res,
        }, float(res["elapsed_s"]), False, False, bool(res["holding"])

    if tool_name == "park_out_of_view":
        ctx.at_scan_pose = False
        # 按各轴标定角换算侧移避让位，保持 J5 当前腕翻角，兼容不同装机偏置
        park_target = {
            1: kinematics.joint_deg_to_tick(1, 60.0),
            2: kinematics.joint_deg_to_tick(2, -40.0),
            3: kinematics.joint_deg_to_tick(3, 45.0),
            4: kinematics.joint_deg_to_tick(4, 65.0),
            5: int(curr_ticks.get(5, kinematics.joint_deg_to_tick(5, 0.0))),
            6: curr_g_tick if holding_live else kinematics.gripper_open_tick(),
        }
        if ctx.dry_arm is not None:
            mr = ctx.dry_arm.move_to_ticks(park_target)
        else:
            assert ctx.bus is not None
            _, mr = safe_move_to_preset(
                ctx.bus, curr_ticks, park_target, abort_fn=ctx.abort_fn()
            )
        ctx.last_blocked = bool(mr.blocked)
        return {
            "parked": True,
            "blocked": mr.blocked,
            "aborted": mr.aborted,
            "achieved": mr.achieved_pose,
            "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
        }, mr.elapsed_s, False, False, ctx.last_holding

    safe_clear_z = min(kinematics.Z_MAX_MM, max(ctx.cruise_z, ctx.grasp_z + 48.0))
    target_xyz_meta: dict[str, float] | None = None
    ik_err = 0.0
    safety_note = ""
    total_elapsed = 0.0

    if tool_name == "move_joints":
        ctx.at_scan_pose = False
        ctx.clear_hover_state()
        joint_map = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll"}
        updates = {sid: float(args[k]) for sid, k in joint_map.items() if args.get(k) is not None}
        grip_pct = float(args["gripper_pct"]) if args.get("gripper_pct") is not None else None
        if not updates and grip_pct is None:
            return {"error": "move_joints 至少需指定一个关节角度或 gripper_pct", "achieved": curr_pose}, 0.0, False, False, False
        target_ticks = kinematics.clamp_joint_targets(updates, grip_pct, curr_ticks)
        if grip_pct is not None:
            ctx.close_commanded = grip_pct < 60.0
        mr = ctx.run_ticks(curr_ticks, target_ticks)
        total_elapsed = mr.elapsed_s
    else:
        ctx.at_scan_pose = False
        ctx.clear_hover_state()
        if tool_name == "move_to":
            tx = float(args.get("x_mm", curr_pose["x_mm"]))
            ty = float(args.get("y_mm", curr_pose["y_mm"]))
            tz = float(args.get("z_mm", curr_pose["z_mm"]))
            pitch = float(args.get("pitch_deg", 90.0))
            roll = float(args.get("roll_deg", curr_pose["roll_deg"]))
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
        if not ctx.close_commanded and xy_dist > 15.0 and (curr_pose["z_mm"] < low_zone_z or tz < low_zone_z):
            step_ticks = dict(curr_ticks)
            if curr_pose["z_mm"] < low_zone_z:
                sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
                    curr_pose["x_mm"], curr_pose["y_mm"], safe_clear_z, pitch, roll, step_ticks
                )
                if sol_up is not None:
                    up_target = {**step_ticks, **sol_up, 6: kinematics.gripper_open_tick()}
                    mr_up = ctx.run_ticks(step_ticks, up_target)
                    total_elapsed += mr_up.elapsed_s
                    step_ticks = mr_up.achieved_ticks
            travel_z = safe_clear_z if (tool_name == "move_relative" or tz >= low_zone_z) else tz
            if tool_name == "move_relative" and tz < low_zone_z:
                tz = safe_clear_z
                safety_note = f"为防低空横扫撞滚球体，已先抬升至安全净空高度 Z={safe_clear_z:.1f}mm 再平移，请观察新画面后垂直下探"
            if tz < low_zone_z:
                sol_xy, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, safe_clear_z, pitch, roll, step_ticks)
                if sol_xy is not None:
                    mr_xy = ctx.run_ticks(step_ticks, {**step_ticks, **sol_xy, 6: kinematics.gripper_open_tick()})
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
            target_ticks = {**step_ticks, **sol, 6: kinematics.gripper_open_tick()}
            mr = ctx.run_ticks(step_ticks, target_ticks)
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
            if not ctx.close_commanded and tz <= ctx.grasp_z + 25.0:
                target_ticks[6] = kinematics.gripper_open_tick()
            mr = ctx.run_ticks(curr_ticks, target_ticks)
            total_elapsed = mr.elapsed_s

    g_after = mr.achieved_ticks.get(6, kinematics.gripper_open_tick())
    holding_now = ctx.close_commanded and (
        kinematics.is_gripper_holding(g_after)
        or (
            ctx.last_holding
            and kinematics.is_gripper_holding(g_after, load=kinematics.GRIPPER_HOLD_LOAD_THRESHOLD)
        )
    )
    ctx.last_holding = holding_now
    ctx.ever_held = ctx.ever_held or holding_now
    ctx.last_blocked = bool(mr.blocked)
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
