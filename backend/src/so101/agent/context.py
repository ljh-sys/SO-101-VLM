"""Agent 单次闭环会话运行上下文（状态、放置精读缓存与安全运动封装）。"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from so101 import kinematics
from so101.agent.harness import HarnessMetrics
from so101.agent.sim import DryRunArm
from so101.agent.state import state
from so101.domain.agent import AgentRunSpec
from so101.domain.pose import MotionResult
from so101.hardware.servo_bus import ServoBus


def _dp():
    import so101.agent.dispatch as _facade

    return _facade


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
    hover_table_z_mm: float | None = None
    depth_measured_height_mm: float | None = None
    last_pick_obj_xy_mm: tuple[float, float] | None = None
    hover_obj_center_xy_mm: tuple[float, float] | None = None
    hover_jaw_edges_xy_mm: tuple[tuple[float, float], tuple[float, float]] | None = None
    hover_incomplete_error: str | None = None
    abort_event: threading.Event | None = None
    refine_pixel_fn: Callable[..., dict[str, Any] | None] | None = None
    refine_pick_fn: Callable[..., dict[str, Any] | None] | None = None
    active_instruction: str = ""
    consecutive_empty_grasps: int = 0
    last_grasp_height_mm: float | None = None
    last_descent_contact: bool = False
    next_subtask_needs_rescan: bool = False
    auto_return_scan_on_finish: bool = False
    awaiting_next_pick_from_cached_scan: bool = False
    last_pick_scan_uv: tuple[float, float] | None = None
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
        self.hover_table_z_mm = None
        self.hover_obj_center_xy_mm = None
        self.hover_jaw_edges_xy_mm = None
        self.hover_incomplete_error = None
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
        return _dp().read_arm_ticks(self.bus, self.init_ticks)

    def run_ticks(self, src_ticks: dict[int, int], dst_ticks: dict[int, int]) -> MotionResult:
        if self.dry_arm is not None:
            return self.dry_arm.move_to_ticks(dst_ticks)
        assert self.bus is not None
        return _dp().execute_safe_trajectory(
            self.bus,
            src_ticks,
            dst_ticks,
            timeout_s=4.5,
            keep_vertical=False,
            abort_fn=self.abort_fn(),
        )

