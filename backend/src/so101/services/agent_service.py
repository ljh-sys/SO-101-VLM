"""智能体用例：运行、预设运动与手动指令。"""
from __future__ import annotations

import threading
import uuid
from typing import Any, Callable

from fastapi import HTTPException

from so101 import kinematics, motion
from so101.agent.state import state
from so101.agent.worker import run_closed_loop
from so101.domain.agent import AgentRunSpec
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import load_config
from so101.repositories import agent_repo, settings_repo


class AgentService:
    def __init__(
        self,
        get_bus: Callable[[], ServoBus],
        get_ids: Callable[[], list[int]],
        get_servos: Callable[[], dict[str, Any]],
    ) -> None:
        self._get_bus = get_bus
        self._get_ids = get_ids
        self._get_servos = get_servos

    def _current_ticks(self) -> dict[int, int]:
        servos = self._get_servos()
        ids = self._get_ids()
        ticks: dict[int, int] = {}
        for sid in ids:
            s = servos.get(str(sid), {})
            pos = s.get("position")
            if pos is not None:
                ticks[sid] = pos
        if not ticks:
            raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认连接正常")
        return ticks

    def _heights(self) -> tuple[float, float, float]:
        cruise_raw = settings_repo.get("cruise_height_z")
        grasp_raw = settings_repo.get("grasp_height_z")
        step_raw = settings_repo.get("step_size_mm")
        cruise_z = float(cruise_raw) if cruise_raw is not None else kinematics.DEFAULT_CRUISE_Z
        grasp_z = float(grasp_raw) if grasp_raw is not None else kinematics.DEFAULT_GRASP_Z
        step_mm = float(step_raw) if step_raw is not None else kinematics.DEFAULT_STEP_MM
        return cruise_z, grasp_z, step_mm

    def get_state(self) -> dict[str, Any]:
        ticks = self._current_ticks()
        pose = kinematics.fk_ticks(ticks)
        cruise_z, grasp_z, step_mm = self._heights()
        g_tick = ticks.get(6, kinematics.GRIPPER_OPEN)
        g_pct = kinematics.gripper_tick_to_pct(g_tick)
        return {
            "running": state.data["running"],
            "servos": ticks,
            "cartesian": {"x": pose["x_mm"], "y": pose["y_mm"], "z": pose["z_mm"]},
            "pose": pose,
            "cruise_height_z": cruise_z,
            "grasp_height_z": grasp_z,
            "step_size_mm": step_mm,
            "at_cruise_height": abs(pose["z_mm"] - cruise_z) <= 8.0,
            "gripper_open": g_pct >= 60.0,
            "holding": kinematics.GRIPPER_HOLD_MIN <= g_tick <= kinematics.GRIPPER_HOLD_MAX,
        }

    def start(self, spec: AgentRunSpec) -> dict[str, Any]:
        cfg = load_config()
        if not spec.dry_run:
            # 起线程前先确认串口与实时位置
            self._get_bus()
            self._current_ticks()

        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行闭环任务中，请先停止或等待完成")
            session_id = uuid.uuid4().hex[:12]
            state.begin(session_id, spec.instruction, spec.dry_run, spec.max_steps, spec.max_motion_s)

        agent_repo.create_session(session_id, spec.instruction, cfg["llm_model"], dry_run=spec.dry_run)
        thread = threading.Thread(
            target=run_closed_loop,
            args=(session_id, spec, cfg),
            kwargs={
                "get_bus": self._get_bus,
                "get_ticks": self._current_ticks,
                "get_heights": self._heights,
                "append_step": state.append_step,
            },
            daemon=True,
        )
        thread.start()
        return {"ok": True, "session_id": session_id}

    def status(self) -> dict[str, Any]:
        return state.snapshot()

    def step_image(self, session_id: str, step_idx: int) -> bytes:
        img = state.image(session_id, step_idx)
        if img is None:
            raise HTTPException(status_code=404, detail="该步图像已过期或不存在")
        return img

    def sessions(self) -> list[dict[str, Any]]:
        return agent_repo.recent_sessions(12)

    def session_detail(self, session_id: str) -> dict[str, Any] | None:
        return agent_repo.session_detail(session_id)

    def stop(self) -> dict[str, Any]:
        state.request_abort()
        return {"ok": True, "message": "已下发急停中断信号"}

    def _run_preset_motion(
        self,
        preset_ticks: dict[int, int],
        already_msg: str,
        ok_msg: str,
        warn_prefix: str,
    ) -> dict[str, Any]:
        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行中")
            state.running = True
            state.abort_event.clear()
        try:
            bus = self._get_bus()
            ticks = self._current_ticks()
            already, mr = motion.safe_move_to_preset(
                bus, ticks, preset_ticks, abort_fn=state.abort_event.is_set
            )
            if already:
                return {
                    "ok": True,
                    "already_home": True,
                    "blocked": False,
                    "message": already_msg,
                    "pose": mr.achieved_pose,
                }
            final_err = max(abs(mr.achieved_ticks[sid] - preset_ticks[sid]) for sid in range(1, 7))
            blocked = mr.blocked or final_err > 45
            return {
                "ok": True,
                "already_home": False,
                "blocked": blocked,
                "elapsed_s": mr.elapsed_s,
                "message": ok_msg if not blocked else f"{warn_prefix}偏差 {final_err} ticks",
                "pose": mr.achieved_pose,
            }
        finally:
            state.running = False

    def reset_arm(self) -> dict[str, Any]:
        """安全归位。"""
        return self._run_preset_motion(
            kinematics.SAFE_HOME_TICKS, "机械臂已位于固定安全归位点", "机械臂已到达固定安全归位点", "归位"
        )

    def park(self) -> dict[str, Any]:
        """侧移让开视野。"""
        return self._run_preset_motion(
            kinematics.PARK_OUT_OF_VIEW_TICKS, "机械臂已处于让开视野位置", "机械臂已侧移让开相机视野", "让位"
        )

    def cruise_descend(self, cruise_z: float | None = None) -> dict[str, Any]:
        """移动到巡航高度。"""
        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行中")
            state.running = True
            state.abort_event.clear()
        try:
            bus = self._get_bus()
            ticks = self._current_ticks()
            taught_cruise_z, _, _ = self._heights()
            target_z = cruise_z if cruise_z is not None else taught_cruise_z
            target_ticks, new_xyz = motion.adjust_to_cruise_height(ticks, target_z)
            mr = motion.execute_safe_trajectory(
                bus, ticks, target_ticks, timeout_s=3.5, keep_vertical=False, abort_fn=state.abort_event.is_set
            )
            return {
                "ok": True,
                "cruise_height_z": target_z,
                "new_xyz": {
                    "x": mr.achieved_pose["x_mm"],
                    "y": mr.achieved_pose["y_mm"],
                    "z": mr.achieved_pose["z_mm"],
                },
                "blocked": mr.blocked,
                "target_servos": mr.achieved_ticks,
            }
        finally:
            state.running = False

    def manual_command(self, action: str, value_mm: float) -> dict[str, Any]:
        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行中，请先等待或停止")
            state.running = True
            state.abort_event.clear()

        try:
            bus = self._get_bus()
            ticks = self._current_ticks()
            current_xyz = kinematics.estimate_cartesian_position(ticks)
            cruise_z, grasp_z, _ = self._heights()
            action_clean = action.strip().lower()

            # 夹爪指令直接按持物状态返回
            if action_clean in ("闭爪", "抓爪", "抓取", "close", "grip"):
                gres = motion.execute_gripper(bus, open_gripper=False)
                new_xyz = kinematics.estimate_cartesian_position(self._current_ticks())
                msg = "闭合夹爪：检测到已稳稳夹持物体" if gres["holding"] else "闭合夹爪完成（未检测到夹持物体）"
                return {
                    "ok": True,
                    "description": msg,
                    "action": action,
                    "value_mm": 0,
                    "holding": gres["holding"],
                    "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                    "after": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                }

            if action_clean in ("张爪", "松爪", "open", "release"):
                motion.execute_gripper(bus, open_gripper=True)
                new_xyz = kinematics.estimate_cartesian_position(self._current_ticks())
                return {
                    "ok": True,
                    "description": "张开末端夹爪",
                    "action": action,
                    "value_mm": 0,
                    "holding": False,
                    "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                    "after": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                }

            target_ticks, _, desc = motion.parse_and_apply_command(
                action, value_mm, ticks, cruise_z=cruise_z, grasp_z=grasp_z
            )
            if target_ticks is None:
                raise HTTPException(status_code=400, detail=desc)

            mr = motion.execute_safe_trajectory(
                bus, ticks, target_ticks, timeout_s=2.5, keep_vertical=False, abort_fn=state.abort_event.is_set
            )
            return {
                "ok": True,
                "description": desc + (" (遇到阻挡)" if mr.blocked else ""),
                "action": action,
                "value_mm": value_mm,
                "elapsed_s": mr.elapsed_s,
                "blocked": mr.blocked,
                "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                "after": {
                    "x": mr.achieved_pose["x_mm"],
                    "y": mr.achieved_pose["y_mm"],
                    "z": mr.achieved_pose["z_mm"],
                },
                "target_servos": mr.achieved_ticks,
            }
        finally:
            state.running = False
