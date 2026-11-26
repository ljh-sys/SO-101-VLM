"""智能体用例：运行、预设运动与手动指令。"""
from __future__ import annotations

import threading
import uuid
from typing import Any, Callable

from fastapi import HTTPException

from so101 import kinematics, motion
from so101.agent.state import state
from so101.agent.worker import run_closed_loop
from so101.domain.vision import detect_tabletop_objects, load_handeye_calibration
from so101.hardware.camera_hub import camera_hub
from so101.motion.calibrated_pick import run_calibrated_pick_place_session
from so101.repositories import settings_repo
from so101.domain.agent import AgentRunSpec
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import load_config
from so101.repositories import agent_repo
from so101.repositories.teach_repo import HOME_ID, TeachRepository


class AgentService:
    def __init__(
        self,
        get_bus: Callable[[], ServoBus],
        get_ids: Callable[[], list[int]],
        get_servos: Callable[[], dict[str, Any]],
        teach_repo: TeachRepository,
    ) -> None:
        self._get_bus = get_bus
        self._get_ids = get_ids
        self._get_servos = get_servos
        self._teach_repo = teach_repo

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

    def get_state(self) -> dict[str, Any]:
        ticks = self._current_ticks()
        pose = kinematics.fk_ticks(ticks)
        g_tick = ticks.get(6, kinematics.GRIPPER_OPEN)
        g_pct = kinematics.gripper_tick_to_pct(g_tick)
        return {
            "running": state.data["running"],
            "servos": ticks,
            "cartesian": {"x": pose["x_mm"], "y": pose["y_mm"], "z": pose["z_mm"]},
            "pose": pose,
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
            state.begin(session_id, spec.instruction, spec.dry_run, spec.max_motion_s)

        agent_repo.create_session(session_id, spec.instruction, cfg["llm_model"], dry_run=spec.dry_run)
        thread = threading.Thread(
            target=run_closed_loop,
            args=(session_id, spec, cfg),
            kwargs={
                "get_bus": self._get_bus,
                "get_ticks": self._current_ticks,
                "append_step": state.append_step,
            },
            daemon=True,
        )
        thread.start()
        return {"ok": True, "session_id": session_id}

    def status(self) -> dict[str, Any]:
        return state.snapshot()

    def step_image(self, session_id: str, step_idx: int, camera: str = "primary") -> bytes:
        img = state.image(session_id, step_idx, camera)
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
        """安全归位到示教页面的初始位姿。"""
        preset = dict(kinematics.SAFE_HOME_TICKS)
        home = self._teach_repo.get_action(HOME_ID)
        if home and home.get("positions"):
            preset.update({int(k): int(v) for k, v in home["positions"].items()})
        return self._run_preset_motion(
            preset, "机械臂已位于示教初始位姿", "机械臂已到达示教初始位姿", "归位"
        )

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

            target_ticks, _, desc = motion.parse_and_apply_command(action, value_mm, ticks)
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

    def scan_detect(self, move_to_scan: bool = True) -> dict[str, Any]:
        calib = load_handeye_calibration()
        if calib is None:
            raise HTTPException(status_code=400, detail="尚未完成手眼标定，请先前往「标定」页面完成 4 点标定")
        if move_to_scan:
            raw_st = calib.get("scan_ticks")
            if isinstance(raw_st, dict) and len(raw_st) >= 5:
                bus = self._get_bus()
                curr = self._current_ticks()
                motion.safe_move_to_preset(bus, curr, {int(k): int(v) for k, v in raw_st.items()})
        dev = settings_repo.get("camera_device") or "/dev/video6"
        jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=0, timeout_s=3.5)
        det = detect_tabletop_objects(jpg, calib)
        return {"ok": True, **det}

    def start_calibrated_pick_place(self, roll_deg: float = -90.0) -> dict[str, Any]:
        calib = load_handeye_calibration()
        if calib is None:
            raise HTTPException(status_code=400, detail="尚未完成手眼标定，请先前往「标定」页面完成 4 点标定")
        self._get_bus()
        self._current_ticks()
        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行闭环任务中，请先停止或等待完成")
            session_id = uuid.uuid4().hex[:12]
            state.begin(session_id, "手眼标定真机闭环：抓网球入纸杯", False, 60.0)
        agent_repo.create_session(session_id, "手眼标定真机闭环：抓网球入纸杯", "handeye-calibrated", dry_run=False)
        thread = threading.Thread(
            target=run_calibrated_pick_place_session,
            args=(session_id,),
            kwargs={
                "get_bus": self._get_bus,
                "get_ticks": self._current_ticks,
                "roll_deg": float(roll_deg),
            },
            daemon=True,
        )
        thread.start()
        return {"ok": True, "session_id": session_id}
