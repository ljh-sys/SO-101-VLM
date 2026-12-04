"""智能体用例：运行、预设运动与手动指令。"""
from __future__ import annotations

import threading
import uuid
from typing import Any, Callable

from fastapi import HTTPException

from so101 import kinematics, motion
from so101.agent.state import state
from so101.agent.worker import run_closed_loop
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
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
        g_tick = ticks.get(6, kinematics.gripper_open_tick())
        g_pct = kinematics.gripper_tick_to_pct(g_tick)
        return {
            "running": state.data["running"],
            "servos": ticks,
            "cartesian": {"x": pose["x_mm"], "y": pose["y_mm"], "z": pose["z_mm"]},
            "pose": pose,
            "gripper_open": g_pct >= 60.0,
            "holding": kinematics.is_gripper_holding(g_tick),
        }

    HOME_POSE_MISSING_MSG = "尚未示教初始位姿，请先前往「主页 → 示教序列」示教并记录一次初始位姿后再执行安全归位"

    def _home_ticks(self) -> dict[int, int] | None:
        home = self._teach_repo.get_home_action()
        if not home or not home.get("positions"):
            return None
        try:
            preset = dict(self._current_ticks())
        except Exception:
            preset = {sid: kinematics.joint_deg_to_tick(sid, 0.0) for sid in range(1, 6)}
            preset[6] = kinematics.gripper_open_tick()
        preset.update({int(k): int(v) for k, v in home["positions"].items()})
        return preset

    def start(self, spec: AgentRunSpec, *, recorder_hook: Any | None = None, session_id: str | None = None) -> dict[str, Any]:
        cfg = load_config()
        if not spec.dry_run:
            # 起线程前先确认串口与实时位置
            self._get_bus()
            self._current_ticks()

        # 若上一轮已触发急停正在收尾，等待工作线程释放锁，避免用户急停后立刻点开始误报 409 或卡滞
        if state.running and state.abort_event.is_set():
            state.wait_idle(3.0)

        with state.lock:
            if state.running:
                raise HTTPException(status_code=409, detail="智能体正在运行闭环任务中，请先停止或等待完成")
            try:
                from so101.policy.runner import policy_runner

                if policy_runner.is_running():
                    raise HTTPException(status_code=409, detail="ACT 策略正在运行中，请先停止策略")
            except HTTPException:
                raise
            except Exception:
                pass
            sid = session_id or uuid.uuid4().hex[:12]
            req_uid = get_current_user_id()
            req_uname = get_current_username()
            state.begin(sid, spec.instruction, spec.dry_run, spec.max_motion_s, owner_user_id=req_uid)

        try:
            agent_repo.create_session(sid, spec.instruction, cfg["llm_model"], dry_run=spec.dry_run, user_id=req_uid)
            thread = threading.Thread(
                target=run_in_user_context,
                args=(req_uid, req_uname, run_closed_loop, sid, spec, cfg),
                kwargs={
                    "get_bus": self._get_bus,
                    "get_ticks": self._current_ticks,
                    "append_step": state.append_step,
                    "get_home_ticks": self._home_ticks,
                    "recorder_hook": recorder_hook,
                },
                daemon=True,
            )
            thread.start()
        except Exception:
            state.finish("error", "启动闭环线程失败", session_id=sid)
            raise
        return {"ok": True, "session_id": sid}

    def status(self) -> dict[str, Any]:
        return state.snapshot(user_id=get_current_user_id())

    def step_image(self, session_id: str, step_idx: int, camera: str = "primary") -> bytes:
        img = state.image(session_id, step_idx, camera, user_id=get_current_user_id())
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
        """安全归位到示教页面的初始位姿；未示教初始位姿时提示用户先示教一次。"""
        home = self._teach_repo.get_home_action()
        if not home or not home.get("positions"):
            raise HTTPException(status_code=409, detail=self.HOME_POSE_MISSING_MSG)
        # 未录制到的轴保持当前实时刻度，严禁回退硬编码 SAFE_HOME_TICKS 导致异构装机撞限位
        preset = dict(self._current_ticks())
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
                bus,
                ticks,
                target_ticks,
                timeout_s=2.0,
                keep_vertical=False,
                abort_fn=state.abort_event.is_set,
                settle_after_s=0.0,
                max_speed_rad_s=2.2,
                enable_gravity_trim=False,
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
