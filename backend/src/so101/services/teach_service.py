"""示教用例与回放。"""
from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable

from fastapi import HTTPException

from so101.hardware.servo_bus import ServoBus, ServoError
from so101.repositories.teach_repo import HOME_ID, TeachRepository

logger = logging.getLogger(__name__)


class _Stopped(Exception):
    """播放被用户中止。"""


class TeachService:
    def __init__(
        self,
        repo: TeachRepository,
        get_bus: Callable[[], ServoBus],
        get_ids: Callable[[], list[int]],
        is_teach_mode: Callable[[], bool],
        get_servos: Callable[[], dict[str, Any]] | None = None,
    ) -> None:
        self._repo = repo
        self._get_bus = get_bus
        self._get_ids = get_ids
        self._is_teach_mode = is_teach_mode
        self._get_servos = get_servos
        self._lock = threading.RLock()
        self._state: dict[str, Any] = {"running": False, "index": -1, "total": 0, "stop": False, "error": None}
        self._thread: threading.Thread | None = None

    def _assert_servos_ready(self, bus: ServoBus, ids: list[int]) -> None:
        if self._get_servos is not None:
            cached = self._get_servos()
            for sid in ids:
                s = cached.get(str(sid))
                if s and s.get("error"):
                    raise HTTPException(
                        status_code=409,
                        detail=f"舵机 {sid} 存在故障: {s['error']};请先处理",
                    )
            return

        for sid in ids:
            reading = bus.read_status(sid)
            if reading.error:
                raise HTTPException(
                    status_code=409,
                    detail=f"舵机 {sid} 存在故障: {reading.error};请先处理",
                )

    def _reading_positions(self, bus: ServoBus, ids: list[int]) -> dict[str, int]:
        positions: dict[str, int] = {}
        for sid in ids:
            reading = bus.read_status(sid)
            if reading.error or reading.position is None:
                raise HTTPException(status_code=502, detail=f"舵机 {sid} 读取失败: {reading.error}")
            positions[str(sid)] = reading.position
        return positions

    def list_actions(self) -> dict[str, Any]:
        return {"actions": self._repo.list_actions()}

    def add_action(self, name: str, *, is_home: bool = False) -> dict[str, Any]:
        bus = self._get_bus()
        ids = self._get_ids()
        if not ids:
            raise HTTPException(status_code=409, detail="未发现舵机")
        positions = self._reading_positions(bus, ids)
        return self._repo.create_action(name, positions, is_home=is_home)

    def update_action(self, action_id: str, name: str | None, positions: dict[str, int] | None) -> dict[str, Any]:
        action = self._repo.update_action(action_id, name, positions)
        if action is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        return action

    def delete_action(self, action_id: str) -> dict[str, Any]:
        action = self._repo.get_action(action_id)
        if action is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        if action["locked"] and action_id != HOME_ID:
            raise HTTPException(status_code=403, detail="该动作已锁定,不可删除")
        self._repo.delete_action(action_id)
        return {"ok": True}

    def capture_into(self, action_id: str) -> dict[str, Any]:
        bus = self._get_bus()
        ids = self._get_ids()
        if self._repo.get_action(action_id) is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        positions = self._reading_positions(bus, ids)
        self._repo.write_positions(action_id, positions)
        action = self._repo.get_action(action_id)
        assert action is not None
        return action

    def _send_smooth_pose(self, bus: ServoBus, pos_dict: dict[int, int]) -> None:
        """为示教跳转/回放配置硬件柔顺加减速与按轴比例同步速度，并以单帧原子 SyncWritePosEx 下发目标。

        关键硬件时序（STS3215 FW 2563）：
        1. 若需确保上力矩，必须先用当前位置覆盖上电默认 Goal_Pos=0 再开力矩（防 J5 向 0 狂转）；
        2. 目标位姿必须作为最后一帧下发，严禁在写入目标后再写 Torque_Enable=1（0x28=1 会把刚写进去的目标重置回当前位置导致不动作或半截停住）。
        """
        if not pos_dict:
            return
        sids = list(pos_dict.keys())
        cur_map: dict[int, int] = {}
        speeds: dict[int, int] | None = None
        if self._get_servos is not None:
            cached = self._get_servos()
            deltas: dict[int, int] = {}
            for sid, tgt in pos_dict.items():
                cur = (cached.get(str(sid)) or {}).get("position")
                if isinstance(cur, (int, float)):
                    cur_int = int(cur)
                    cur_map[sid] = cur_int
                    deltas[sid] = abs(int(tgt) - cur_int)
            max_span = max(deltas.values(), default=0)
            if max_span > 25:
                peak = 1200
                speeds = {
                    sid: max(280, int(round(peak * (deltas.get(sid, max_span) / float(max_span)))))
                    for sid in sids
                }
        # 保护 J6：避免跨机械臂示教位姿或历史空闭刻度把 6 号夹爪顶进真实 EEPROM 硬限位
        safe_pos = dict(pos_dict)
        if 6 in safe_pos:
            from so101.motion.trajectory import (
                GRIPPER_CLOSE_HW_MARGIN_TICKS,
                GRIPPER_OPEN_HW_MARGIN_TICKS,
                get_hardware_joint_limits,
            )
            hw6 = get_hardware_joint_limits().get(6)
            if hw6 is not None and (hw6[1] - hw6[0]) >= 200:
                safe_lo = hw6[0] + GRIPPER_CLOSE_HW_MARGIN_TICKS
                safe_hi = hw6[1] - GRIPPER_OPEN_HW_MARGIN_TICKS
                cur6 = cur_map.get(6)
                tgt6 = int(safe_pos[6])
                if cur6 is not None and cur6 < safe_lo and (tgt6 <= cur6 or abs(tgt6 - cur6) <= 25):
                    # J6 当前已在闭合限位边缘：保持原地不往限位里压，也不强行硬拉卡滞夹爪
                    safe_pos[6] = cur6
                else:
                    safe_pos[6] = max(safe_lo, min(safe_hi, tgt6))
        pos_dict = safe_pos
        logger.info("示教位姿下发: current=%s -> target=%s", cur_map, pos_dict)
        # 先按当前位置就地预锁并确保力矩开启（不改变目标且覆盖上电 RAM Goal=0）
        if cur_map:
            bus.sync_set_goals(cur_map)
            bus.sync_set_torque(sids, True)
        # 最后单帧原子写入 Accel+Goal_Pos+Goal_Time(0)+Goal_Speed，绝不在其后再写 Torque_En=1
        if hasattr(bus, "sync_write_pos_ex"):
            bus.sync_write_pos_ex(pos_dict, speeds=speeds, accel=24)
        else:
            try:
                if hasattr(bus, "sync_set_acceleration"):
                    bus.sync_set_acceleration(sids, 24)
                if speeds is not None and hasattr(bus, "sync_set_goal_speeds"):
                    bus.sync_set_goal_speeds(speeds)
            except ServoError:
                pass
            bus.sync_set_goals(pos_dict)

    def goto(self, action_id: str) -> dict[str, Any]:
        if self._is_teach_mode():
            raise HTTPException(status_code=409, detail="示教模式下不允许执行动作,请先退出示教模式")
        bus = self._get_bus()
        ids = self._get_ids()
        action = self._repo.get_action(action_id)
        if action is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        self._assert_servos_ready(bus, ids)
        try:
            pos_dict = {int(k): int(v) for k, v in action["positions"].items() if int(k) in ids}
            self._send_smooth_pose(bus, pos_dict)
        except ServoError as exc:
            raise HTTPException(status_code=502, detail=str(exc)) from exc
        return {"ok": True, "id": action_id}

    def play(self, interval_ms: int, loops: int) -> dict[str, Any]:
        if self._is_teach_mode():
            raise HTTPException(status_code=409, detail="示教模式下不允许播放,请先退出示教模式")
        with self._lock:
            if self._state["running"]:
                raise HTTPException(status_code=409, detail="正在播放中")
            ids = self._get_ids()
            actions = self._repo.list_actions()
            if not actions:
                raise HTTPException(status_code=409, detail="没有可播放的动作")
            for action in actions:
                missing = self._repo.missing_servos(action, ids)
                if missing:
                    raise HTTPException(
                        status_code=409,
                        detail=(
                            f"动作「{action['name']}」包含未连接的舵机: "
                            f"{', '.join(str(sid) for sid in missing)}"
                        ),
                    )
            bus = self._get_bus()
            self._assert_servos_ready(bus, ids)
            self._state.update(
                {"running": True, "index": -1, "total": len(actions) * loops, "stop": False, "error": None}
            )

            def worker() -> None:
                step = 0
                try:
                    for _ in range(loops):
                        for action in actions:
                            if self._state["stop"]:
                                raise _Stopped()
                            pos_dict = {int(k): int(v) for k, v in action["positions"].items() if int(k) in ids}
                            self._send_smooth_pose(bus, pos_dict)
                            self._state["index"] = step
                            step += 1
                            time.sleep(max(action.get("duration_ms", 1200), interval_ms) / 1000.0)
                except _Stopped:
                    pass
                except Exception as exc:  # noqa: BLE001
                    self._state["error"] = str(exc)
                finally:
                    self._state["running"] = False

            self._thread = threading.Thread(target=worker, daemon=True)
            self._thread.start()
        return {"ok": True, "total": self._state["total"]}

    def stop(self) -> dict[str, Any]:
        self._state["stop"] = True
        return {"ok": True}

    def play_status(self) -> dict[str, Any]:
        return dict(self._state)
