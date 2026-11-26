"""示教用例与回放。"""
from __future__ import annotations

import threading
import time
from typing import Any, Callable

from fastapi import HTTPException

from so101.hardware.servo_bus import ServoBus, ServoError
from so101.repositories.teach_repo import HOME_ID, TeachRepository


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
        ids = self._get_ids()
        self._repo.ensure_home(ids)
        return {"actions": self._repo.list_actions()}

    def add_action(self, name: str) -> dict[str, Any]:
        bus = self._get_bus()
        ids = self._get_ids()
        if not ids:
            raise HTTPException(status_code=409, detail="未发现舵机")
        positions = self._reading_positions(bus, ids)
        self._repo.ensure_home(ids)
        return self._repo.create_action(name, positions)

    def update_action(self, action_id: str, name: str | None, positions: dict[str, int] | None) -> dict[str, Any]:
        action = self._repo.update_action(action_id, name, positions)
        if action is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        return action

    def delete_action(self, action_id: str) -> dict[str, Any]:
        if action_id == HOME_ID:
            raise HTTPException(status_code=403, detail="初始位姿不可删除")
        action = self._repo.get_action(action_id)
        if action is None:
            raise HTTPException(status_code=404, detail="动作不存在")
        if action["locked"]:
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
            bus.sync_set_torque(list(pos_dict.keys()), True)
            bus.sync_set_goals(pos_dict)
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
            self._repo.ensure_home(ids)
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
                            bus.sync_set_torque(list(pos_dict.keys()), True)
                            bus.sync_set_goals(pos_dict)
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
