"""智能体运行状态（含多账号内存态与截图访问隔离）。"""
from __future__ import annotations

import copy
import threading
import time
from typing import Any


def _empty_snapshot() -> dict[str, Any]:
    return {
        "session_id": None,
        "running": False,
        "status": "idle",
        "instruction": "",
        "dry_run": False,
        "step_count": 0,
        "motion_s": 0.0,
        "max_motion_s": 45.0,
        "started_at": 0.0,
        "elapsed_s": 0.0,
        "summary": "",
        "error": "",
        "steps": [],
        "plan": [],
    }


class AgentRunState:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.running = False
        self.owner_user_id: str | None = None
        self.abort_event = threading.Event()
        self._idle_event = threading.Event()
        self._idle_event.set()
        self.images: dict[str, dict[int, dict[str, bytes]]] = {}
        self.image_owners: dict[str, str] = {}
        self.data: dict[str, Any] = _empty_snapshot()

    def begin(
        self,
        session_id: str,
        instruction: str,
        dry_run: bool,
        max_motion_s: float,
        *,
        owner_user_id: str | None = None,
    ) -> None:
        with self.lock:
            # 每次会话分配独立 Event，避免新会话 clear() 误解除旧线程的急停信号
            self.abort_event = threading.Event()
            self._idle_event.clear()
            self.running = True
            self.owner_user_id = owner_user_id
            self.images[session_id] = {}
            if owner_user_id:
                self.image_owners[session_id] = owner_user_id
            # 最多保留 5 个会话的图像缓存
            while len(self.images) > 5:
                oldest = next(iter(self.images))
                if oldest == session_id:
                    break
                self.images.pop(oldest, None)
                self.image_owners.pop(oldest, None)
            self.data.update(
                {
                    "session_id": session_id,
                    "running": True,
                    "status": "running",
                    "instruction": instruction,
                    "dry_run": dry_run,
                    "step_count": 0,
                    "motion_s": 0.0,
                    "max_motion_s": max_motion_s,
                    "started_at": time.monotonic(),
                    "elapsed_s": 0.0,
                    "summary": "",
                    "error": "",
                    "steps": [],
                    "plan": [],
                }
            )

    def clear_if_idle_for_other_user(self, user_id: str) -> None:
        """同机切换账号时，若当前无运行中任务，立即清空上一账号残留的内存状态与截图。"""
        with self.lock:
            if self.running:
                return
            if self.owner_user_id and self.owner_user_id != user_id:
                self.owner_user_id = None
                self.data = _empty_snapshot()
            for sid, owner in list(self.image_owners.items()):
                if owner != user_id:
                    self.images.pop(sid, None)
                    self.image_owners.pop(sid, None)

    def set_plan(self, plan: list[dict[str, Any]]) -> None:
        with self.lock:
            self.data["plan"] = copy.deepcopy(plan)

    def append_step(
        self, session_id: str, step_record: dict[str, Any], images: dict[str, bytes] | None = None
    ) -> None:
        idx = int(step_record["step"])
        if images:
            self.images.setdefault(session_id, {})[idx] = dict(images)
        with self.lock:
            self.data["steps"].append(step_record)
            self.data["step_count"] = idx
            self.data["elapsed_s"] = round(time.monotonic() - self.data["started_at"], 1)

    def snapshot(self, *, user_id: str | None = None) -> dict[str, Any]:
        with self.lock:
            if user_id and self.owner_user_id and self.owner_user_id != user_id:
                return _empty_snapshot()
            snap = copy.deepcopy(self.data)
            if snap["running"] and snap["started_at"]:
                snap["elapsed_s"] = round(time.monotonic() - snap["started_at"], 1)
            return snap

    def finish(self, status: str, summary: str, *, session_id: str | None = None) -> None:
        with self.lock:
            # 防止旧会话延迟收尾覆盖已启动的新会话状态
            if session_id is not None and self.data.get("session_id") not in (None, session_id):
                return
            self.running = False
            self.data["running"] = False
            self.data["status"] = status
            self.data["summary"] = summary
            if self.data.get("started_at"):
                self.data["elapsed_s"] = round(time.monotonic() - self.data["started_at"], 1)
            self._idle_event.set()

    def wait_idle(self, timeout_s: float = 1.5) -> bool:
        """等待正在收尾的会话释放运行锁。"""
        return self._idle_event.wait(max(0.0, float(timeout_s)))

    def request_abort(self) -> None:
        self.abort_event.set()
        with self.lock:
            # 界面立即停止轮询，运行守卫等 worker 退出后再释放
            self.data["running"] = False
            if self.data["status"] == "running":
                self.data["status"] = "aborted"
                self.data["summary"] = "收到急停指令，已中断"

    def image(
        self,
        session_id: str,
        step_idx: int,
        camera: str = "primary",
        *,
        user_id: str | None = None,
    ) -> bytes | None:
        with self.lock:
            owner = self.image_owners.get(session_id)
            if user_id and owner and owner != user_id:
                return None
            return self.images.get(session_id, {}).get(step_idx, {}).get(camera)


state = AgentRunState()
