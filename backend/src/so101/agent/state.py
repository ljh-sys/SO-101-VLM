"""智能体运行状态。"""
from __future__ import annotations

import copy
import threading
import time
from typing import Any


class AgentRunState:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.running = False
        self.abort_event = threading.Event()
        self.images: dict[str, dict[int, dict[str, bytes]]] = {}
        self.data: dict[str, Any] = {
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
        }

    def begin(
        self,
        session_id: str,
        instruction: str,
        dry_run: bool,
        max_motion_s: float,
    ) -> None:
        self.abort_event.clear()
        self.running = True
        self.images[session_id] = {}
        # 最多保留 5 个会话的图像缓存
        while len(self.images) > 5:
            oldest = next(iter(self.images))
            if oldest == session_id:
                break
            self.images.pop(oldest, None)
        with self.lock:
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
                }
            )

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

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            snap = copy.deepcopy(self.data)
            if snap["running"] and snap["started_at"]:
                snap["elapsed_s"] = round(time.monotonic() - snap["started_at"], 1)
            return snap

    def finish(self, status: str, summary: str) -> None:
        with self.lock:
            self.running = False
            self.data["running"] = False
            self.data["status"] = status
            self.data["summary"] = summary
            if self.data.get("started_at"):
                self.data["elapsed_s"] = round(time.monotonic() - self.data["started_at"], 1)

    def request_abort(self) -> None:
        self.abort_event.set()
        with self.lock:
            # 界面立即停止轮询，运行守卫等 worker 退出后再释放
            self.data["running"] = False
            if self.data["status"] == "running":
                self.data["status"] = "aborted"
                self.data["summary"] = "收到急停指令，已中断"

    def image(self, session_id: str, step_idx: int, camera: str = "primary") -> bytes | None:
        return self.images.get(session_id, {}).get(step_idx, {}).get(camera)


state = AgentRunState()
