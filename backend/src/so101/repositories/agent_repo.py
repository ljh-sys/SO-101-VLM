"""智能体会话与步骤持久化。"""
from __future__ import annotations

from typing import Any

from so101.repositories.database import Database


class AgentRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    def create_session(self, session_id: str, instruction: str, model_name: str, dry_run: bool = False) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute(
                "INSERT INTO agent_sessions (id, instruction, model_name, dry_run, status) VALUES (?, ?, ?, ?, 'running')",
                (session_id, instruction, model_name, 1 if dry_run else 0),
            )

    def finish_session(self, session_id: str, status: str, summary: str, total_steps: int) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute(
                "UPDATE agent_sessions SET status = ?, summary = ?, total_steps = ?, ended_at = CURRENT_TIMESTAMP WHERE id = ?",
                (status, summary, int(total_steps), session_id),
            )

    def add_step(
        self,
        session_id: str,
        step_index: int,
        tool_name: str,
        tool_args_json: str,
        thought: str,
        result_json: str,
        tcp_xyz: tuple[float, float, float],
        holding: bool = False,
        blocked: bool = False,
        latency_ms: int = 0,
    ) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute(
                "INSERT INTO agent_steps "
                "(session_id, step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (
                    session_id,
                    int(step_index),
                    tool_name,
                    tool_args_json,
                    thought or "",
                    result_json,
                    float(tcp_xyz[0]),
                    float(tcp_xyz[1]),
                    float(tcp_xyz[2]),
                    1 if holding else 0,
                    1 if blocked else 0,
                    int(latency_ms),
                ),
            )

    def recent_sessions(self, limit: int = 10) -> list[dict[str, Any]]:
        conn = self._db.connect()
        with self._db.lock:
            rows = conn.execute(
                "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
                "FROM agent_sessions ORDER BY rowid DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [dict(r) for r in rows]

    def session_detail(self, session_id: str) -> dict[str, Any] | None:
        conn = self._db.connect()
        with self._db.lock:
            s_row = conn.execute(
                "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
                "FROM agent_sessions WHERE id = ?",
                (session_id,),
            ).fetchone()
            if s_row is None:
                return None
            step_rows = conn.execute(
                "SELECT step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms, created_at "
                "FROM agent_steps WHERE session_id = ? ORDER BY step_index ASC, id ASC",
                (session_id,),
            ).fetchall()
        return {
            "session": dict(s_row),
            "steps": [dict(r) for r in step_rows],
        }
