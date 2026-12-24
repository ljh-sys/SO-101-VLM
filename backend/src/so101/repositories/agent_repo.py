"""按账号隔离的智能体会话与步骤持久化（PostgreSQL 16 原生 BOOLEAN/JSONB/TIMESTAMPTZ）。"""
from __future__ import annotations

import json
from typing import Any

from psycopg.types.json import Jsonb

from so101.core.auth import get_current_user_id
from so101.repositories.database import Database, format_ts


def _parse_json_value(val: Any, fallback: Any) -> Any:
    if isinstance(val, (dict, list)):
        return val
    if isinstance(val, str):
        s = val.strip()
        if s:
            try:
                return json.loads(s)
            except Exception:
                pass
    return fallback


def _norm_row(r: Any) -> dict[str, Any]:
    out = dict(r)
    for k in ("started_at", "ended_at", "created_at"):
        if k in out and out[k] is not None:
            out[k] = format_ts(out[k])
    for k in ("tool_args", "result"):
        if k in out and isinstance(out[k], (dict, list)):
            out[k] = json.dumps(out[k], ensure_ascii=False)
    return out


class AgentRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    def create_session(
        self,
        session_id: str,
        instruction: str,
        model_name: str,
        dry_run: bool = False,
        *,
        user_id: str | None = None,
    ) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute(
                "INSERT INTO agent_sessions (id, user_id, instruction, model_name, dry_run, status) "
                "VALUES (?, ?, ?, ?, ?, 'running')",
                (session_id, uid, instruction, model_name, bool(dry_run)),
            )

    def finish_session(self, session_id: str, status: str, summary: str, total_steps: int) -> None:
        with self._db.connection() as conn:
            conn.execute(
                "UPDATE agent_sessions SET status = ?, summary = ?, total_steps = ?, ended_at = NOW() WHERE id = ?",
                (status, summary or "", max(0, int(total_steps)), session_id),
            )

    def recover_stale_running_sessions(
        self,
        *,
        stale_minutes: int = 15,
        reason: str = "服务重启或异常中断，会话已自动收敛",
    ) -> int:
        mins = max(1, int(stale_minutes))
        with self._db.connection() as conn:
            cur = conn.execute(
                "UPDATE agent_sessions AS s "
                "SET status = 'aborted', "
                "    summary = CASE WHEN COALESCE(TRIM(s.summary), '') = '' THEN ? ELSE s.summary END, "
                "    total_steps = GREATEST("
                "        s.total_steps, "
                "        COALESCE((SELECT COUNT(*) FROM agent_steps st WHERE st.session_id = s.id), 0)"
                "    ), "
                "    ended_at = COALESCE(s.ended_at, NOW()) "
                "WHERE s.status = 'running' "
                "  AND COALESCE("
                "      (SELECT MAX(st.created_at) FROM agent_steps st WHERE st.session_id = s.id), "
                "      s.started_at"
                "  ) < NOW() - (? * INTERVAL '1 minute')",
                (reason, mins),
            )
            return int(cur.rowcount or 0)

    def add_step(
        self,
        session_id: str,
        step_index: int,
        tool_name: str,
        tool_args_json: str | dict[str, Any],
        thought: str,
        result_json: str | dict[str, Any],
        tcp_xyz: tuple[float, float, float],
        holding: bool = False,
        blocked: bool = False,
        latency_ms: int = 0,
    ) -> None:
        args_obj = _parse_json_value(tool_args_json, {})
        res_obj = _parse_json_value(result_json, {})
        with self._db.connection() as conn:
            conn.execute(
                "INSERT INTO agent_steps "
                "(session_id, step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (
                    session_id,
                    max(0, int(step_index)),
                    tool_name,
                    Jsonb(args_obj),
                    thought or "",
                    Jsonb(res_obj),
                    float(tcp_xyz[0]),
                    float(tcp_xyz[1]),
                    float(tcp_xyz[2]),
                    bool(holding),
                    bool(blocked),
                    max(0, int(latency_ms)),
                ),
            )

    def recent_sessions(self, limit: int = 10, *, user_id: str | None = None) -> list[dict[str, Any]]:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            rows = conn.execute(
                "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
                "FROM agent_sessions WHERE user_id = ? ORDER BY started_at DESC, id DESC LIMIT ?",
                (uid, int(limit)),
            ).fetchall()
        return [_norm_row(r) for r in rows]

    def session_detail(self, session_id: str, *, user_id: str | None = None) -> dict[str, Any] | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            s_row = conn.execute(
                "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
                "FROM agent_sessions WHERE id = ? AND user_id = ?",
                (session_id, uid),
            ).fetchone()
            if s_row is None:
                return None
            step_rows = conn.execute(
                "SELECT step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms, created_at "
                "FROM agent_steps WHERE session_id = ? ORDER BY step_index ASC, id ASC",
                (session_id,),
            ).fetchall()
        return {
            "session": _norm_row(s_row),
            "steps": [_norm_row(r) for r in step_rows],
        }
