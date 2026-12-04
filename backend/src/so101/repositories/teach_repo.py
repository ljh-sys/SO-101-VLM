"""按账号隔离的示教动作与位置持久化（PostgreSQL 连接池）。"""
from __future__ import annotations

import uuid
from typing import Any

from so101.core.auth import get_current_user_id
from so101.domain.servo import POSITION_CENTER
from so101.repositories.database import Database, DbConnectionAdapter

HOME_ID = "home"
HOME_NAME = "初始位姿"


class TeachRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_action(conn: DbConnectionAdapter, uid: str, row: Any) -> dict[str, Any]:
        pos_rows = conn.execute(
            "SELECT servo_id, position FROM action_positions WHERE user_id = ? AND action_id = ? ORDER BY servo_id",
            (uid, row["id"]),
        ).fetchall()
        positions = {str(r["servo_id"]): int(r["position"]) for r in pos_rows}
        is_home = str(row["id"]) == HOME_ID
        return {
            "id": str(row["id"]),
            "name": str(row["name"]),
            "locked": False if is_home else bool(row["locked"]),
            "is_home": is_home,
            "duration_ms": int(row["duration_ms"]),
            "positions": positions,
        }

    @staticmethod
    def _fetch_row(conn: DbConnectionAdapter, uid: str, action_id: str) -> Any:
        return conn.execute(
            "SELECT id, name, locked, duration_ms FROM actions WHERE user_id = ? AND id = ?",
            (uid, action_id),
        ).fetchone()

    def ensure_home(self, ids: list[int], *, user_id: str | None = None) -> None:
        """显式初始化默认初始位姿（仅保留给显式调用/兼容测试，常规流程不再自动创建）。"""
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = conn.execute(
                "SELECT id FROM actions WHERE user_id = ? AND id = ?",
                (uid, HOME_ID),
            ).fetchone()
            if row is None:
                conn.execute(
                    "INSERT INTO actions (user_id, id, name, locked, duration_ms, sort_order, updated_at) "
                    "VALUES (?, ?, ?, FALSE, 1200, 0, NOW()) ON CONFLICT(user_id, id) DO NOTHING",
                    (uid, HOME_ID, HOME_NAME),
                )
            else:
                conn.execute(
                    "UPDATE actions SET locked = FALSE, updated_at = NOW() WHERE user_id = ? AND id = ?",
                    (uid, HOME_ID),
                )
            for sid in ids:
                conn.execute(
                    "INSERT INTO action_positions (user_id, action_id, servo_id, position) "
                    "VALUES (?, ?, ?, ?) ON CONFLICT(user_id, action_id, servo_id) DO NOTHING",
                    (uid, HOME_ID, sid, POSITION_CENTER),
                )

    def list_actions(self, *, user_id: str | None = None) -> list[dict[str, Any]]:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            rows = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE user_id = ? ORDER BY sort_order ASC, id ASC",
                (uid,),
            ).fetchall()
            return [self._row_to_action(conn, uid, row) for row in rows]

    def get_action(self, action_id: str, *, user_id: str | None = None) -> dict[str, Any] | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = self._fetch_row(conn, uid, action_id)
            return None if row is None else self._row_to_action(conn, uid, row)

    def get_home_action(self, *, user_id: str | None = None) -> dict[str, Any] | None:
        """查询当前账号已示教的初始位姿；未示教时返回 None。"""
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = self._fetch_row(conn, uid, HOME_ID)
            if row is None:
                row = conn.execute(
                    "SELECT id, name, locked, duration_ms FROM actions "
                    "WHERE user_id = ? AND name = ? ORDER BY sort_order ASC, id ASC LIMIT 1",
                    (uid, HOME_NAME),
                ).fetchone()
            return None if row is None else self._row_to_action(conn, uid, row)

    def create_action(
        self,
        name: str,
        positions: dict[str, int],
        *,
        is_home: bool = False,
        user_id: str | None = None,
    ) -> dict[str, Any]:
        uid = user_id or get_current_user_id()
        clean_name = name.strip()
        with self._db.connection() as conn:
            existing_home = self._fetch_row(conn, uid, HOME_ID)
            save_as_home = bool(is_home) or (clean_name == HOME_NAME and existing_home is None)
            if save_as_home:
                action_id = HOME_ID
                if existing_home is None:
                    conn.execute(
                        "INSERT INTO actions (user_id, id, name, locked, duration_ms, sort_order, updated_at) "
                        "VALUES (?, ?, ?, FALSE, 1200, 0, NOW())",
                        (uid, action_id, clean_name or HOME_NAME),
                    )
                else:
                    conn.execute(
                        "UPDATE actions SET name = ?, locked = FALSE, sort_order = 0, updated_at = NOW() "
                        "WHERE user_id = ? AND id = ?",
                        (clean_name or HOME_NAME, uid, action_id),
                    )
                conn.execute(
                    "DELETE FROM action_positions WHERE user_id = ? AND action_id = ?",
                    (uid, action_id),
                )
            else:
                action_id = uuid.uuid4().hex[:8]
                max_row = conn.execute(
                    "SELECT COALESCE(MAX(sort_order), 0) AS max_order FROM actions WHERE user_id = ?",
                    (uid,),
                ).fetchone()
                max_order = int(max_row["max_order"]) if max_row is not None else 0
                conn.execute(
                    "INSERT INTO actions (user_id, id, name, locked, duration_ms, sort_order, updated_at) "
                    "VALUES (?, ?, ?, FALSE, 1200, ?, NOW())",
                    (uid, action_id, clean_name, max_order + 1),
                )
            conn.executemany(
                "INSERT INTO action_positions (user_id, action_id, servo_id, position) VALUES (?, ?, ?, ?)",
                [(uid, action_id, int(k), max(0, min(4095, int(v)))) for k, v in positions.items()],
            )
            row = self._fetch_row(conn, uid, action_id)
            assert row is not None
            return self._row_to_action(conn, uid, row)

    def update_action(
        self,
        action_id: str,
        name: str | None,
        positions: dict[str, int] | None,
        *,
        user_id: str | None = None,
    ) -> dict[str, Any] | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = self._fetch_row(conn, uid, action_id)
            if row is None:
                return None
            if name is not None:
                conn.execute(
                    "UPDATE actions SET name = ?, updated_at = NOW() WHERE user_id = ? AND id = ?",
                    (name.strip(), uid, action_id),
                )
            if positions is not None:
                conn.execute("DELETE FROM action_positions WHERE user_id = ? AND action_id = ?", (uid, action_id))
                conn.executemany(
                    "INSERT INTO action_positions (user_id, action_id, servo_id, position) VALUES (?, ?, ?, ?)",
                    [(uid, action_id, int(k), max(0, min(4095, int(v)))) for k, v in positions.items()],
                )
            row = self._fetch_row(conn, uid, action_id)
            assert row is not None
            return self._row_to_action(conn, uid, row)

    def delete_action(self, action_id: str, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute("DELETE FROM actions WHERE user_id = ? AND id = ?", (uid, action_id))

    def write_positions(self, action_id: str, positions: dict[str, int], *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute("DELETE FROM action_positions WHERE user_id = ? AND action_id = ?", (uid, action_id))
            conn.executemany(
                "INSERT INTO action_positions (user_id, action_id, servo_id, position) VALUES (?, ?, ?, ?)",
                [(uid, action_id, int(k), max(0, min(4095, int(v)))) for k, v in positions.items()],
            )

    @staticmethod
    def missing_servos(action: dict[str, Any], ids: list[int]) -> list[int]:
        return sorted({int(sid) for sid in action["positions"]} - set(ids))
