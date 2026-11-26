"""示教动作与位置持久化。"""
from __future__ import annotations

import sqlite3
import uuid
from typing import Any

from so101.domain.servo import POSITION_CENTER
from so101.repositories.database import Database

HOME_ID = "home"
HOME_NAME = "初始位姿"


class TeachRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_action(conn: sqlite3.Connection, row: sqlite3.Row) -> dict[str, Any]:
        positions = {
            str(r["servo_id"]): r["position"]
            for r in conn.execute(
                "SELECT servo_id, position FROM action_positions WHERE action_id = ? ORDER BY servo_id",
                (row["id"],),
            )
        }
        return {
            "id": row["id"],
            "name": row["name"],
            "locked": bool(row["locked"]),
            "duration_ms": row["duration_ms"],
            "positions": positions,
        }

    @staticmethod
    def _fetch_row(conn: sqlite3.Connection, action_id: str) -> sqlite3.Row | None:
        return conn.execute(
            "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
        ).fetchone()

    def ensure_home(self, ids: list[int]) -> None:
        conn = self._db.connect()
        with self._db.lock:
            row = conn.execute("SELECT id FROM actions WHERE id = ?", (HOME_ID,)).fetchone()
            if row is None:
                with conn:
                    conn.execute(
                        "INSERT INTO actions (id, name, locked, duration_ms, sort_order) VALUES (?, ?, 1, 1200, 0)",
                        (HOME_ID, HOME_NAME),
                    )
                    for sid in ids:
                        conn.execute(
                            "INSERT INTO action_positions (action_id, servo_id, position) VALUES (?, ?, ?)",
                            (HOME_ID, sid, POSITION_CENTER),
                        )
            else:
                with conn:
                    conn.execute("UPDATE actions SET locked = 1 WHERE id = ?", (HOME_ID,))
                    for sid in ids:
                        conn.execute(
                            "INSERT OR IGNORE INTO action_positions (action_id, servo_id, position) VALUES (?, ?, ?)",
                            (HOME_ID, sid, POSITION_CENTER),
                        )

    def list_actions(self) -> list[dict[str, Any]]:
        conn = self._db.connect()
        with self._db.lock:
            rows = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions ORDER BY sort_order, rowid"
            ).fetchall()
            return [self._row_to_action(conn, row) for row in rows]

    def get_action(self, action_id: str) -> dict[str, Any] | None:
        conn = self._db.connect()
        with self._db.lock:
            row = self._fetch_row(conn, action_id)
            return None if row is None else self._row_to_action(conn, row)

    def create_action(self, name: str, positions: dict[str, int]) -> dict[str, Any]:
        action_id = uuid.uuid4().hex[:8]
        conn = self._db.connect()
        with self._db.lock:
            max_order = conn.execute("SELECT COALESCE(MAX(sort_order), 0) FROM actions").fetchone()[0]
            with conn:
                conn.execute(
                    "INSERT INTO actions (id, name, locked, duration_ms, sort_order) VALUES (?, ?, 0, 1200, ?)",
                    (action_id, name.strip(), max_order + 1),
                )
            self.write_positions(action_id, positions)
            row = self._fetch_row(conn, action_id)
            assert row is not None
            return self._row_to_action(conn, row)

    def update_action(self, action_id: str, name: str | None, positions: dict[str, int] | None) -> dict[str, Any] | None:
        conn = self._db.connect()
        with self._db.lock:
            row = self._fetch_row(conn, action_id)
            if row is None:
                return None
            with conn:
                if name is not None:
                    conn.execute("UPDATE actions SET name = ? WHERE id = ?", (name.strip(), action_id))
            if positions is not None:
                self.write_positions(action_id, positions)
            row = self._fetch_row(conn, action_id)
            assert row is not None
            return self._row_to_action(conn, row)

    def delete_action(self, action_id: str) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute("DELETE FROM actions WHERE id = ?", (action_id,))

    def write_positions(self, action_id: str, positions: dict[str, int]) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute("DELETE FROM action_positions WHERE action_id = ?", (action_id,))
            conn.executemany(
                "INSERT INTO action_positions (action_id, servo_id, position) VALUES (?, ?, ?)",
                [(action_id, int(k), max(0, min(4095, int(v)))) for k, v in positions.items()],
            )

    @staticmethod
    def missing_servos(action: dict[str, Any], ids: list[int]) -> list[int]:
        return sorted({int(sid) for sid in action["positions"]} - set(ids))
