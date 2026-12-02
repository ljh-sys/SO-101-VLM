"""按账号隔离的键值配置持久化（PostgreSQL 连接池）。"""
from __future__ import annotations

from typing import Iterable

from so101.core.auth import get_current_user_id
from so101.repositories.database import Database


class SettingsRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    def get(self, key: str, default: str | None = None, *, user_id: str | None = None) -> str | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = conn.execute(
                "SELECT value FROM settings WHERE user_id = ? AND key = ?",
                (uid, key),
            ).fetchone()
        return str(row["value"]) if row else default

    def get_many(self, keys: Iterable[str], *, user_id: str | None = None) -> dict[str, str]:
        uid = user_id or get_current_user_id()
        key_list = list(keys)
        if not key_list:
            return {}
        placeholders = ",".join("?" for _ in key_list)
        with self._db.connection() as conn:
            rows = conn.execute(
                f"SELECT key, value FROM settings WHERE user_id = ? AND key IN ({placeholders})",
                [uid, *key_list],
            ).fetchall()
        return {str(row["key"]): str(row["value"]) for row in rows}

    def set(self, key: str, value: str, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute(
                "INSERT INTO settings (user_id, key, value, updated_at) VALUES (?, ?, ?, NOW()) "
                "ON CONFLICT(user_id, key) DO UPDATE SET value = excluded.value, updated_at = NOW()",
                (uid, key, value),
            )

    def delete(self, key: str, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute("DELETE FROM settings WHERE user_id = ? AND key = ?", (uid, key))
