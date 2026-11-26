"""键值配置持久化。"""
from __future__ import annotations

import sqlite3
from typing import Iterable

from so101.repositories.database import Database


class SettingsRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    def get(self, key: str, default: str | None = None) -> str | None:
        conn = self._db.connect()
        with self._db.lock:
            row = conn.execute("SELECT value FROM settings WHERE key = ?", (key,)).fetchone()
        return row["value"] if row else default

    def get_many(self, keys: Iterable[str]) -> dict[str, str]:
        key_list = list(keys)
        if not key_list:
            return {}
        placeholders = ",".join("?" for _ in key_list)
        conn = self._db.connect()
        with self._db.lock:
            rows: list[sqlite3.Row] = conn.execute(
                f"SELECT key, value FROM settings WHERE key IN ({placeholders})", key_list
            ).fetchall()
        return {row["key"]: row["value"] for row in rows}

    def set(self, key: str, value: str) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute(
                "INSERT INTO settings (key, value) VALUES (?, ?) "
                "ON CONFLICT(key) DO UPDATE SET value = excluded.value",
                (key, value),
            )

    def delete(self, key: str) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute("DELETE FROM settings WHERE key = ?", (key,))
