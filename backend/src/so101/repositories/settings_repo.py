"""按账号隔离的键值配置持久化（PostgreSQL 连接池 + 写穿透短期内存缓存）。"""
from __future__ import annotations

import threading
import time
from typing import Any, Iterable

from so101.core.auth import get_current_user_id
from so101.repositories.database import Database

_MISSING = object()
_SETTINGS_CACHE_TTL_S = 15.0


class SettingsRepository:
    def __init__(self, db: Database, *, cache_ttl_s: float = _SETTINGS_CACHE_TTL_S) -> None:
        self._db = db
        self._cache_ttl_s = max(0.0, float(cache_ttl_s))
        self._cache_lock = threading.RLock()
        # (user_id, key) -> (expire_monotonic, value_or_MISSING)
        self._cache: dict[tuple[str, str], tuple[float, Any]] = {}

    def invalidate_cache(self, user_id: str | None = None, key: str | None = None) -> None:
        with self._cache_lock:
            if user_id is None:
                self._cache.clear()
            elif key is None:
                for ck in [k for k in self._cache if k[0] == user_id]:
                    self._cache.pop(ck, None)
            else:
                self._cache.pop((user_id, key), None)

    def get(self, key: str, default: str | None = None, *, user_id: str | None = None) -> str | None:
        uid = user_id or get_current_user_id()
        ck = (uid, key)
        if self._cache_ttl_s > 0.0:
            now = time.monotonic()
            with self._cache_lock:
                hit = self._cache.get(ck)
                if hit is not None and hit[0] > now:
                    return default if hit[1] is _MISSING else str(hit[1])

        with self._db.connection() as conn:
            row = conn.execute(
                "SELECT value FROM settings WHERE user_id = ? AND key = ?",
                (uid, key),
            ).fetchone()
        val: Any = str(row["value"]) if row else _MISSING
        if self._cache_ttl_s > 0.0:
            with self._cache_lock:
                self._cache[ck] = (time.monotonic() + self._cache_ttl_s, val)
        return default if val is _MISSING else str(val)

    def get_many(self, keys: Iterable[str], *, user_id: str | None = None) -> dict[str, str]:
        uid = user_id or get_current_user_id()
        key_list = list(dict.fromkeys(keys))
        if not key_list:
            return {}

        result: dict[str, str] = {}
        missing_keys: list[str] = []
        now = time.monotonic()
        if self._cache_ttl_s > 0.0:
            with self._cache_lock:
                for k in key_list:
                    hit = self._cache.get((uid, k))
                    if hit is not None and hit[0] > now:
                        if hit[1] is not _MISSING:
                            result[k] = str(hit[1])
                    else:
                        missing_keys.append(k)
        else:
            missing_keys = key_list

        if missing_keys:
            placeholders = ",".join("?" for _ in missing_keys)
            with self._db.connection() as conn:
                rows = conn.execute(
                    f"SELECT key, value FROM settings WHERE user_id = ? AND key IN ({placeholders})",
                    [uid, *missing_keys],
                ).fetchall()
            fetched = {str(row["key"]): str(row["value"]) for row in rows}
            result.update(fetched)
            if self._cache_ttl_s > 0.0:
                exp = time.monotonic() + self._cache_ttl_s
                with self._cache_lock:
                    for k in missing_keys:
                        self._cache[(uid, k)] = (exp, fetched[k] if k in fetched else _MISSING)

        return result

    def set(self, key: str, value: str, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute(
                "INSERT INTO settings (user_id, key, value, updated_at) VALUES (?, ?, ?, NOW()) "
                "ON CONFLICT(user_id, key) DO UPDATE SET value = excluded.value, updated_at = NOW()",
                (uid, key, value),
            )
        if self._cache_ttl_s > 0.0:
            with self._cache_lock:
                self._cache[(uid, key)] = (time.monotonic() + self._cache_ttl_s, str(value))

    def delete(self, key: str, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute("DELETE FROM settings WHERE user_id = ? AND key = ?", (uid, key))
        if self._cache_ttl_s > 0.0:
            with self._cache_lock:
                self._cache[(uid, key)] = (time.monotonic() + self._cache_ttl_s, _MISSING)
