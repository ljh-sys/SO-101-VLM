"""账号（一账号一套设备）数据库仓储（连接池 + 短期内存缓存 + token_version 吊销）。"""
from __future__ import annotations

import re
import threading
import time
import uuid
from datetime import datetime, timezone
from typing import Any

from so101.core.auth import (
    DEFAULT_PRIMARY_USER_ID,
    DEFAULT_PRIMARY_USERNAME,
    hash_password,
    verify_password,
)
from so101.repositories.database import Database, format_ts

_USERNAME_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_.-]{2,31}$")
_USER_CACHE_TTL_S = 30.0


_DUMMY_SCRYPT_HASH = hash_password("so101-timing-equalization-dummy")


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S")


class UserRepository:
    def __init__(self, db: Database) -> None:
        self._db = db
        self._cache_lock = threading.RLock()
        self._id_cache: dict[str, tuple[float, dict[str, Any]]] = {}

    @staticmethod
    def _to_public(row: Any) -> dict[str, Any]:
        return {
            "id": str(row["id"]),
            "username": str(row["username"]),
            "display_name": str(row["display_name"] or row["username"]),
            "device_label": str(row["device_label"] or ""),
            "is_admin": bool(row["is_admin"]),
            "token_version": int(row.get("token_version") or 1),
            "created_at": format_ts(row["created_at"]),
            "updated_at": format_ts(row["updated_at"]),
        }

    def invalidate_cache(self, user_id: str | None = None) -> None:
        with self._cache_lock:
            if user_id is None:
                self._id_cache.clear()
            else:
                self._id_cache.pop(user_id, None)

    def get_by_id(self, user_id: str, *, use_cache: bool = False) -> dict[str, Any] | None:
        if use_cache:
            now = time.monotonic()
            with self._cache_lock:
                hit = self._id_cache.get(user_id)
                if hit is not None and hit[0] > now:
                    return dict(hit[1])
        with self._db.connection() as conn:
            row = conn.execute("SELECT * FROM users WHERE id = ?", (user_id,)).fetchone()
        if row is None:
            self.invalidate_cache(user_id)
            return None
        public = self._to_public(row)
        with self._cache_lock:
            self._id_cache[user_id] = (time.monotonic() + _USER_CACHE_TTL_S, dict(public))
        return public

    def get_by_username(self, username: str) -> dict[str, Any] | None:
        clean = username.strip().lower()
        with self._db.connection() as conn:
            row = conn.execute("SELECT * FROM users WHERE username = ?", (clean,)).fetchone()
        return self._to_public(row) if row is not None else None

    def list_users(self) -> list[dict[str, Any]]:
        with self._db.connection() as conn:
            rows = conn.execute("SELECT * FROM users ORDER BY created_at ASC, username ASC").fetchall()
        return [self._to_public(r) for r in rows]

    def list_users_with_stats(self, *, keyword: str = "") -> list[dict[str, Any]]:
        """列出全部设备账号及各自名下的示教动作/会话/数据集/策略统计，支持按关键词模糊检索。"""
        kw = keyword.strip().lower()
        sql = """
            SELECT
                u.*,
                COALESCE(a.cnt, 0) AS action_count,
                COALESCE(s.cnt, 0) AS session_count,
                COALESCE(d.cnt, 0) AS dataset_count,
                COALESCE(p.cnt, 0) AS model_count
            FROM users u
            LEFT JOIN (SELECT user_id, COUNT(*) AS cnt FROM actions GROUP BY user_id) a ON a.user_id = u.id
            LEFT JOIN (SELECT user_id, COUNT(*) AS cnt FROM agent_sessions GROUP BY user_id) s ON s.user_id = u.id
            LEFT JOIN (SELECT user_id, COUNT(*) AS cnt FROM datasets GROUP BY user_id) d ON d.user_id = u.id
            LEFT JOIN (SELECT user_id, COUNT(*) AS cnt FROM policy_models GROUP BY user_id) p ON p.user_id = u.id
        """
        params: list[Any] = []
        if kw:
            like = f"%{kw}%"
            sql += " WHERE LOWER(u.username) LIKE ? OR LOWER(u.display_name) LIKE ? OR LOWER(u.device_label) LIKE ?"
            params.extend([like, like, like])
        sql += " ORDER BY u.is_admin DESC, u.created_at ASC, u.username ASC"
        with self._db.connection() as conn:
            rows = conn.execute(sql, tuple(params)).fetchall()
        out: list[dict[str, Any]] = []
        for r in rows:
            item = self._to_public(r)
            item["stats"] = {
                "actions": int(r["action_count"] or 0),
                "sessions": int(r["session_count"] or 0),
                "datasets": int(r["dataset_count"] or 0),
                "models": int(r["model_count"] or 0),
            }
            out.append(item)
        return out

    def count(self) -> int:
        with self._db.connection() as conn:
            row = conn.execute("SELECT COUNT(*) AS cnt FROM users").fetchone()
        return int(row["cnt"]) if row is not None else 0

    def ensure_user(
        self,
        *,
        user_id: str,
        username: str,
        password: str,
        display_name: str = "",
        device_label: str = "",
        is_admin: bool = False,
    ) -> dict[str, Any]:
        clean_user = username.strip().lower()
        existing = self.get_by_username(clean_user)
        if existing is not None:
            return existing
        now = _utc_now_iso()
        with self._db.connection() as conn:
            conn.execute(
                """
                INSERT INTO users (id, username, display_name, device_label, password_hash, is_admin, token_version, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, 1, ?, ?)
                ON CONFLICT(username) DO NOTHING
                """,
                (
                    user_id,
                    clean_user,
                    display_name.strip() or clean_user,
                    device_label.strip() or f"{clean_user} 设备",
                    hash_password(password),
                    bool(is_admin),
                    now,
                    now,
                ),
            )
        user = self.get_by_username(clean_user)
        assert user is not None
        self.invalidate_cache(user["id"])
        return user

    def create_user(
        self,
        *,
        username: str,
        password: str,
        display_name: str = "",
        device_label: str = "",
        is_admin: bool = False,
    ) -> dict[str, Any]:
        clean_user = username.strip().lower()
        if not _USERNAME_RE.fullmatch(clean_user):
            raise ValueError("账号名需为 3~32 位字母、数字、下划线或短横线，且以字母或数字开头")
        if len(password) < 6 or len(password) > 128:
            raise ValueError("密码长度需在 6~128 位之间")
        if self.get_by_username(clean_user) is not None:
            raise FileExistsError(f"账号 {clean_user} 已存在")

        uid = DEFAULT_PRIMARY_USER_ID if clean_user == DEFAULT_PRIMARY_USERNAME else f"u_{uuid.uuid4().hex[:10]}"
        now = _utc_now_iso()
        with self._db.connection() as conn:
            conn.execute(
                """
                INSERT INTO users (id, username, display_name, device_label, password_hash, is_admin, token_version, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, 1, ?, ?)
                """,
                (
                    uid,
                    clean_user,
                    display_name.strip() or clean_user,
                    device_label.strip() or f"{clean_user} 的 SO-101 工作台",
                    hash_password(password),
                    bool(is_admin),
                    now,
                    now,
                ),
            )
        created = self.get_by_id(uid)
        assert created is not None
        return created

    def authenticate(self, username: str, password: str) -> dict[str, Any] | None:
        clean = username.strip().lower()
        with self._db.connection() as conn:
            row = conn.execute("SELECT * FROM users WHERE username = ?", (clean,)).fetchone()
        if row is None:
            # 对不存在的账号执行一次等价 scrypt 校验，消除用户名枚举计时侧信道
            verify_password(password, _DUMMY_SCRYPT_HASH)
            return None
        if not verify_password(password, str(row["password_hash"])):
            return None
        public = self._to_public(row)
        with self._cache_lock:
            self._id_cache[public["id"]] = (time.monotonic() + _USER_CACHE_TTL_S, dict(public))
        return public

    def update_profile(self, user_id: str, *, display_name: str | None = None, device_label: str | None = None) -> dict[str, Any]:
        cur = self.get_by_id(user_id)
        if cur is None:
            raise FileNotFoundError("账号不存在")
        new_display = cur["display_name"] if display_name is None else (display_name.strip() or cur["username"])
        new_device = cur["device_label"] if device_label is None else device_label.strip()
        with self._db.connection() as conn:
            conn.execute(
                "UPDATE users SET display_name = ?, device_label = ?, updated_at = ? WHERE id = ?",
                (new_display, new_device, _utc_now_iso(), user_id),
            )
        self.invalidate_cache(user_id)
        updated = self.get_by_id(user_id)
        assert updated is not None
        return updated

    def change_password(self, user_id: str, *, old_password: str, new_password: str) -> int:
        """修改密码并递增 token_version（立即作废其他设备已签发的旧 Token），返回最新版本号。"""
        if len(new_password) < 6 or len(new_password) > 128:
            raise ValueError("新密码长度需在 6~128 位之间")
        with self._db.connection() as conn:
            row = conn.execute("SELECT password_hash FROM users WHERE id = ?", (user_id,)).fetchone()
            if row is None:
                raise FileNotFoundError("账号不存在")
            if not verify_password(old_password, str(row["password_hash"])):
                raise ValueError("原密码不正确")
            updated_row = conn.execute(
                "UPDATE users SET password_hash = ?, token_version = COALESCE(token_version, 1) + 1, updated_at = ? "
                "WHERE id = ? RETURNING token_version",
                (hash_password(new_password), _utc_now_iso(), user_id),
            ).fetchone()
        self.invalidate_cache(user_id)
        return int(updated_row["token_version"]) if updated_row is not None else 1

    def bump_token_version(self, user_id: str) -> int:
        """递增账号 token_version，强制吊销该账号所有已签发 Token（踢出全部设备）。"""
        with self._db.connection() as conn:
            row = conn.execute(
                "UPDATE users SET token_version = COALESCE(token_version, 1) + 1, updated_at = ? "
                "WHERE id = ? RETURNING token_version",
                (_utc_now_iso(), user_id),
            ).fetchone()
        self.invalidate_cache(user_id)
        if row is None:
            raise FileNotFoundError("账号不存在")
        return int(row["token_version"])

    def update_user_admin(
        self,
        user_id: str,
        *,
        username: str | None = None,
        display_name: str | None = None,
        device_label: str | None = None,
        new_password: str | None = None,
    ) -> dict[str, Any]:
        """编辑任意设备账号资料或重置密码（重置密码同时递增 token_version）。"""
        cur = self.get_by_id(user_id)
        if cur is None:
            raise FileNotFoundError("账号不存在")

        new_username = cur["username"]
        if username is not None:
            clean_user = username.strip().lower()
            if not _USERNAME_RE.fullmatch(clean_user):
                raise ValueError("账号名需为 3~32 位字母、数字、下划线或短横线，且以字母或数字开头")
            if clean_user != cur["username"]:
                other = self.get_by_username(clean_user)
                if other is not None and other["id"] != user_id:
                    raise FileExistsError(f"账号 {clean_user} 已存在")
            new_username = clean_user

        new_display = cur["display_name"] if display_name is None else (display_name.strip() or new_username)
        new_device = cur["device_label"] if device_label is None else device_label.strip()

        if new_password is not None and new_password != "":
            if len(new_password) < 6 or len(new_password) > 128:
                raise ValueError("密码长度需在 6~128 位之间")

        with self._db.connection() as conn:
            now = _utc_now_iso()
            if new_password is not None and new_password != "":
                conn.execute(
                    """
                    UPDATE users
                    SET username = ?, display_name = ?, device_label = ?,
                        password_hash = ?, token_version = COALESCE(token_version, 1) + 1, updated_at = ?
                    WHERE id = ?
                    """,
                    (new_username, new_display, new_device, hash_password(new_password), now, user_id),
                )
            else:
                conn.execute(
                    """
                    UPDATE users
                    SET username = ?, display_name = ?, device_label = ?, updated_at = ?
                    WHERE id = ?
                    """,
                    (new_username, new_display, new_device, now, user_id),
                )
        self.invalidate_cache(user_id)
        updated = self.get_by_id(user_id)
        assert updated is not None
        return updated

    def delete_user(self, user_id: str) -> dict[str, Any]:
        """删除任意设备账号及其全部级联数据库记录。"""
        target = self.get_by_id(user_id)
        if target is None:
            raise FileNotFoundError("账号不存在")
        with self._db.connection() as conn:
            conn.execute("DELETE FROM users WHERE id = ?", (user_id,))
        self.invalidate_cache(user_id)
        return target
