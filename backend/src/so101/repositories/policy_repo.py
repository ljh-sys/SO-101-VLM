"""全局共享的策略模型元数据仓储（PostgreSQL 16 原生 JSONB/TIMESTAMPTZ；任何账号上传的模型对所有账号可见）。"""
from __future__ import annotations

import json
from typing import Any

from psycopg.types.json import Jsonb

from so101.core.auth import get_current_user_id
from so101.repositories.database import Database, format_ts


def _as_list(raw: Any) -> list[Any]:
    if isinstance(raw, list):
        return raw
    try:
        parsed = json.loads(str(raw or "[]"))
        return parsed if isinstance(parsed, list) else []
    except Exception:
        return []


class PolicyRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_model(row: Any) -> dict[str, Any]:
        cam_keys = _as_list(row.get("camera_keys"))
        img_shape = _as_list(row.get("image_shape"))
        files = _as_list(row.get("files"))
        return {
            "user_id": str(row["user_id"]),
            "uploaded_by": str(row.get("uploaded_by") or ""),
            "id": str(row["id"]),
            "name": str(row["name"] or row["id"]),
            "type": str(row["model_type"] or "act"),
            "vision_backbone": str(row["vision_backbone"] or "resnet18"),
            "chunk_size": int(row["chunk_size"] or 50),
            "n_action_steps": int(row["n_action_steps"] or 50),
            "camera_keys": cam_keys,
            "image_shape": img_shape if img_shape else None,
            "state_dim": int(row["state_dim"] or 6),
            "action_dim": int(row["action_dim"] or 6),
            "size_mb": float(row["size_mb"] or 0.0),
            "storage_backend": str(row["storage_backend"] or "oss"),
            "storage_prefix": str(row["storage_prefix"] or f"models/{row['id']}"),
            "weights_etag": str(row["weights_etag"] or ""),
            "readme": str(row["readme"] or ""),
            "files": files,
            "created_at": format_ts(row["created_at"]),
            "updated_at": format_ts(row["updated_at"]),
        }

    def list_all(self, *, user_id: str | None = None) -> list[dict[str, Any]]:
        """返回策略模型列表；默认全局共享（返回所有账号上传的模型，按 id 去重取最新），显式传 user_id 时按上传者过滤。"""
        with self._db.connection() as conn:
            if user_id is not None:
                rows = conn.execute(
                    """
                    SELECT pm.*, COALESCE(u.username, '') AS uploaded_by
                    FROM policy_models pm
                    LEFT JOIN users u ON u.id = pm.user_id
                    WHERE pm.user_id = ?
                    ORDER BY pm.updated_at DESC, pm.id ASC
                    """,
                    (user_id,),
                ).fetchall()
            else:
                rows = conn.execute(
                    """
                    SELECT pm.*, COALESCE(u.username, '') AS uploaded_by
                    FROM policy_models pm
                    LEFT JOIN users u ON u.id = pm.user_id
                    ORDER BY pm.updated_at DESC, pm.id ASC
                    """,
                ).fetchall()
        out: list[dict[str, Any]] = []
        seen_ids: set[str] = set()
        for r in rows:
            item = self._row_to_model(r)
            if item["id"] in seen_ids:
                continue
            seen_ids.add(item["id"])
            out.append(item)
        return out

    def get(self, model_id: str, *, user_id: str | None = None) -> dict[str, Any] | None:
        """按模型标识查询元数据；默认全局可见，显式传 user_id 时按上传者限定。"""
        with self._db.connection() as conn:
            if user_id is not None:
                row = conn.execute(
                    """
                    SELECT pm.*, COALESCE(u.username, '') AS uploaded_by
                    FROM policy_models pm
                    LEFT JOIN users u ON u.id = pm.user_id
                    WHERE pm.user_id = ? AND pm.id = ?
                    """,
                    (user_id, model_id),
                ).fetchone()
            else:
                row = conn.execute(
                    """
                    SELECT pm.*, COALESCE(u.username, '') AS uploaded_by
                    FROM policy_models pm
                    LEFT JOIN users u ON u.id = pm.user_id
                    WHERE pm.id = ?
                    ORDER BY pm.updated_at DESC
                    LIMIT 1
                    """,
                    (model_id,),
                ).fetchone()
        return self._row_to_model(row) if row is not None else None

    def upsert(self, item: dict[str, Any], *, user_id: str | None = None) -> None:
        uid = user_id or str(item.get("user_id") or "") or get_current_user_id()
        mid = str(item["id"])
        with self._db.connection() as conn:
            # 保持同 model_id 全局唯一，避免不同账号覆盖上传后残留重复记录
            conn.execute(
                "DELETE FROM policy_models WHERE id = ? AND user_id <> ?",
                (mid, uid),
            )
            conn.execute(
                """
                INSERT INTO policy_models (
                    user_id, id, name, model_type, vision_backbone, chunk_size, n_action_steps,
                    camera_keys, image_shape, state_dim, action_dim, size_mb,
                    storage_backend, storage_prefix, weights_etag, readme, files,
                    created_at, updated_at
                ) VALUES (
                    ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?,
                    COALESCE(NULLIF(?, '')::timestamptz, NOW()),
                    COALESCE(NULLIF(?, '')::timestamptz, NOW())
                )
                ON CONFLICT(user_id, id) DO UPDATE SET
                    name = excluded.name,
                    model_type = excluded.model_type,
                    vision_backbone = excluded.vision_backbone,
                    chunk_size = excluded.chunk_size,
                    n_action_steps = excluded.n_action_steps,
                    camera_keys = excluded.camera_keys,
                    image_shape = excluded.image_shape,
                    state_dim = excluded.state_dim,
                    action_dim = excluded.action_dim,
                    size_mb = excluded.size_mb,
                    storage_backend = excluded.storage_backend,
                    storage_prefix = excluded.storage_prefix,
                    weights_etag = excluded.weights_etag,
                    readme = excluded.readme,
                    files = excluded.files,
                    updated_at = excluded.updated_at
                """,
                (
                    uid,
                    mid,
                    str(item.get("name") or mid),
                    str(item.get("type") or "act"),
                    str(item.get("vision_backbone") or "resnet18"),
                    int(item.get("chunk_size") or 50),
                    int(item.get("n_action_steps") or 50),
                    Jsonb(item.get("camera_keys") or []),
                    Jsonb(item.get("image_shape") or []),
                    int(item.get("state_dim") or 6),
                    int(item.get("action_dim") or 6),
                    float(item.get("size_mb") or 0.0),
                    str(item.get("storage_backend") or "oss"),
                    str(item.get("storage_prefix") or f"models/{mid}"),
                    str(item.get("weights_etag") or ""),
                    str(item.get("readme") or ""),
                    Jsonb(item.get("files") or []),
                    str(item.get("created_at") or ""),
                    str(item.get("updated_at") or ""),
                ),
            )

    def delete(self, model_id: str, *, user_id: str | None = None) -> bool:
        with self._db.connection() as conn:
            if user_id is not None:
                cur = conn.execute(
                    "DELETE FROM policy_models WHERE user_id = ? AND id = ?",
                    (user_id, model_id),
                )
            else:
                cur = conn.execute(
                    "DELETE FROM policy_models WHERE id = ?",
                    (model_id,),
                )
        return cur.rowcount > 0

    def reassign_user(self, from_user_id: str, to_user_id: str) -> int:
        """账号删除前将其上传的全局共享模型归属转交给留存账号，避免级联误删共享模型。"""
        if not from_user_id or not to_user_id or from_user_id == to_user_id:
            return 0
        with self._db.connection() as conn:
            cur = conn.execute(
                """
                UPDATE policy_models
                SET user_id = ?
                WHERE user_id = ?
                  AND NOT EXISTS (
                      SELECT 1 FROM policy_models p2
                      WHERE p2.user_id = ? AND p2.id = policy_models.id
                  )
                """,
                (to_user_id, from_user_id, to_user_id),
            )
        return int(cur.rowcount or 0)
