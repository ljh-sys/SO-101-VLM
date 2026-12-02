"""按账号隔离的策略模型元数据仓储（PostgreSQL 16 原生 JSONB/TIMESTAMPTZ）。"""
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
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            rows = conn.execute(
                "SELECT * FROM policy_models WHERE user_id = ? ORDER BY updated_at DESC, id ASC",
                (uid,),
            ).fetchall()
        return [self._row_to_model(r) for r in rows]

    def get(self, model_id: str, *, user_id: str | None = None) -> dict[str, Any] | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = conn.execute(
                "SELECT * FROM policy_models WHERE user_id = ? AND id = ?",
                (uid, model_id),
            ).fetchone()
        return self._row_to_model(row) if row is not None else None

    def upsert(self, item: dict[str, Any], *, user_id: str | None = None) -> None:
        uid = user_id or str(item.get("user_id") or "") or get_current_user_id()
        with self._db.connection() as conn:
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
                    str(item["id"]),
                    str(item.get("name") or item["id"]),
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
                    str(item.get("storage_prefix") or f"models/{item['id']}"),
                    str(item.get("weights_etag") or ""),
                    str(item.get("readme") or ""),
                    Jsonb(item.get("files") or []),
                    str(item.get("created_at") or ""),
                    str(item.get("updated_at") or ""),
                ),
            )

    def delete(self, model_id: str, *, user_id: str | None = None) -> bool:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            cur = conn.execute(
                "DELETE FROM policy_models WHERE user_id = ? AND id = ?",
                (uid, model_id),
            )
        return cur.rowcount > 0
