"""按账号隔离的数据集与 Episode 结构化元数据仓储（PostgreSQL 16 原生 BOOLEAN/JSONB/TIMESTAMPTZ）。"""
from __future__ import annotations

import json
from typing import Any

from psycopg.types.json import Jsonb

from so101.core.auth import get_current_user_id
from so101.repositories.database import Database, format_ts


class DatasetRepository:
    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_dataset(row: Any, episodes: list[dict[str, Any]]) -> dict[str, Any]:
        return {
            "user_id": str(row["user_id"]),
            "slug": str(row["slug"]),
            "name": str(row["name"]),
            "task": str(row["task"]),
            "scene_tag": str(row.get("scene_tag") or ""),
            "target_episodes": int(row["target_episodes"]),
            "fps": int(row["fps"]),
            "auto_return_scan": bool(row["auto_return_scan"]),
            "storage_backend": str(row["storage_backend"] or "oss"),
            "storage_prefix": str(row["storage_prefix"] or f"datasets/{row['slug']}"),
            "global_video_key": str(row.get("global_video_key") or ""),
            "created_at": format_ts(row["created_at"]),
            "updated_at": format_ts(row["updated_at"]),
            "episodes": episodes,
        }

    @staticmethod
    def _row_to_episode(row: Any, *, include_stats: bool = True) -> dict[str, Any]:
        stats: dict[str, Any] = {}
        if include_stats:
            raw_stats = row.get("stats")
            if isinstance(raw_stats, dict):
                stats = raw_stats
            else:
                try:
                    parsed = json.loads(str(raw_stats or "{}"))
                    stats = parsed if isinstance(parsed, dict) else {}
                except Exception:
                    stats = {}
        return {
            "episode_index": int(row["episode_index"]),
            "length": int(row["length"]),
            "session_id": str(row["session_id"] or ""),
            "steps": int(row["steps"] or 0),
            "summary": str(row["summary"] or ""),
            "parquet_key": str(row["parquet_key"] or ""),
            "video_key": str(row["video_key"] or ""),
            "raw_video_key": str(row.get("raw_video_key") or ""),
            "raw_duration_s": round(float(row.get("raw_duration_s") or 0.0), 2),
            "stats": stats,
            "created_at": format_ts(row["created_at"]),
        }

    def list_summaries(self, *, user_id: str | None = None) -> list[dict[str, Any]]:
        """轻量列表查询：数据库端聚合统计条数与时长，不传输全量 Episode 与 stats JSONB。"""
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            rows = conn.execute(
                """
                SELECT
                    d.user_id, d.slug, d.name, d.task, d.scene_tag, d.target_episodes, d.fps,
                    d.auto_return_scan, d.storage_backend, d.storage_prefix,
                    d.global_video_key, d.created_at, d.updated_at,
                    COALESCE(a.total_episodes, 0) AS total_episodes,
                    COALESCE(a.total_frames, 0) AS total_frames,
                    COALESCE(a.raw_duration_sum, 0.0) AS raw_duration_sum,
                    COALESCE(a.fallback_frames, 0) AS fallback_frames
                FROM datasets d
                LEFT JOIN (
                    SELECT
                        slug,
                        COUNT(*) AS total_episodes,
                        COALESCE(SUM(length), 0) AS total_frames,
                        COALESCE(SUM(CASE WHEN raw_duration_s > 0 THEN raw_duration_s ELSE 0 END), 0.0) AS raw_duration_sum,
                        COALESCE(SUM(CASE WHEN raw_duration_s > 0 THEN 0 ELSE length END), 0) AS fallback_frames
                    FROM dataset_episodes
                    WHERE user_id = ?
                    GROUP BY slug
                ) a ON a.slug = d.slug
                WHERE d.user_id = ?
                ORDER BY d.updated_at DESC, d.created_at DESC
                """,
                (uid, uid),
            ).fetchall()
        out: list[dict[str, Any]] = []
        for dr in rows:
            fps = max(int(dr["fps"]), 1)
            raw_sum = float(dr["raw_duration_sum"] or 0.0)
            fallback_frames = int(dr["fallback_frames"] or 0)
            item = self._row_to_dataset(dr, [])
            item["_agg"] = {
                "total_episodes": int(dr["total_episodes"] or 0),
                "total_frames": int(dr["total_frames"] or 0),
                "total_raw_duration_s": round(raw_sum + fallback_frames / float(fps), 1),
            }
            out.append(item)
        return out

    def list_all(self, *, user_id: str | None = None) -> list[dict[str, Any]]:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            ds_rows = conn.execute(
                "SELECT * FROM datasets WHERE user_id = ? ORDER BY updated_at DESC, created_at DESC",
                (uid,),
            ).fetchall()
            ep_rows = conn.execute(
                "SELECT * FROM dataset_episodes WHERE user_id = ? ORDER BY slug ASC, episode_index ASC",
                (uid,),
            ).fetchall()
        ep_map: dict[str, list[dict[str, Any]]] = {}
        for er in ep_rows:
            ep_map.setdefault(str(er["slug"]), []).append(self._row_to_episode(er))
        return [self._row_to_dataset(dr, ep_map.get(str(dr["slug"]), [])) for dr in ds_rows]

    def get(
        self,
        slug: str,
        *,
        user_id: str | None = None,
        include_episodes: bool = True,
        include_stats: bool = True,
    ) -> dict[str, Any] | None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            dr = conn.execute(
                "SELECT * FROM datasets WHERE user_id = ? AND slug = ?",
                (uid, slug),
            ).fetchone()
            if dr is None:
                return None
            if not include_episodes:
                return self._row_to_dataset(dr, [])
            if include_stats:
                ep_rows = conn.execute(
                    "SELECT * FROM dataset_episodes WHERE user_id = ? AND slug = ? ORDER BY episode_index ASC",
                    (uid, slug),
                ).fetchall()
            else:
                ep_rows = conn.execute(
                    """
                    SELECT episode_index, length, session_id, steps, summary,
                           parquet_key, video_key, raw_video_key, raw_duration_s, created_at
                    FROM dataset_episodes
                    WHERE user_id = ? AND slug = ?
                    ORDER BY episode_index ASC
                    """,
                    (uid, slug),
                ).fetchall()
        return self._row_to_dataset(
            dr,
            [self._row_to_episode(er, include_stats=include_stats) for er in ep_rows],
        )

    def get_episode(
        self,
        slug: str,
        episode_index: int,
        *,
        user_id: str | None = None,
    ) -> dict[str, Any] | None:
        """按主键精确查询单条 Episode 元数据（不含 stats JSONB），供视频回看等高频点查使用。"""
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            er = conn.execute(
                """
                SELECT episode_index, length, session_id, steps, summary,
                       parquet_key, video_key, raw_video_key, raw_duration_s, created_at
                FROM dataset_episodes
                WHERE user_id = ? AND slug = ? AND episode_index = ?
                """,
                (uid, slug, int(episode_index)),
            ).fetchone()
        if er is None:
            return None
        return self._row_to_episode(er, include_stats=False)

    def exists(self, slug: str, *, user_id: str | None = None) -> bool:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = conn.execute(
                "SELECT 1 FROM datasets WHERE user_id = ? AND slug = ?",
                (uid, slug),
            ).fetchone()
        return row is not None

    def upsert_dataset(self, reg: dict[str, Any], *, user_id: str | None = None) -> None:
        uid = user_id or str(reg.get("user_id") or "") or get_current_user_id()
        slug = str(reg["slug"])
        episodes = list(reg.get("episodes") or [])
        with self._db.connection() as conn:
            conn.execute(
                """
                INSERT INTO datasets (
                    user_id, slug, name, task, scene_tag, target_episodes, fps,
                    auto_return_scan, storage_backend, storage_prefix, global_video_key, created_at, updated_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, COALESCE(NULLIF(?, '')::timestamptz, NOW()), COALESCE(NULLIF(?, '')::timestamptz, NOW()))
                ON CONFLICT(user_id, slug) DO UPDATE SET
                    name = excluded.name,
                    task = excluded.task,
                    scene_tag = excluded.scene_tag,
                    target_episodes = excluded.target_episodes,
                    fps = excluded.fps,
                    auto_return_scan = excluded.auto_return_scan,
                    storage_backend = excluded.storage_backend,
                    storage_prefix = excluded.storage_prefix,
                    global_video_key = excluded.global_video_key,
                    updated_at = excluded.updated_at
                """,
                (
                    uid,
                    slug,
                    str(reg["name"]),
                    str(reg["task"]),
                    str(reg.get("scene_tag") or ""),
                    int(reg.get("target_episodes", 50)),
                    int(reg.get("fps", 30)),
                    bool(reg.get("auto_return_scan", True)),
                    str(reg.get("storage_backend") or "oss"),
                    str(reg.get("storage_prefix") or f"datasets/{slug}"),
                    str(reg.get("global_video_key") or ""),
                    str(reg.get("created_at") or ""),
                    str(reg.get("updated_at") or ""),
                ),
            )
            conn.execute("DELETE FROM dataset_episodes WHERE user_id = ? AND slug = ?", (uid, slug))
            if episodes:
                conn.executemany(
                    """
                    INSERT INTO dataset_episodes (
                        user_id, slug, episode_index, length, session_id, steps,
                        summary, parquet_key, video_key, raw_video_key, raw_duration_s, stats, created_at
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, COALESCE(NULLIF(?, '')::timestamptz, NOW()))
                    """,
                    [
                        (
                            uid,
                            slug,
                            int(ep["episode_index"]),
                            int(ep["length"]),
                            str(ep.get("session_id") or ""),
                            int(ep.get("steps") or 0),
                            str(ep.get("summary") or ""),
                            str(ep.get("parquet_key") or ""),
                            str(ep.get("video_key") or ""),
                            str(ep.get("raw_video_key") or ""),
                            round(float(ep.get("raw_duration_s") or 0.0), 2),
                            Jsonb(ep.get("stats") or {}),
                            str(ep.get("created_at") or ""),
                        )
                        for ep in episodes
                    ],
                )

    def delete(self, slug: str, *, user_id: str | None = None) -> bool:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            cur = conn.execute("DELETE FROM datasets WHERE user_id = ? AND slug = ?", (uid, slug))
        return cur.rowcount > 0
