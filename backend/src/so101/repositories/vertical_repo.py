"""按账号隔离的垂直标定样本与参数持久化（PostgreSQL 连接池）。"""
from __future__ import annotations

from typing import Any

from so101.core.auth import get_current_user_id
from so101.domain.calibration import fit_vertical_model
from so101.repositories.database import Database, format_ts
from so101.repositories.settings_repo import SettingsRepository


class VerticalRepository:
    def __init__(self, db: Database, settings: SettingsRepository) -> None:
        self._db = db
        self._settings = settings

    def get_samples(self, *, user_id: str | None = None) -> list[dict[str, Any]]:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            rows = conn.execute(
                "SELECT id, t2, t3, t4, t5, created_at FROM vertical_samples WHERE user_id = ? ORDER BY id ASC",
                (uid,),
            ).fetchall()
        return [
            {
                "id": int(r["id"]),
                "t2": int(r["t2"]),
                "t3": int(r["t3"]),
                "t4": int(r["t4"]),
                "t5": int(r["t5"]),
                "created_at": format_ts(r["created_at"]) or None,
            }
            for r in rows
        ]

    def add_sample(self, t2: int, t3: int, t4: int, t5: int = 2048, *, user_id: str | None = None) -> dict[str, Any]:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            row = conn.execute(
                "INSERT INTO vertical_samples (user_id, t2, t3, t4, t5) VALUES (?, ?, ?, ?, ?) RETURNING id",
                (uid, int(t2), int(t3), int(t4), int(t5)),
            ).fetchone()
            sample_id = int(row["id"])

        samples = self.get_samples(user_id=uid)
        if len(samples) >= 3:
            pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
            a, b, c, mae = fit_vertical_model(pts)
            self.save_calib(a, b, c, mae, user_id=uid)

        return {"id": sample_id, "t2": t2, "t3": t3, "t4": t4, "t5": t5}

    def delete_sample(self, sample_id: int, *, user_id: str | None = None) -> bool:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            cursor = conn.execute(
                "DELETE FROM vertical_samples WHERE user_id = ? AND id = ?",
                (uid, sample_id),
            )
            deleted = cursor.rowcount > 0

        samples = self.get_samples(user_id=uid)
        if len(samples) >= 3:
            pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
            a, b, c, mae = fit_vertical_model(pts)
            self.save_calib(a, b, c, mae, user_id=uid)
        else:
            self._settings.set("vertical_calibrated", "0", user_id=uid)

        return deleted

    def clear_samples(self, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        with self._db.connection() as conn:
            conn.execute("DELETE FROM vertical_samples WHERE user_id = ?", (uid,))
        self._settings.set("vertical_calibrated", "0", user_id=uid)

    def get_calib(self, *, user_id: str | None = None) -> dict[str, Any]:
        uid = user_id or get_current_user_id()
        calibrated = self._settings.get("vertical_calibrated", user_id=uid) == "1"
        a_str = self._settings.get("vertical_param_a", user_id=uid)
        b_str = self._settings.get("vertical_param_b", user_id=uid)
        c_str = self._settings.get("vertical_param_c", user_id=uid)
        mae_str = self._settings.get("vertical_param_mae", user_id=uid)

        return {
            "calibrated": calibrated,
            "a": float(a_str) if a_str is not None else -0.3824,
            "b": float(b_str) if b_str is not None else -0.8076,
            "c": float(c_str) if c_str is not None else 5441.0,
            "mae": float(mae_str) if mae_str is not None else 0.0,
        }

    def save_calib(self, a: float, b: float, c: float, mae: float = 0.0, *, user_id: str | None = None) -> None:
        uid = user_id or get_current_user_id()
        self._settings.set("vertical_calibrated", "1", user_id=uid)
        self._settings.set("vertical_param_a", str(a), user_id=uid)
        self._settings.set("vertical_param_b", str(b), user_id=uid)
        self._settings.set("vertical_param_c", str(c), user_id=uid)
        self._settings.set("vertical_param_mae", str(mae), user_id=uid)
