"""垂直标定样本与参数持久化。"""
from __future__ import annotations

from typing import Any

from so101.domain.calibration import fit_vertical_model
from so101.repositories.database import Database
from so101.repositories.settings_repo import SettingsRepository


class VerticalRepository:
    def __init__(self, db: Database, settings: SettingsRepository) -> None:
        self._db = db
        self._settings = settings

    def get_samples(self) -> list[dict[str, Any]]:
        conn = self._db.connect()
        with self._db.lock:
            rows = conn.execute(
                "SELECT id, t2, t3, t4, t5, created_at FROM vertical_samples ORDER BY id"
            ).fetchall()
        return [
            {
                "id": r["id"],
                "t2": r["t2"],
                "t3": r["t3"],
                "t4": r["t4"],
                "t5": r["t5"],
                "created_at": r["created_at"],
            }
            for r in rows
        ]

    def add_sample(self, t2: int, t3: int, t4: int, t5: int = 2048) -> dict[str, Any]:
        conn = self._db.connect()
        with self._db.lock, conn:
            cursor = conn.execute(
                "INSERT INTO vertical_samples (t2, t3, t4, t5) VALUES (?, ?, ?, ?)",
                (int(t2), int(t3), int(t4), int(t5)),
            )
            sample_id = cursor.lastrowid

        samples = self.get_samples()
        if len(samples) >= 3:
            pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
            a, b, c, mae = fit_vertical_model(pts)
            self.save_calib(a, b, c, mae)

        return {"id": sample_id, "t2": t2, "t3": t3, "t4": t4, "t5": t5}

    def delete_sample(self, sample_id: int) -> bool:
        conn = self._db.connect()
        with self._db.lock, conn:
            cursor = conn.execute("DELETE FROM vertical_samples WHERE id = ?", (sample_id,))
            deleted = cursor.rowcount > 0

        samples = self.get_samples()
        if len(samples) >= 3:
            pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
            a, b, c, mae = fit_vertical_model(pts)
            self.save_calib(a, b, c, mae)
        else:
            self._settings.set("vertical_calibrated", "0")

        return deleted

    def clear_samples(self) -> None:
        conn = self._db.connect()
        with self._db.lock, conn:
            conn.execute("DELETE FROM vertical_samples")
        self._settings.set("vertical_calibrated", "0")

    def get_calib(self) -> dict[str, Any]:
        calibrated = self._settings.get("vertical_calibrated") == "1"
        a_str = self._settings.get("vertical_param_a")
        b_str = self._settings.get("vertical_param_b")
        c_str = self._settings.get("vertical_param_c")
        mae_str = self._settings.get("vertical_param_mae")

        return {
            "calibrated": calibrated,
            "a": float(a_str) if a_str is not None else -0.3824,
            "b": float(b_str) if b_str is not None else -0.8076,
            "c": float(c_str) if c_str is not None else 5441.0,
            "mae": float(mae_str) if mae_str is not None else 0.0,
        }

    def save_calib(self, a: float, b: float, c: float, mae: float = 0.0) -> None:
        self._settings.set("vertical_calibrated", "1")
        self._settings.set("vertical_param_a", str(a))
        self._settings.set("vertical_param_b", str(b))
        self._settings.set("vertical_param_c", str(c))
        self._settings.set("vertical_param_mae", str(mae))
