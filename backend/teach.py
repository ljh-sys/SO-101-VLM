"""Teaching poses backed by SQLite: storage, CRUD and sequential playback."""
from __future__ import annotations

import sqlite3
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

from servo_bus import POSITION_CENTER, ServoBus, ServoError

DB_PATH = Path(__file__).resolve().parent / "database" / "teach.db"
HOME_ID = "home"
HOME_NAME = "初始位姿"

_play_lock = threading.RLock()
_play_state: dict[str, Any] = {"running": False, "index": -1, "total": 0, "stop": False, "error": None}
_play_thread: threading.Thread | None = None

_conn: sqlite3.Connection | None = None
_conn_lock = threading.RLock()

SCHEMA = """
CREATE TABLE IF NOT EXISTS actions (
    id          TEXT PRIMARY KEY,
    name        TEXT NOT NULL,
    locked      INTEGER NOT NULL DEFAULT 0 CHECK (locked IN (0, 1)),
    duration_ms INTEGER NOT NULL DEFAULT 1200,
    sort_order  INTEGER NOT NULL DEFAULT 0
);

CREATE TABLE IF NOT EXISTS action_positions (
    action_id TEXT NOT NULL REFERENCES actions(id) ON DELETE CASCADE,
    servo_id  INTEGER NOT NULL,
    position  INTEGER NOT NULL CHECK (position BETWEEN 0 AND 4095),
    PRIMARY KEY (action_id, servo_id)
);

CREATE INDEX IF NOT EXISTS idx_action_positions_servo ON action_positions(servo_id);

CREATE TABLE IF NOT EXISTS settings (
    key   TEXT PRIMARY KEY,
    value TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS vertical_samples (
    id         INTEGER PRIMARY KEY AUTOINCREMENT,
    t2         INTEGER NOT NULL,
    t3         INTEGER NOT NULL,
    t4         INTEGER NOT NULL,
    t5         INTEGER NOT NULL DEFAULT 2048,
    created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
);

CREATE TABLE IF NOT EXISTS agent_sessions (
    id          TEXT PRIMARY KEY,
    instruction TEXT NOT NULL,
    model_name  TEXT NOT NULL,
    dry_run     INTEGER NOT NULL DEFAULT 0,
    status      TEXT NOT NULL DEFAULT 'running',
    summary     TEXT DEFAULT '',
    total_steps INTEGER NOT NULL DEFAULT 0,
    started_at  TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
    ended_at    TIMESTAMP
);

CREATE TABLE IF NOT EXISTS agent_steps (
    id         INTEGER PRIMARY KEY AUTOINCREMENT,
    session_id TEXT NOT NULL REFERENCES agent_sessions(id) ON DELETE CASCADE,
    step_index INTEGER NOT NULL,
    tool_name  TEXT NOT NULL,
    tool_args  TEXT NOT NULL DEFAULT '{}',
    thought    TEXT DEFAULT '',
    result     TEXT NOT NULL DEFAULT '{}',
    tcp_x      REAL NOT NULL DEFAULT 0.0,
    tcp_y      REAL NOT NULL DEFAULT 0.0,
    tcp_z      REAL NOT NULL DEFAULT 0.0,
    holding    INTEGER NOT NULL DEFAULT 0,
    blocked    INTEGER NOT NULL DEFAULT 0,
    latency_ms INTEGER NOT NULL DEFAULT 0,
    created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
);

CREATE INDEX IF NOT EXISTS idx_agent_steps_session ON agent_steps(session_id);
"""


class AddActionRequest(BaseModel):
    name: str = Field(..., min_length=1, max_length=60)


class UpdateActionRequest(BaseModel):
    name: str | None = Field(None, min_length=1, max_length=60)
    positions: dict[str, int] | None = None


class PlayRequest(BaseModel):
    interval_ms: int = Field(1200, ge=100, le=20000)
    loops: int = Field(1, ge=1, le=50)


def _db() -> sqlite3.Connection:
    global _conn
    with _conn_lock:
        if _conn is None:
            DB_PATH.parent.mkdir(parents=True, exist_ok=True)
            _conn = sqlite3.connect(DB_PATH, check_same_thread=False)
            _conn.row_factory = sqlite3.Row
            _conn.execute("PRAGMA journal_mode=WAL")
            _conn.execute("PRAGMA foreign_keys=ON")
            # Migrate legacy incompatible agent_* tables if missing new columns
            existing_cols = {
                r["name"] for r in _conn.execute("PRAGMA table_info(agent_sessions)").fetchall()
            }
            if existing_cols and "instruction" not in existing_cols:
                _conn.execute("DROP TABLE IF EXISTS agent_steps")
                _conn.execute("DROP TABLE IF EXISTS agent_sessions")
            _conn.executescript(SCHEMA)
            _conn.commit()
        return _conn


def get_setting(key: str, default: str | None = None) -> str | None:
    conn = _db()
    with _conn_lock:
        row = conn.execute("SELECT value FROM settings WHERE key = ?", (key,)).fetchone()
    return row["value"] if row else default


def set_setting(key: str, value: str) -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute(
            "INSERT INTO settings (key, value) VALUES (?, ?) "
            "ON CONFLICT(key) DO UPDATE SET value = excluded.value",
            (key, value),
        )


def delete_setting(key: str) -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute("DELETE FROM settings WHERE key = ?", (key,))


def fit_vertical_model(samples: list[tuple[int, int, int]]) -> tuple[float, float, float, float]:
    """Fit t4 = a * t2 + b * t3 + c using least squares normal equations (Cramer's rule).

    Returns (a, b, c, mean_absolute_error).
    """
    n = len(samples)
    if n < 3:
        return -0.3824, -0.8076, 5441.0, 0.0

    sum_x1 = sum(s[0] for s in samples)
    sum_x2 = sum(s[1] for s in samples)
    sum_y = sum(s[2] for s in samples)

    sum_x1_sq = sum(s[0] ** 2 for s in samples)
    sum_x2_sq = sum(s[1] ** 2 for s in samples)
    sum_x1_x2 = sum(s[0] * s[1] for s in samples)

    sum_x1_y = sum(s[0] * s[2] for s in samples)
    sum_x2_y = sum(s[1] * s[2] for s in samples)

    def det3(m: list[list[float]]) -> float:
        return (
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        )

    M = [
        [float(sum_x1_sq), float(sum_x1_x2), float(sum_x1)],
        [float(sum_x1_x2), float(sum_x2_sq), float(sum_x2)],
        [float(sum_x1), float(sum_x2), float(n)],
    ]
    det_M = det3(M)
    if abs(det_M) < 1e-5:
        return -0.3824, -0.8076, 5441.0, 0.0

    rhs = [float(sum_x1_y), float(sum_x2_y), float(sum_y)]

    Ma = [list(r) for r in M]
    for i in range(3):
        Ma[i][0] = rhs[i]
    Mb = [list(r) for r in M]
    for i in range(3):
        Mb[i][1] = rhs[i]
    Mc = [list(r) for r in M]
    for i in range(3):
        Mc[i][2] = rhs[i]

    a = det3(Ma) / det_M
    b = det3(Mb) / det_M
    c = det3(Mc) / det_M

    mae = sum(abs(a * s[0] + b * s[1] + c - s[2]) for s in samples) / n
    return round(a, 4), round(b, 4), round(c, 2), round(mae, 1)


def get_vertical_samples() -> list[dict[str, Any]]:
    conn = _db()
    with _conn_lock:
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


def add_vertical_sample(t2: int, t3: int, t4: int, t5: int = 2048) -> dict[str, Any]:
    conn = _db()
    with _conn_lock, conn:
        cursor = conn.execute(
            "INSERT INTO vertical_samples (t2, t3, t4, t5) VALUES (?, ?, ?, ?)",
            (int(t2), int(t3), int(t4), int(t5)),
        )
        sample_id = cursor.lastrowid

    samples = get_vertical_samples()
    if len(samples) >= 3:
        pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
        a, b, c, mae = fit_vertical_model(pts)
        save_vertical_calib(a, b, c, mae)

    return {"id": sample_id, "t2": t2, "t3": t3, "t4": t4, "t5": t5}


def delete_vertical_sample(sample_id: int) -> bool:
    conn = _db()
    with _conn_lock, conn:
        cursor = conn.execute("DELETE FROM vertical_samples WHERE id = ?", (sample_id,))
        deleted = cursor.rowcount > 0

    samples = get_vertical_samples()
    if len(samples) >= 3:
        pts = [(s["t2"], s["t3"], s["t4"]) for s in samples]
        a, b, c, mae = fit_vertical_model(pts)
        save_vertical_calib(a, b, c, mae)
    else:
        set_setting("vertical_calibrated", "0")

    return deleted


def clear_vertical_samples() -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute("DELETE FROM vertical_samples")
    set_setting("vertical_calibrated", "0")


def get_vertical_calib() -> dict[str, Any]:
    calibrated = get_setting("vertical_calibrated") == "1"
    a_str = get_setting("vertical_param_a")
    b_str = get_setting("vertical_param_b")
    c_str = get_setting("vertical_param_c")
    mae_str = get_setting("vertical_param_mae")

    a = float(a_str) if a_str is not None else -0.3824
    b = float(b_str) if b_str is not None else -0.8076
    c = float(c_str) if c_str is not None else 5441.0
    mae = float(mae_str) if mae_str is not None else 0.0

    return {
        "calibrated": calibrated,
        "a": a,
        "b": b,
        "c": c,
        "mae": mae,
    }


def save_vertical_calib(a: float, b: float, c: float, mae: float = 0.0) -> None:
    set_setting("vertical_calibrated", "1")
    set_setting("vertical_param_a", str(a))
    set_setting("vertical_param_b", str(b))
    set_setting("vertical_param_c", str(c))
    set_setting("vertical_param_mae", str(mae))


def create_agent_session(session_id: str, instruction: str, model_name: str, dry_run: bool = False) -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute(
            "INSERT INTO agent_sessions (id, instruction, model_name, dry_run, status) VALUES (?, ?, ?, ?, 'running')",
            (session_id, instruction, model_name, 1 if dry_run else 0),
        )


def finish_agent_session(session_id: str, status: str, summary: str, total_steps: int) -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute(
            "UPDATE agent_sessions SET status = ?, summary = ?, total_steps = ?, ended_at = CURRENT_TIMESTAMP WHERE id = ?",
            (status, summary, int(total_steps), session_id),
        )


def add_agent_step(
    session_id: str,
    step_index: int,
    tool_name: str,
    tool_args_json: str,
    thought: str,
    result_json: str,
    tcp_xyz: tuple[float, float, float],
    holding: bool = False,
    blocked: bool = False,
    latency_ms: int = 0,
) -> None:
    conn = _db()
    with _conn_lock, conn:
        conn.execute(
            "INSERT INTO agent_steps "
            "(session_id, step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms) "
            "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            (
                session_id,
                int(step_index),
                tool_name,
                tool_args_json,
                thought or "",
                result_json,
                float(tcp_xyz[0]),
                float(tcp_xyz[1]),
                float(tcp_xyz[2]),
                1 if holding else 0,
                1 if blocked else 0,
                int(latency_ms),
            ),
        )


def get_recent_agent_sessions(limit: int = 10) -> list[dict[str, Any]]:
    conn = _db()
    with _conn_lock:
        rows = conn.execute(
            "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
            "FROM agent_sessions ORDER BY rowid DESC LIMIT ?",
            (limit,),
        ).fetchall()
    return [dict(r) for r in rows]


def get_agent_session_detail(session_id: str) -> dict[str, Any] | None:
    conn = _db()
    with _conn_lock:
        s_row = conn.execute(
            "SELECT id, instruction, model_name, dry_run, status, summary, total_steps, started_at, ended_at "
            "FROM agent_sessions WHERE id = ?",
            (session_id,),
        ).fetchone()
        if s_row is None:
            return None
        step_rows = conn.execute(
            "SELECT step_index, tool_name, tool_args, thought, result, tcp_x, tcp_y, tcp_z, holding, blocked, latency_ms, created_at "
            "FROM agent_steps WHERE session_id = ? ORDER BY step_index ASC, id ASC",
            (session_id,),
        ).fetchall()
    return {
        "session": dict(s_row),
        "steps": [dict(r) for r in step_rows],
    }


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


def _list_actions(conn: sqlite3.Connection) -> list[dict[str, Any]]:
    rows = conn.execute(
        "SELECT id, name, locked, duration_ms FROM actions ORDER BY sort_order, rowid"
    ).fetchall()
    return [_row_to_action(conn, row) for row in rows]


def _ensure_home(conn: sqlite3.Connection, ids: list[int]) -> None:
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


def _missing_servos(action: dict[str, Any], ids: list[int]) -> list[int]:
    return sorted({int(sid) for sid in action["positions"]} - set(ids))


def _write_positions(conn: sqlite3.Connection, action_id: str, positions: dict[str, int]) -> None:
    with conn:
        conn.execute("DELETE FROM action_positions WHERE action_id = ?", (action_id,))
        conn.executemany(
            "INSERT INTO action_positions (action_id, servo_id, position) VALUES (?, ?, ?)",
            [(action_id, int(k), max(0, min(4095, int(v)))) for k, v in positions.items()],
        )


def create_router(
    get_bus: Callable[[], ServoBus],
    get_ids: Callable[[], list[int]],
    is_teach_mode: Callable[[], bool],
    get_servos: Callable[[], dict[str, Any]] | None = None,
) -> APIRouter:
    router = APIRouter(prefix="/api/teach", tags=["teach"])

    def _assert_servos_ready(bus: ServoBus, ids: list[int]) -> None:
        if get_servos is not None:
            cached = get_servos()
            for sid in ids:
                s = cached.get(str(sid))
                if s and s.get("error"):
                    raise HTTPException(
                        status_code=409,
                        detail=f"舵机 {sid} 存在故障: {s['error']};请先处理",
                    )
            return

        for sid in ids:
            reading = bus.read_status(sid)
            if reading.error:
                raise HTTPException(
                    status_code=409,
                    detail=f"舵机 {sid} 存在故障: {reading.error};请先处理",
                )

    def _reading_positions(bus: ServoBus, ids: list[int]) -> dict[str, int]:
        positions: dict[str, int] = {}
        for sid in ids:
            reading = bus.read_status(sid)
            if reading.error or reading.position is None:
                raise HTTPException(status_code=502, detail=f"舵机 {sid} 读取失败: {reading.error}")
            positions[str(sid)] = reading.position
        return positions

    @router.get("")
    def list_actions() -> dict[str, Any]:
        conn = _db()
        ids = get_ids()
        with _conn_lock:
            _ensure_home(conn, ids)
            return {"actions": _list_actions(conn)}

    @router.post("")
    def add_action(req: AddActionRequest) -> dict[str, Any]:
        bus = get_bus()
        ids = get_ids()
        if not ids:
            raise HTTPException(status_code=409, detail="未发现舵机")
        positions = _reading_positions(bus, ids)
        action_id = uuid.uuid4().hex[:8]
        conn = _db()
        with _conn_lock:
            _ensure_home(conn, ids)
            max_order = conn.execute("SELECT COALESCE(MAX(sort_order), 0) FROM actions").fetchone()[0]
            with conn:
                conn.execute(
                    "INSERT INTO actions (id, name, locked, duration_ms, sort_order) VALUES (?, ?, 0, 1200, ?)",
                    (action_id, req.name.strip(), max_order + 1),
                )
            _write_positions(conn, action_id, positions)
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            return _row_to_action(conn, row)

    @router.put("/{action_id}")
    def update_action(action_id: str, req: UpdateActionRequest) -> dict[str, Any]:
        conn = _db()
        with _conn_lock:
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            if row is None:
                raise HTTPException(status_code=404, detail="动作不存在")
            with conn:
                if req.name is not None:
                    conn.execute("UPDATE actions SET name = ? WHERE id = ?", (req.name.strip(), action_id))
            if req.positions is not None:
                _write_positions(conn, action_id, req.positions)
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            return _row_to_action(conn, row)

    @router.delete("/{action_id}")
    def delete_action(action_id: str) -> dict[str, Any]:
        if action_id == HOME_ID:
            raise HTTPException(status_code=403, detail="初始位姿不可删除")
        conn = _db()
        with _conn_lock:
            row = conn.execute("SELECT id, locked FROM actions WHERE id = ?", (action_id,)).fetchone()
            if row is None:
                raise HTTPException(status_code=404, detail="动作不存在")
            if row["locked"]:
                raise HTTPException(status_code=403, detail="该动作已锁定,不可删除")
            with conn:
                conn.execute("DELETE FROM actions WHERE id = ?", (action_id,))
        return {"ok": True}

    @router.post("/{action_id}/capture")
    def capture_into(action_id: str) -> dict[str, Any]:
        bus = get_bus()
        ids = get_ids()
        positions = _reading_positions(bus, ids)
        conn = _db()
        with _conn_lock:
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            if row is None:
                raise HTTPException(status_code=404, detail="动作不存在")
            _write_positions(conn, action_id, positions)
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            return _row_to_action(conn, row)

    @router.post("/{action_id}/goto")
    def goto(action_id: str) -> dict[str, Any]:
        if is_teach_mode():
            raise HTTPException(status_code=409, detail="示教模式下不允许执行动作,请先退出示教模式")
        bus = get_bus()
        ids = get_ids()
        conn = _db()
        with _conn_lock:
            row = conn.execute(
                "SELECT id, name, locked, duration_ms FROM actions WHERE id = ?", (action_id,)
            ).fetchone()
            if row is None:
                raise HTTPException(status_code=404, detail="动作不存在")
            action = _row_to_action(conn, row)
        _assert_servos_ready(bus, ids)
        try:
            pos_dict = {int(k): int(v) for k, v in action["positions"].items() if int(k) in ids}
            bus.sync_set_torque(list(pos_dict.keys()), True)
            bus.sync_set_goals(pos_dict)
        except ServoError as exc:
            raise HTTPException(status_code=502, detail=str(exc)) from exc
        return {"ok": True, "id": action_id}

    @router.post("/play")
    def play(req: PlayRequest) -> dict[str, Any]:
        global _play_thread
        if is_teach_mode():
            raise HTTPException(status_code=409, detail="示教模式下不允许播放,请先退出示教模式")
        with _play_lock:
            if _play_state["running"]:
                raise HTTPException(status_code=409, detail="正在播放中")
            conn = _db()
            ids = get_ids()
            with _conn_lock:
                _ensure_home(conn, ids)
                actions = _list_actions(conn)
            if not actions:
                raise HTTPException(status_code=409, detail="没有可播放的动作")
            for action in actions:
                missing = _missing_servos(action, ids)
                if missing:
                    raise HTTPException(
                        status_code=409,
                        detail=(
                            f"动作「{action['name']}」包含未连接的舵机: "
                            f"{', '.join(str(sid) for sid in missing)}"
                        ),
                    )
            bus = get_bus()
            _assert_servos_ready(bus, ids)
            _play_state.update(
                {"running": True, "index": -1, "total": len(actions) * req.loops, "stop": False, "error": None}
            )

            def worker() -> None:
                step = 0
                try:
                    for _ in range(req.loops):
                        for action in actions:
                            if _play_state["stop"]:
                                raise _Stopped()
                            pos_dict = {int(k): int(v) for k, v in action["positions"].items() if int(k) in ids}
                            bus.sync_set_torque(list(pos_dict.keys()), True)
                            bus.sync_set_goals(pos_dict)
                            _play_state["index"] = step
                            step += 1
                            time.sleep(max(action.get("duration_ms", 1200), req.interval_ms) / 1000.0)
                except _Stopped:
                    pass
                except Exception as exc:  # noqa: BLE001
                    _play_state["error"] = str(exc)
                finally:
                    _play_state["running"] = False

            _play_thread = threading.Thread(target=worker, daemon=True)
            _play_thread.start()
        return {"ok": True, "total": _play_state["total"]}

    @router.post("/stop")
    def stop() -> dict[str, Any]:
        _play_state["stop"] = True
        return {"ok": True}

    @router.get("/play/status")
    def play_status() -> dict[str, Any]:
        return dict(_play_state)

    return router


class _Stopped(Exception):
    """播放被用户中止。"""
