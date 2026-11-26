"""SQLite 连接与建表。"""
from __future__ import annotations

import sqlite3
import threading
from pathlib import Path

DB_PATH = Path(__file__).resolve().parents[3] / "database" / "teach.db"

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


class Database:
    """延迟打开、线程安全的 SQLite 连接。"""

    def __init__(self, path: Path = DB_PATH) -> None:
        self._path = path
        self._conn: sqlite3.Connection | None = None
        self.lock = threading.RLock()

    def connect(self) -> sqlite3.Connection:
        with self.lock:
            if self._conn is not None:
                return self._conn
            self._path.parent.mkdir(parents=True, exist_ok=True)
            conn = sqlite3.connect(self._path, check_same_thread=False)
            conn.row_factory = sqlite3.Row
            conn.execute("PRAGMA journal_mode=WAL")
            conn.execute("PRAGMA foreign_keys=ON")
            # 旧表缺少新列时重建
            existing_cols = {
                r["name"] for r in conn.execute("PRAGMA table_info(agent_sessions)").fetchall()
            }
            if existing_cols and "instruction" not in existing_cols:
                conn.execute("DROP TABLE IF EXISTS agent_steps")
                conn.execute("DROP TABLE IF EXISTS agent_sessions")
            conn.executescript(SCHEMA)
            conn.commit()
            self._conn = conn
            return conn

    def close(self) -> None:
        with self.lock:
            if self._conn is not None:
                self._conn.close()
                self._conn = None
