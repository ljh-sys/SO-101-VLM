"""Thread-safe serial bus runtime state and background servo polling."""
from __future__ import annotations

import contextlib
import logging
import threading
from typing import Any

from fastapi import HTTPException

import config
from servo_bus import ServoBus, goal_speed_limit

logger = logging.getLogger(__name__)


class ArmRuntime:
    """Manages the active STS3215 serial connection, polling loop, and live state."""

    def __init__(self) -> None:
        config.migrate_legacy_settings()
        initial = config.load_settings()

        self.lock = threading.RLock()
        self.state: dict[str, Any] = {
            "bus": None,
            "port": None,
            "baud": None,
            "ids": [],
            "servos": {},
            "teach_mode": False,
            "vertical_teach_mode": False,
            "speed_percent": initial["speed_percent"],
            "serial_port": initial["serial_port"],
            "serial_baud": initial["serial_baud"],
        }
        self._poll_thread: threading.Thread | None = None
        self._poll_stop = threading.Event()

    def bus(self) -> ServoBus:
        """Return the open ServoBus or raise HTTP 409 if disconnected."""
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
            if bus is None or not bus.is_open:
                raise HTTPException(status_code=409, detail="串口未连接")
            return bus

    def ids(self) -> list[int]:
        with self.lock:
            return list(self.state["ids"])

    def teach_mode(self) -> bool:
        with self.lock:
            return bool(self.state["teach_mode"])

    def servos(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.state["servos"])

    def get_servo_ticks(self) -> dict[int, int]:
        """Extract current {servo_id: position_tick} map from cached telemetry."""
        servos = self.servos()
        ticks: dict[int, int] = {}
        for sid_str, s in servos.items():
            if s.get("position") is not None:
                ticks[int(sid_str)] = s["position"]
        return ticks

    def save_persisted_settings(self, speed_percent: int | None = None) -> None:
        with self.lock:
            speed = speed_percent if speed_percent is not None else int(self.state["speed_percent"])
            port = str(self.state["serial_port"])
            baud = int(self.state["serial_baud"])
        config.save_settings(speed, port, baud)

    def _poll_loop(self) -> None:
        while not self._poll_stop.is_set():
            with self.lock:
                bus: ServoBus | None = self.state["bus"]
                ids: list[int] = list(self.state["ids"])
            if bus is None or not bus.is_open:
                self._poll_stop.wait(0.5)
                continue
            try:
                snapshot: dict[str, Any] = {}
                for sid in ids:
                    reading = bus.read_status(sid)
                    snapshot[str(sid)] = {
                        "position": reading.position,
                        "goal": reading.goal,
                        "temperature": reading.temperature,
                        "voltage": reading.voltage,
                        "speed": reading.speed,
                        "torque": reading.torque,
                        "moving": reading.moving,
                        "error": reading.error,
                    }
            except Exception:
                logger.exception("状态轮询异常,已跳过本轮")
                self._poll_stop.wait(0.5)
                continue
            with self.lock:
                self.state["servos"] = snapshot
            self._poll_stop.wait(0.03)

    def start_polling(self) -> None:
        self._poll_stop.clear()
        if self._poll_thread is None or not self._poll_thread.is_alive():
            self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
            self._poll_thread.start()

    def stop_polling(self) -> None:
        self._poll_stop.set()
        if self._poll_thread is not None:
            self._poll_thread.join(timeout=2)
            self._poll_thread = None

    def open_serial(self, port: str, baud: int) -> list[int]:
        """Open serial port, scan servos, apply speed limit, and start polling."""
        with self.lock:
            old_bus: ServoBus | None = self.state["bus"]
            speed_percent = int(self.state["speed_percent"])
        if old_bus is not None and old_bus.is_open:
            with contextlib.suppress(Exception):
                old_bus.close()

        bus = ServoBus(port, baud)
        try:
            found = bus.scan(1, 20)
            bus.sync_set_goal_speed(found, goal_speed_limit(speed_percent))
        except Exception:
            with contextlib.suppress(Exception):
                bus.close()
            raise

        with self.lock:
            self.state.update({"bus": bus, "port": port, "baud": baud, "ids": found, "servos": {}})
        self.start_polling()
        return found

    def close_serial(self) -> None:
        """Stop polling and close the active serial bus."""
        self.stop_polling()
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
            self.state.update({"bus": None, "port": None, "baud": None, "ids": [], "servos": {}})
        if bus is not None:
            with contextlib.suppress(Exception):
                bus.close()

    def status_snapshot(self) -> dict[str, Any]:
        with self.lock:
            bus = self.state["bus"]
            return {
                "connected": bus is not None and bus.is_open,
                "port": self.state["port"],
                "baud": self.state["baud"],
                "ids": self.state["ids"],
                "servos": self.state["servos"],
                "teach_mode": self.state["teach_mode"],
            }

    def startup_autoconnect(self) -> None:
        """Attempt to connect to the configured serial port on server startup."""
        with self.lock:
            port = str(self.state["serial_port"])
            baud = int(self.state["serial_baud"])
        try:
            found = self.open_serial(port, baud)
        except Exception as exc:
            logger.warning("自动连接 %s @ %s 失败: %s", port, baud, exc)
            return
        if not found:
            self.close_serial()
            logger.warning("自动连接 %s @ %s 成功打开串口,但未发现舵机", port, baud)
            return
        logger.info("自动连接 %s @ %s 成功,发现舵机: %s", port, baud, found)

    def shutdown(self) -> None:
        """Cleanly stop polling and close serial port on server shutdown."""
        self.stop_polling()
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
        if bus is not None:
            with contextlib.suppress(Exception):
                bus.close()


runtime = ArmRuntime()
