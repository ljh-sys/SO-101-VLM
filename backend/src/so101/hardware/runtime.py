"""串口运行时状态与状态轮询。"""
from __future__ import annotations

import time
import contextlib
import logging
import statistics
import threading
from collections import deque
from typing import Any

from fastapi import HTTPException

from so101.core import config
from so101.hardware.servo_bus import ServoBus, goal_speed_limit

logger = logging.getLogger(__name__)

# 舵机健康监测阈值（温度 °C / 电压 V）
# 温度只做观测与告警，不再参与 critical 判定，因此不会触发系统级软停；
# 真正的过热保护由 STS3215 固件自身的过热位（0x04）承担。
TEMP_WARN_C = 55
TEMP_HOT_C = 70
TEMP_MAX_PLAUSIBLE_C = 110
HEALTH_CRITICAL_CONSECUTIVE = 3
SERVO_COMM_ERROR_CONSECUTIVE = 3
VOLT_12V_DETECT_THRESHOLD = 9.0
VOLT_12V_WARN_V = 10.5
VOLT_12V_CRIT_V = 9.8
VOLT_6V_WARN_V = 5.8
VOLT_6V_CRIT_V = 5.2
VOLT_OVER_CRIT_V = 14.5

_TRANSIENT_COMM_MARKERS = (
    "no response",
    "truncated frame",
    "checksum mismatch",
    "wrong id in reply",
    "short read",
)


def _is_transient_comm_error(err: str | None) -> bool:
    """判断舵机读状态错误是否属于总线瞬时通信抖动（不含硬件状态位故障或串口断开）。"""
    if not err:
        return False
    low = err.lower()
    return any(m in low for m in _TRANSIENT_COMM_MARKERS)


def ensure_servo_eeprom_covers_position(
    bus: ServoBus,
    sid: int,
    position: int,
    *,
    margin: int = 20,
) -> tuple[int, int] | None:
    """若舵机当前真实物理位置已超出自身 EEPROM 限位（如换臂或重装舵盘后旧限位残留），
    在断力矩状态下自动扩宽越界一侧的 EEPROM 限位并刷新运行期缓存，杜绝上力矩瞬间回弹/顶开。"""
    if sid == 5 or not hasattr(bus, "write_angle_limits"):
        return None
    pos = int(position)
    if not (0 <= pos <= 4095):
        return None
    from so101.motion.trajectory import get_hardware_joint_limits, update_hardware_joint_limit

    hw = get_hardware_joint_limits().get(int(sid))
    if hw is None:
        return None
    hw_lo, hw_hi = hw
    if hw_lo <= pos <= hw_hi:
        return None
    new_lo = max(0, min(hw_lo, pos - max(0, int(margin))))
    new_hi = min(4095, max(hw_hi, pos + max(0, int(margin))))
    if new_lo >= new_hi:
        return None
    written = bus.write_angle_limits(int(sid), new_lo, new_hi)
    update_hardware_joint_limit(int(sid), written[0], written[1])
    logger.warning(
        "检测到舵机 #%d 当前物理位置 %d 超出旧 EEPROM 限位 (%d, %d)，已自动扩宽为 (%d, %d)",
        sid,
        pos,
        hw_lo,
        hw_hi,
        written[0],
        written[1],
    )
    return written


def evaluate_bus_health(
    servos: dict[str, Any],
    *,
    nominal_12v: bool | None = None,
) -> dict[str, Any]:
    """评估总线电压跌落与全局温度健康状态，返回 ok / warn / critical 与中文告警列表。"""
    voltages: list[tuple[str, float]] = []
    temps: list[tuple[str, int]] = []
    for sid_str, s in servos.items():
        if not isinstance(s, dict):
            continue
        v = s.get("voltage")
        t = s.get("temperature")
        if isinstance(v, (int, float)) and v > 0.5:
            voltages.append((sid_str, float(v)))
        if isinstance(t, (int, float)) and 0 < int(t) <= TEMP_MAX_PLAUSIBLE_C:
            temps.append((sid_str, int(t)))

    alerts: list[str] = []
    level = "ok"

    def _raise_level(new_lvl: str) -> None:
        nonlocal level
        order = {"ok": 0, "warn": 1, "critical": 2}
        if order[new_lvl] > order[level]:
            level = new_lvl

    min_v = round(min((v for _, v in voltages), default=0.0), 1) if voltages else None
    max_v = round(max((v for _, v in voltages), default=0.0), 1) if voltages else None
    max_t = max((t for _, t in temps), default=None)

    if voltages:
        is_12v = nominal_12v if nominal_12v is not None else (max(v for _, v in voltages) >= VOLT_12V_DETECT_THRESHOLD)
        warn_v = VOLT_12V_WARN_V if is_12v else VOLT_6V_WARN_V
        crit_v = VOLT_12V_CRIT_V if is_12v else VOLT_6V_CRIT_V
        for sid_str, v in voltages:
            if v >= VOLT_OVER_CRIT_V:
                _raise_level("critical")
                alerts.append(f"舵机 #{sid_str} 过压 {v:.1f}V（≥{VOLT_OVER_CRIT_V:.1f}V）")
            elif v < crit_v:
                _raise_level("critical")
                alerts.append(f"舵机 #{sid_str} 严重欠压 {v:.1f}V（<{crit_v:.1f}V，存在卸力砸桌风险）")
            elif v < warn_v:
                _raise_level("warn")
                alerts.append(f"舵机 #{sid_str} 电压偏低 {v:.1f}V（<{warn_v:.1f}V）")

    for sid_str, t in temps:
        # 过温仅告警不停机：高温时舵机仍可继续工作，由固件过热度位 0x04 自行兜底，
        # 避免整条数据采集/策略推理链路因为温度数值被系统级锁定而无法运行。
        if t >= TEMP_HOT_C:
            _raise_level("warn")
            alerts.append(
                f"舵机 #{sid_str} 高温 {t}°C（≥{TEMP_HOT_C}°C，已接近固件过热保护点，建议降载散热）"
            )
        elif t >= TEMP_WARN_C:
            _raise_level("warn")
            alerts.append(f"舵机 #{sid_str} 温度偏高 {t}°C（≥{TEMP_WARN_C}°C）")

    return {
        "ok": level == "ok",
        "level": level,
        "alerts": alerts,
        "min_voltage": min_v,
        "max_voltage": max_v,
        "max_temperature": max_t,
    }


class ArmRuntime:
    """管理串口连接、轮询线程、健康监测与安全停机。"""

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
            "health": evaluate_bus_health({}),
            "teach_mode": False,
            "vertical_teach_mode": False,
            "speed_percent": initial["speed_percent"],
            "serial_port": initial["serial_port"],
            "serial_baud": initial["serial_baud"],
        }
        self._nominal_12v: bool | None = None
        self._crit_streak: int = 0
        self._comm_err_streak: dict[int, int] = {}
        self._temp_windows: dict[int, deque[int]] = {}
        self._temp_ema: dict[int, float] = {}
        self._temp_display: dict[int, int] = {}
        self._poll_thread: threading.Thread | None = None
        self._poll_stop = threading.Event()
        self._live_motion_ticks: dict[int, int] = {}
        self._live_motion_ts: float = 0.0
        self._live_gripper_goal: int | None = None
        self._live_gripper_goal_ts: float = 0.0
        self._motion_depth: int = 0

    def bus(self) -> ServoBus:
        """返回已打开的串口，未连接时抛 409。"""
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
        """从缓存遥测提取 {舵机: 位置}。"""
        servos = self.servos()
        ticks: dict[int, int] = {}
        for sid_str, s in servos.items():
            if s.get("position") is not None:
                ticks[int(sid_str)] = s["position"]
        return ticks

    @property
    def is_motion_active(self) -> bool:
        return self._motion_depth > 0

    @contextlib.contextmanager
    def motion_busy(self):
        """标记闭环轨迹运动中，暂停后台冗余串口轮询以杜绝总线锁争抢。"""
        with self.lock:
            self._motion_depth += 1
        try:
            yield
        finally:
            with self.lock:
                self._motion_depth = max(0, self._motion_depth - 1)

    def note_live_motion(
        self,
        positions: dict[int, int] | None = None,
        *,
        loads: dict[int, int] | None = None,
        gripper_goal_tick: int | None = None,
    ) -> None:
        """由轨迹/夹爪底层循环高频写入实时位置/负载与夹爪目标，供数采与前端 3D 零冲突复用。"""
        import time

        now = time.monotonic()
        with self.lock:
            if positions:
                servos = self.state.get("servos")
                for sid, pos in positions.items():
                    if pos is not None:
                        sid_int = int(sid)
                        pos_int = int(pos)
                        self._live_motion_ticks[sid_int] = pos_int
                        if isinstance(servos, dict):
                            entry = servos.get(str(sid_int))
                            if isinstance(entry, dict):
                                entry["position"] = pos_int
                                if loads is not None and sid_int in loads:
                                    entry["load"] = int(loads[sid_int])
                self._live_motion_ts = now
            if gripper_goal_tick is not None:
                self._live_gripper_goal = int(gripper_goal_tick)
                self._live_gripper_goal_ts = now

    def get_live_motion_snapshot(self) -> tuple[dict[int, int], int | None]:
        """返回最新 6 轴位置与有效夹爪目标刻度（优先采用 0.25s 内的高频运动直采样）。"""
        import time

        now = time.monotonic()
        with self.lock:
            ticks: dict[int, int] = {}
            for sid_str, s in self.state["servos"].items():
                if s.get("position") is not None:
                    ticks[int(sid_str)] = int(s["position"])
            if self._live_motion_ticks and (now - self._live_motion_ts) <= 0.25:
                ticks.update(self._live_motion_ticks)
            g_goal: int | None = None
            if self._live_gripper_goal is not None and (now - self._live_gripper_goal_ts) <= 5.0:
                g_goal = self._live_gripper_goal
            else:
                s6 = self.state["servos"].get("6") or {}
                if s6.get("goal") is not None:
                    g_goal = int(s6["goal"])
            return ticks, g_goal

    def save_persisted_settings(self, speed_percent: int | None = None) -> None:
        with self.lock:
            speed = speed_percent if speed_percent is not None else int(self.state["speed_percent"])
            port = str(self.state["serial_port"])
            baud = int(self.state["serial_baud"])
        config.save_settings(speed, port, baud)

    def _smooth_temperature(self, sid: int, raw_temp: int | float | None) -> int | None:
        """对舵机温度做滑动中值 + EMA + 迟滞滤波，消除 NTC/ADC 瞬时抖动导致的数值闪烁与反复告警。"""
        if not hasattr(self, "_temp_windows"):
            self._temp_windows = {}
            self._temp_ema = {}
            self._temp_display = {}
        if not isinstance(raw_temp, (int, float)) or isinstance(raw_temp, bool):
            return self._temp_display.get(sid)
        t_val = int(round(float(raw_temp)))
        if t_val <= 0 or t_val > TEMP_MAX_PLAUSIBLE_C:
            return self._temp_display.get(sid)

        win = self._temp_windows.get(sid)
        if win is None:
            win = deque(maxlen=9)
            self._temp_windows[sid] = win
        win.append(t_val)
        med = float(statistics.median(win))

        prev_ema = self._temp_ema.get(sid)
        ema = med if prev_ema is None else (prev_ema * 0.75 + med * 0.25)
        self._temp_ema[sid] = ema

        prev_disp = self._temp_display.get(sid)
        if prev_disp is None or abs(ema - float(prev_disp)) >= 0.8:
            disp = int(round(ema))
            self._temp_display[sid] = disp
            return disp
        return prev_disp

    def _poll_servo_with_debounce(
        self,
        bus: ServoBus,
        sid: int,
        prev_entry: dict[str, Any] | None,
    ) -> dict[str, Any]:
        """轮询单个舵机状态：瞬时通信抖动先静默重试 1 次，连续 3 帧仍失败才上报异常。"""
        import time

        reading = bus.read_status(sid)
        if _is_transient_comm_error(reading.error):
            time.sleep(0.004)
            reading = bus.read_status(sid)

        if not reading.error:
            self._comm_err_streak[sid] = 0
            return {
                "position": reading.position,
                "goal": reading.goal,
                "temperature": self._smooth_temperature(sid, reading.temperature),
                "voltage": reading.voltage,
                "speed": reading.speed,
                "load": reading.load,
                "torque": reading.torque,
                "moving": reading.moving,
                "error": reading.error,
            }

        if _is_transient_comm_error(reading.error):
            streak = self._comm_err_streak.get(sid, 0) + 1
            self._comm_err_streak[sid] = streak
            has_valid_prev = (
                isinstance(prev_entry, dict)
                and prev_entry.get("position") is not None
                and not prev_entry.get("error")
            )
            if streak < SERVO_COMM_ERROR_CONSECUTIVE and has_valid_prev:
                logger.debug(
                    "舵机 #%d 瞬时通信无响应已防抖忽略 (%d/%d): %s",
                    sid,
                    streak,
                    SERVO_COMM_ERROR_CONSECUTIVE,
                    reading.error,
                )
                return dict(prev_entry)
        else:
            # 硬件状态位故障或底层串口 I/O 异常立即透传，不做通信防抖掩盖
            self._comm_err_streak[sid] = SERVO_COMM_ERROR_CONSECUTIVE

        return {
            "position": reading.position,
            "goal": reading.goal,
            "temperature": reading.temperature,
            "voltage": reading.voltage,
            "speed": reading.speed,
            "load": reading.load,
            "torque": reading.torque,
            "moving": reading.moving,
            "error": reading.error,
        }

    def _poll_loop(self) -> None:
        last_motion_seen = time.monotonic()
        while not self._poll_stop.is_set():
            if self._motion_depth > 0:
                last_motion_seen = time.monotonic()
                self._poll_stop.wait(0.04)
                continue
            with self.lock:
                bus: ServoBus | None = self.state["bus"]
                ids: list[int] = list(self.state["ids"])
                prev_servos: dict[str, Any] = dict(self.state.get("servos") or {})
                in_teach = bool(self.state.get("teach_mode") or self.state.get("vertical_teach_mode"))
            if bus is None or not bus.is_open:
                self._poll_stop.wait(0.5)
                continue
            try:
                snapshot: dict[str, Any] = {}
                for sid in ids:
                    snapshot[str(sid)] = self._poll_servo_with_debounce(
                        bus, sid, prev_servos.get(str(sid))
                    )
            except Exception:
                logger.exception("状态轮询异常,已跳过本轮")
                self._poll_stop.wait(0.5)
                continue
            with self.lock:
                self.state["servos"] = snapshot
                # 首次收到有效高压样本后锁存 12V 标称总线判定，确保欠压跌破 9V 时仍按 12V 阈值告警
                if self._nominal_12v is None:
                    valid_vs = [
                        float(s["voltage"])
                        for s in snapshot.values()
                        if isinstance(s.get("voltage"), (int, float)) and float(s["voltage"]) > 0.5
                    ]
                    if valid_vs:
                        self._nominal_12v = max(valid_vs) >= VOLT_12V_DETECT_THRESHOLD
                raw_health = evaluate_bus_health(snapshot, nominal_12v=self._nominal_12v)
                prev_health = self.state.get("health") or evaluate_bus_health({})
                prev_level = prev_health.get("level")
                if raw_health["level"] == "critical":
                    self._crit_streak += 1
                    if self._crit_streak < HEALTH_CRITICAL_CONSECUTIVE:
                        logger.debug(
                            "硬件健康瞬时严重帧已防抖忽略 (%d/%d): %s",
                            self._crit_streak,
                            HEALTH_CRITICAL_CONSECUTIVE,
                            "; ".join(raw_health["alerts"]),
                        )
                        health = dict(prev_health)
                    else:
                        health = raw_health
                else:
                    self._crit_streak = 0
                    health = raw_health
                self.state["health"] = health
            if health["level"] == "critical" and prev_level != "critical":
                logger.error("硬件健康严重告警: %s", "; ".join(health["alerts"]))
            elif health["level"] == "warn" and prev_level == "ok":
                logger.warning("硬件健康预警: %s", "; ".join(health["alerts"]))
            moved = False
            for sid_str, cur in snapshot.items():
                prev = prev_servos.get(sid_str)
                if not isinstance(prev, dict) or cur.get("position") is None or prev.get("position") is None:
                    moved = True
                    break
                if abs(int(cur["position"]) - int(prev["position"])) >= 2:
                    moved = True
                    break
            now_poll = time.monotonic()
            if moved or in_teach:
                last_motion_seen = now_poll
            poll_wait = 0.035 if (in_teach or (now_poll - last_motion_seen) < 1.0) else 0.15
            self._poll_stop.wait(poll_wait)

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

    def health_snapshot(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.state.get("health") or evaluate_bus_health({}))

    def diagnose_readonly(self, port: str, baud: int) -> dict[str, Any]:
        """只读诊断扫描：强制关闭所有发现舵机力矩（Torque_Enable=0），防止上电抽动。"""
        bus = ServoBus(port, baud, exclusive=True)
        try:
            found = bus.scan(1, 20)
            if found:
                bus.sync_set_torque(found, False)
            readings: dict[str, Any] = {}
            for sid in found:
                r = bus.read_status(sid)
                readings[str(sid)] = {
                    "position": r.position,
                    "load": r.load,
                    "voltage": r.voltage,
                    "temperature": r.temperature,
                    "error": r.error,
                }
            return {
                "port": port,
                "baud": baud,
                "ids": found,
                "torque_disabled": True,
                "servos": readings,
                "health": evaluate_bus_health(readings),
            }
        finally:
            bus.close()

    def open_serial(self, port: str, baud: int) -> list[int]:
        """打开串口、只读扫描舵机（不自动上力矩/不下发位置目标）并开始轮询。"""
        with self.lock:
            old_bus: ServoBus | None = self.state["bus"]
            speed_percent = int(self.state["speed_percent"])
        if old_bus is not None and old_bus.is_open:
            with contextlib.suppress(Exception):
                old_bus.close()

        bus = ServoBus(port, baud, exclusive=True)
        try:
            found = bus.scan(1, 20)
            if found:
                bus.sync_set_acceleration(found, 24)
                bus.sync_set_goal_speed(found, goal_speed_limit(speed_percent))
                hw_limits = bus.read_angle_limits(found)
                from so101.motion.trajectory import get_hardware_joint_limits, set_hardware_joint_limits
                set_hardware_joint_limits(hw_limits)
                if hw_limits:
                    logger.info("已读取舵机硬件 EEPROM 限位: %s", hw_limits)
                    for sid in list(hw_limits.keys()):
                        if sid == 5:
                            continue
                        try:
                            r = bus.read_status(sid)
                            if not r.error and r.position is not None:
                                ensure_servo_eeprom_covers_position(bus, sid, int(r.position))
                        except Exception as exc:
                            logger.debug("检测舵机 #%d EEPROM 限位范围跳过: %s", sid, exc)
                            continue
                    hw_limits = get_hardware_joint_limits()
        except Exception:
            with contextlib.suppress(Exception):
                bus.close()
            raise

        with self.lock:
            self._nominal_12v = None
            self._crit_streak = 0
            self._comm_err_streak.clear()
            self._temp_windows.clear()
            self._temp_ema.clear()
            self._temp_display.clear()
            self.state.update(
                {
                    "bus": bus,
                    "port": port,
                    "baud": baud,
                    "ids": found,
                    "servos": {},
                    "health": evaluate_bus_health({}),
                }
            )
        self.start_polling()
        return found

    def close_serial(self) -> None:
        """停止轮询并关闭串口。"""
        self.stop_polling()
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
            self._nominal_12v = None
            self._comm_err_streak.clear()
            self._temp_windows.clear()
            self._temp_ema.clear()
            self._temp_display.clear()
            self.state.update(
                {
                    "bus": None,
                    "port": None,
                    "baud": None,
                    "ids": [],
                    "servos": {},
                    "health": evaluate_bus_health({}),
                }
            )
        with contextlib.suppress(Exception):
            from so101.motion.trajectory import clear_hardware_joint_limits
            clear_hardware_joint_limits()
        if bus is not None:
            with contextlib.suppress(Exception):
                bus.close()

    def status_snapshot(self) -> dict[str, Any]:
        with self.lock:
            bus = self.state["bus"]
            is_connected = bus is not None and bus.is_open
            return {
                "connected": is_connected,
                "port": self.state["port"] if is_connected else None,
                "baud": self.state["baud"] if is_connected else None,
                "ids": self.state["ids"] if is_connected else [],
                "servos": self.state["servos"] if is_connected else {},
                "health": dict(self.state.get("health") or evaluate_bus_health({})) if is_connected else evaluate_bus_health({}),
                "teach_mode": self.state["teach_mode"] if is_connected else False,
            }

    def freeze_in_place(self) -> bool:
        """急停冻结：读取当前实际位置并立即锁定在当前位置（不突然断力矩，防机械臂砸桌）。"""
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
            ids: list[int] = list(self.state["ids"])
            teach = bool(self.state["teach_mode"])
        if bus is None or not bus.is_open or not ids or teach:
            return False
        present: dict[int, int] = {}
        for sid in ids:
            with contextlib.suppress(Exception):
                r = bus.read_status(sid)
                if r.position is not None:
                    present[sid] = r.position
        if present:
            with contextlib.suppress(Exception):
                bus.sync_set_goals(present)
            return True
        return False

    def startup_autoconnect(self) -> None:
        """启动时自动连接配置的串口；未配置串口时静默跳过。"""
        with self.lock:
            port = str(self.state.get("serial_port") or "").strip()
            baud = int(self.state["serial_baud"])
        if not port:
            logger.debug("未配置默认串口，跳过启动自动连接")
            return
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
        """退出时先安全中止智能体与冻结运动，再停止轮询并关闭串口。"""
        try:
            from so101.agent.state import state as agent_state
            agent_state.request_abort()
        except Exception as exc:
            logger.debug("退出时请求中止智能体异常: %s", exc)
        try:
            self.freeze_in_place()
        except Exception as exc:
            logger.debug("退出时冻结机械臂异常: %s", exc)
        self.stop_polling()
        with self.lock:
            bus: ServoBus | None = self.state["bus"]
            self.state["bus"] = None
        if bus is not None:
            try:
                bus.close()
            except Exception as exc:
                logger.debug("退出时关闭串口异常: %s", exc)


runtime = ArmRuntime()
