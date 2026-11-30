"""Feetech SCS/STS 串口协议实现。"""
from __future__ import annotations

import fcntl
import termios
import threading
import time
from dataclasses import dataclass, field

import serial

from so101.domain.servo import GOAL_SPEED_MAX, POSITION_CENTER, POSITION_MAX, POSITION_MIN

HEADER = b"\xff\xff"

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83

REG_ID = 0x05
REG_BAUD = 0x06
REG_TORQUE_ENABLE = 0x28
REG_ACCELERATION = 0x29
REG_GOAL_POSITION = 0x2A
REG_GOAL_SPEED = 0x2E
REG_PRESENT_POSITION = 0x38
REG_PRESENT_SPEED = 0x3A
REG_PRESENT_LOAD = 0x3C
REG_PRESENT_VOLTAGE = 0x3E
REG_PRESENT_TEMPERATURE = 0x3F
REG_MOVING = 0x42

def goal_speed_limit(percent: int) -> int:
    """把 1-100% 映射为 Goal_Velocity 原始值,100% 使用 0(不限速)。"""
    if percent >= 100:
        return 0
    return max(1, round(GOAL_SPEED_MAX * percent / 100))


class ServoError(RuntimeError):
    pass


SERVO_STATUS_BITS: tuple[tuple[int, str], ...] = (
    (0x01, "电压异常"),
    (0x02, "角度传感器异常"),
    (0x04, "过热保护"),
    (0x08, "过流/电气异常"),
    (0x10, "通信校验错误"),
    (0x20, "过载堵转"),
)


def describe_status_bits(bits: int) -> str:
    """将 Feetech STS3215 状态错误位掩码翻译为可读中文。"""
    labels = [label for mask, label in SERVO_STATUS_BITS if bits & mask]
    return "、".join(labels) if labels else f"未知状态 0x{bits:02X}"


def _checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def build_frame(sid: int, instruction: int, params: bytes = b"") -> bytes:
    body = bytes([sid, len(params) + 2, instruction]) + params
    return HEADER + body + bytes([_checksum(body)])


@dataclass
class ServoReading:
    id: int
    position: int | None = None
    goal: int | None = None
    speed: int | None = None
    load: int | None = None
    voltage: float | None = None
    temperature: int | None = None
    torque: bool | None = None
    moving: bool | None = None
    error: str | None = None


class ServoBus:
    """Feetech 总线连接，带线程锁与进程级串口独占锁（fcntl.flock）。"""

    def __init__(
        self,
        port: str,
        baud: int = 1_000_000,
        timeout: float = 0.05,
        *,
        exclusive: bool = True,
    ) -> None:
        self.port = port
        self.baud = baud
        self._lock = threading.RLock()
        self._goal_speed = 0
        self._flocked = False
        self._serial = serial.Serial(port, baud, timeout=timeout, write_timeout=0.2)
        if exclusive:
            try:
                fcntl.flock(self._serial.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                self._flocked = True
            except BlockingIOError as exc:
                self._serial.close()
                raise ServoError(f"串口 {port} 已被其他进程独占占用，请先关闭其他占用程序") from exc
            except OSError:
                # 部分非标准伪终端不支持 flock，跳过而不阻断测试
                self._flocked = False
        self._serial.reset_input_buffer()
        time.sleep(0.05)

    def close(self) -> None:
        with self._lock:
            if self._serial.is_open:
                if self._flocked:
                    try:
                        fcntl.flock(self._serial.fileno(), fcntl.LOCK_UN)
                    except OSError:
                        pass
                    self._flocked = False
                self._serial.close()

    @property
    def is_open(self) -> bool:
        return self._serial.is_open

    def _transact(
        self,
        sid: int,
        instruction: int,
        params: bytes = b"",
        raise_on_status: bool = True,
    ) -> tuple[int, bytes]:
        with self._lock:
            try:
                self._serial.reset_input_buffer()
                self._serial.write(build_frame(sid, instruction, params))
                deadline = time.monotonic() + float(self._serial.timeout or 0.05) + 0.015
                buffer = b""
                while time.monotonic() < deadline:
                    waiting = self._serial.in_waiting
                    if waiting > 0:
                        chunk = self._serial.read(waiting)
                    else:
                        idx_hdr = buffer.find(HEADER)
                        if idx_hdr > 0:
                            buffer = buffer[idx_hdr:]
                        if len(buffer) >= 4 and buffer[:2] == HEADER:
                            need = max(1, min(64, (4 + buffer[3]) - len(buffer)))
                        else:
                            need = 1
                        chunk = self._serial.read(need)
                    if chunk:
                        buffer += chunk
                    # 找帧头并校验 ID
                    idx = buffer.find(HEADER)
                    if idx > 0:
                        buffer = buffer[idx:]
                    if len(buffer) >= 6 and buffer[:2] == HEADER:
                        length = buffer[3]
                        total = 4 + length
                        if len(buffer) >= total:
                            if buffer[2] == sid:
                                break
                            # ID 不匹配时丢弃帧头继续找
                            next_hdr = buffer.find(HEADER, 2)
                            if next_hdr != -1:
                                buffer = buffer[next_hdr:]
                            else:
                                buffer = b""
                if len(buffer) < 6 or buffer[:2] != HEADER:
                    raise ServoError(f"servo {sid}: no response")
                length = buffer[3]
                total = 4 + length
                if len(buffer) < total:
                    raise ServoError(f"servo {sid}: truncated frame")
                if buffer[2] != sid:
                    raise ServoError(f"servo {sid}: wrong id in reply ({buffer[2]})")
                error = buffer[4]
                payload = buffer[5 : total - 1]
                if _checksum(buffer[2 : total - 1]) != buffer[total - 1]:
                    raise ServoError(f"servo {sid}: checksum mismatch")
                if error and raise_on_status:
                    raise ServoError(f"servo {sid}: status error 0x{error:02X} ({describe_status_bits(error)})")
                return error, payload
            except (serial.SerialException, termios.error, OSError) as exc:
                raise ServoError(f"servo {sid}: serial I/O error: {exc}") from exc

    def ping(self, sid: int) -> bool:
        try:
            self._transact(sid, INST_PING, raise_on_status=False)
            return True
        except ServoError:
            return False

    def scan(self, first: int = 1, last: int = 20) -> list[int]:
        return [sid for sid in range(first, last + 1) if self.ping(sid)]

    def read(self, sid: int, address: int, length: int) -> bytes:
        _, payload = self._transact(sid, INST_READ, bytes([address, length]))
        if len(payload) < length:
            raise ServoError(f"servo {sid}: short read ({len(payload)} < {length})")
        return payload[:length]

    def read_u16(self, sid: int, address: int) -> int:
        data = self.read(sid, address, 2)
        return data[0] | (data[1] << 8)

    def read_u8(self, sid: int, address: int) -> int:
        return self.read(sid, address, 1)[0]

    def read_raw(self, sid: int, address: int, length: int) -> tuple[int, bytes]:
        """读取数据并返回状态字节;状态错误不抛异常,用于诊断和故障读取。"""
        error, payload = self._transact(
            sid, INST_READ, bytes([address, length]), raise_on_status=False
        )
        if len(payload) < length:
            raise ServoError(f"servo {sid}: short read ({len(payload)} < {length})")
        return error, payload[:length]

    def write(self, sid: int, address: int, data: bytes, ignore_status: bool = False) -> None:
        self._transact(
            sid,
            INST_WRITE,
            bytes([address]) + data,
            raise_on_status=not ignore_status,
        )

    def write_u16(self, sid: int, address: int, value: int, ignore_status: bool = False) -> None:
        self.write(sid, address, bytes([value & 0xFF, (value >> 8) & 0xFF]), ignore_status)

    def write_u8(self, sid: int, address: int, value: int, ignore_status: bool = False) -> None:
        self.write(sid, address, bytes([value & 0xFF]), ignore_status)

    def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
        self.write_u8(sid, REG_TORQUE_ENABLE, 1 if enable else 0, ignore_status)

    def set_goal_speed(self, speed: int) -> None:
        """设置后续位置指令的速度上限,不产生总线通信。"""
        self._goal_speed = max(0, min(GOAL_SPEED_MAX, int(speed)))

    def sync_set_goal_speed(self, ids: list[int], speed: int) -> None:
        """同步设置多个舵机的速度上限，1 帧广播。"""
        raw = max(0, min(GOAL_SPEED_MAX, int(speed)))
        self._goal_speed = raw
        servo_data = {sid: bytes([raw & 0xFF, (raw >> 8) & 0xFF]) for sid in ids}
        self.sync_write(REG_GOAL_SPEED, 2, servo_data)

    def sync_set_goal_speeds(self, speeds: dict[int, int]) -> None:
        """按关节同步设置各自速度上限（1 帧广播），用于多轴同步平滑到达。"""
        servo_data: dict[int, bytes] = {}
        for sid, spd in speeds.items():
            raw = max(0, min(GOAL_SPEED_MAX, int(spd)))
            servo_data[sid] = bytes([raw & 0xFF, (raw >> 8) & 0xFF])
        if servo_data:
            self.sync_write(REG_GOAL_SPEED, 2, servo_data)

    def sync_set_acceleration(self, ids: list[int], accel: int) -> None:
        """同步设置舵机硬件加减速斜率（0x29，单位 100 ticks/s²；20~35 为丝滑 S 启停）。"""
        raw = max(0, min(254, int(accel)))
        servo_data = {sid: bytes([raw]) for sid in ids}
        if servo_data:
            self.sync_write(REG_ACCELERATION, 1, servo_data)

    def set_goal(self, sid: int, position: int, ignore_status: bool = False) -> None:
        position = max(POSITION_MIN, min(POSITION_MAX, int(position)))
        speed = self._goal_speed
        self.write_u16(sid, REG_GOAL_SPEED, speed, ignore_status)
        self.write_u16(sid, REG_GOAL_POSITION, position, ignore_status)

    def sync_write(self, start_addr: int, data_len: int, servo_data: dict[int, bytes]) -> None:
        """同步写指令（0x83），一帧完成多舵机写入。"""
        if not servo_data:
            return
        params = bytearray([start_addr, data_len])
        for sid, data in servo_data.items():
            params.append(sid & 0xFF)
            params.extend(data[:data_len])
        frame = build_frame(0xFE, INST_SYNC_WRITE, bytes(params))
        with self._lock:
            try:
                self._serial.write(frame)
            except (serial.SerialException, termios.error, OSError) as exc:
                raise ServoError(f"sync_write error: {exc}") from exc

    def sync_set_goals(self, positions: dict[int, int]) -> None:
        """同步设置多个舵机的目标位置，1 帧广播完成，耗时 <0.5ms。"""
        servo_data = {}
        for sid, pos in positions.items():
            clamped = max(POSITION_MIN, min(POSITION_MAX, int(pos)))
            servo_data[sid] = bytes([clamped & 0xFF, (clamped >> 8) & 0xFF])
        self.sync_write(REG_GOAL_POSITION, 2, servo_data)

    def sync_set_torque(self, ids: list[int], enable: bool) -> None:
        """同步开启或关闭多个舵机力矩。"""
        val = 1 if enable else 0
        servo_data = {sid: bytes([val]) for sid in ids}
        self.sync_write(REG_TORQUE_ENABLE, 1, servo_data)

    def read_status(self, sid: int) -> ServoReading:
        """读取反馈块 (单次读取 0x38 起 8 字节获取位置、速度、负载、电压、温度、状态码)。"""
        reading = ServoReading(id=sid)
        try:
            status, block = self.read_raw(sid, REG_PRESENT_POSITION, 8)
            reading.position = block[0] | (block[1] << 8)
            raw_speed = block[2] | (block[3] << 8)
            reading.speed = raw_speed - 0x10000 if raw_speed & 0x8000 else raw_speed
            raw_load = block[4] | (block[5] << 8)
            reading.load = raw_load & 0x03FF
            reading.voltage = block[6] / 10.0
            reading.temperature = block[7]
            if status:
                reading.error = f"servo {sid}: status error 0x{status:02X} ({describe_status_bits(status)})"
        except ServoError as exc:
            reading.error = str(exc)
        return reading
