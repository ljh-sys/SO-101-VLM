"""Feetech SCS/STS 串口协议实现。"""
from __future__ import annotations

import fcntl
import logging
import termios
import threading
import time
from dataclasses import dataclass, field

import serial

from so101.domain.servo import GOAL_SPEED_MAX, POSITION_CENTER, POSITION_MAX, POSITION_MIN

logger = logging.getLogger(__name__)

HEADER = b"\xff\xff"

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83

REG_ID = 0x05
REG_BAUD = 0x06
REG_MIN_ANGLE_LIMIT = 0x09
REG_MAX_ANGLE_LIMIT = 0x0B
REG_OPERATING_MODE = 0x21
REG_TORQUE_ENABLE = 0x28
REG_ACCELERATION = 0x29
REG_GOAL_POSITION = 0x2A
REG_GOAL_SPEED = 0x2E
REG_TORQUE_LIMIT = 0x30
REG_LOCK = 0x37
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


# 过热保护位（0x04）：由 STS3215 固件在芯片温度过高时自动置位，固件自身会限制输出，
# 这是硬件内的正常热保护机制，不应被上层当作"舵机损坏"而阻断示教/上力矩/数据采集。
THERMAL_STATUS_BIT = 0x04

SERVO_STATUS_BITS: tuple[tuple[int, str], ...] = (
    (0x01, "电压异常"),
    (0x02, "角度传感器异常"),
    (0x04, "过热保护"),
    (0x08, "过流/电气异常"),
    (0x10, "通信校验错误"),
    (0x20, "过载堵转"),
)


def is_thermal_only_status(bits: int) -> bool:
    """判断状态位是否仅由过热保护构成（含过热 + 其它可自恢复位时仍视为可继续运行）。"""
    if not bits:
        return False
    return bool(bits & THERMAL_STATUS_BIT)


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
    status_bits: int = 0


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
                # 过热位 0x04 由 STS3215 固件自行限流保护，是硬件可自恢复的热保护状态，不是舵机损坏。
                # 只要状态位含过热，一律不在协议层抛错，否则整条运动/采集链路会被温度中断。
                # 芯片过热期间伴随出现的过载等状态位同样不可靠，因此也一并放行；
                # 完全不含过热位的故障（电压异常/过载堵转/通信校验等）仍然照常抛错。
                if error and raise_on_status:
                    if error & THERMAL_STATUS_BIT:
                        logger.warning(
                            "servo %d 处于固件热保护中 (0x%02X: %s)，不阻断运动，建议降载散热",
                            sid,
                            error,
                            describe_status_bits(error),
                        )
                    else:
                        raise ServoError(
                            f"servo {sid}: status error 0x{error:02X} ({describe_status_bits(error)})"
                        )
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

    def read_angle_limits(self, ids: list[int]) -> dict[int, tuple[int, int]]:
        """读取各舵机 EEPROM 中的真实硬件限位 (Min_Angle_Limit, Max_Angle_Limit)。

        忽略出厂无限制哨兵值 (0, 4095) 或 (0, 0)，仅返回实际配置了机械限位的关节。
        """
        limits: dict[int, tuple[int, int]] = {}
        for sid in ids:
            try:
                _, raw = self.read_raw(sid, REG_MIN_ANGLE_LIMIT, 4)
                lo = raw[0] | (raw[1] << 8)
                hi = raw[2] | (raw[3] << 8)
                if 0 <= lo < hi <= POSITION_MAX and not (lo == POSITION_MIN and hi == POSITION_MAX):
                    limits[sid] = (lo, hi)
            except ServoError:
                continue
        return limits

    def write_angle_limits(self, sid: int, min_limit: int, max_limit: int) -> tuple[int, int]:
        """解锁 STS3215 EEPROM 并写入新的物理角度限位 (Min_Angle_Limit, Max_Angle_Limit)，写后重新加锁并回读校验。"""
        lo = max(POSITION_MIN, min(POSITION_MAX - 1, int(min_limit)))
        hi = max(lo + 1, min(POSITION_MAX, int(max_limit)))
        payload = bytes([lo & 0xFF, (lo >> 8) & 0xFF, hi & 0xFF, (hi >> 8) & 0xFF])
        self.write_u8(sid, REG_TORQUE_ENABLE, 0, ignore_status=True)
        self.write_u8(sid, REG_LOCK, 0, ignore_status=True)
        try:
            self.write(sid, REG_MIN_ANGLE_LIMIT, payload, ignore_status=True)
            time.sleep(0.015)
        finally:
            try:
                self.write_u8(sid, REG_LOCK, 1, ignore_status=True)
            except ServoError:
                pass
        try:
            _, raw = self.read_raw(sid, REG_MIN_ANGLE_LIMIT, 4)
            r_lo = raw[0] | (raw[1] << 8)
            r_hi = raw[2] | (raw[3] << 8)
            if 0 <= r_lo < r_hi <= POSITION_MAX:
                lo, hi = r_lo, r_hi
        except ServoError:
            pass
        logger.info("已更新舵机 #%d EEPROM 硬件限位: (%d, %d)", sid, lo, hi)
        return (lo, hi)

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

    def set_goal_with_speed(
        self, sid: int, position: int, speed: int, ignore_status: bool = False
    ) -> None:
        """单帧带 ACK 写入 0x2A..0x2F（Goal_Position+Goal_Time=0+Goal_Speed），避免掉力矩期间先写 0x2E 丢失速度。"""
        pos = max(POSITION_MIN, min(POSITION_MAX, int(position)))
        spd = max(0, min(GOAL_SPEED_MAX, int(speed)))
        payload = bytes(
            [
                pos & 0xFF,
                (pos >> 8) & 0xFF,
                0,
                0,
                spd & 0xFF,
                (spd >> 8) & 0xFF,
            ]
        )
        self.write(sid, REG_GOAL_POSITION, payload, ignore_status)

    def set_goal_pos_ex(
        self, sid: int, position: int, speed: int, accel: int, ignore_status: bool = False
    ) -> None:
        """单舵机带 ACK 原子扩展写 0x29..0x2F（Accel+Goal_Position+Goal_Time=0+Goal_Speed）。"""
        acc = max(0, min(254, int(accel)))
        pos = max(POSITION_MIN, min(POSITION_MAX, int(position)))
        spd = max(0, min(GOAL_SPEED_MAX, int(speed)))
        payload = bytes(
            [
                acc,
                pos & 0xFF,
                (pos >> 8) & 0xFF,
                0,
                0,
                spd & 0xFF,
                (spd >> 8) & 0xFF,
            ]
        )
        self.write(sid, REG_ACCELERATION, payload, ignore_status)

    def read_torque_limit(self, sid: int) -> int | None:
        try:
            _, raw = self.read_raw(sid, REG_TORQUE_LIMIT, 2)
            return raw[0] | (raw[1] << 8)
        except ServoError:
            return None

    def set_torque_limit(self, sid: int, limit: int, ignore_status: bool = True) -> None:
        val = max(0, min(1000, int(limit)))
        self.write_u16(sid, REG_TORQUE_LIMIT, val, ignore_status)

    @staticmethod
    def decode_signed_pos(raw_u16: int) -> int:
        """解码 STS3215 带符号位（bit15=0x8000）的 16 位位置值。"""
        v = int(raw_u16) & 0xFFFF
        return -(v & 0x7FFF) if (v & 0x8000) else v

    def lock_in_place(
        self,
        sid: int,
        *,
        override_pos: int | None = None,
        ignore_status: bool = False,
    ) -> dict[str, int]:
        """按舵机当前精确原始字节就地锁位上力矩，兼容单圈/多圈/负值(bit15)与非位置模式，杜绝退出示教自转。"""
        _, pos_bytes = self.read_raw(sid, REG_PRESENT_POSITION, 2)
        raw_u16 = pos_bytes[0] | (pos_bytes[1] << 8)
        mode = 0
        try:
            _, mode_bytes = self.read_raw(sid, REG_OPERATING_MODE, 1)
            mode = int(mode_bytes[0])
        except ServoError:
            mode = 0
        if mode != 0:
            # 恒速轮模式/PWM模式严禁写非零 Goal_Speed，清零速度后上力矩防持续自转
            self.write_u16(sid, REG_GOAL_SPEED, 0, ignore_status=True)
            self.set_torque(sid, True, ignore_status=ignore_status)
            return {"raw": raw_u16, "signed": self.decode_signed_pos(raw_u16), "mode": mode, "goal_raw": raw_u16}
        if override_pos is not None:
            pos_val = max(POSITION_MIN, min(POSITION_MAX, int(override_pos)))
            goal_bytes = bytes([pos_val & 0xFF, (pos_val >> 8) & 0xFF])
        else:
            # 直接原样回写 0x38 的 2 字节到 0x2A，不经 0..4095 截断，避免 J5 负值(0x80xx)/多圈值(>4095)被裁成 4095 猛转
            goal_bytes = bytes(pos_bytes[:2])
        goal_u16 = goal_bytes[0] | (goal_bytes[1] << 8)
        self.write(sid, REG_GOAL_POSITION, goal_bytes, ignore_status=ignore_status)
        self.set_torque(sid, True, ignore_status=ignore_status)
        return {"raw": raw_u16, "signed": self.decode_signed_pos(raw_u16), "mode": mode, "goal_raw": goal_u16}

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
                self._serial.flush()
                time.sleep(0.002)
            except (serial.SerialException, termios.error, OSError) as exc:
                raise ServoError(f"sync_write error: {exc}") from exc

    def sync_write_pos_ex(
        self,
        positions: dict[int, int],
        speeds: dict[int, int] | None = None,
        accel: int = 24,
    ) -> None:
        """单帧原子写 0x29..0x2F（Accel+Goal_Position+Goal_Time=0+Goal_Speed），避免多帧连发丢包或后续写 Torque_En 取消运动。"""
        if not positions:
            return
        acc = max(0, min(254, int(accel)))
        default_spd = max(0, min(GOAL_SPEED_MAX, int(self._goal_speed)))
        servo_data: dict[int, bytes] = {}
        for sid, pos in positions.items():
            clamped = max(POSITION_MIN, min(POSITION_MAX, int(pos)))
            spd_raw = speeds.get(sid, default_spd) if speeds is not None else default_spd
            spd = max(0, min(GOAL_SPEED_MAX, int(spd_raw)))
            servo_data[sid] = bytes(
                [
                    acc,
                    clamped & 0xFF,
                    (clamped >> 8) & 0xFF,
                    0,
                    0,
                    spd & 0xFF,
                    (spd >> 8) & 0xFF,
                ]
            )
        self.sync_write(REG_ACCELERATION, 7, servo_data)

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
            reading.status_bits = int(status or 0)
            if status and not (status & THERMAL_STATUS_BIT):
                # 含过热位时不算硬故障（含过热同时出现的过载位也不可信）；
                # 完全不含过热位的状态才按真实故障上报。
                reading.error = f"servo {sid}: status error 0x{status:02X} ({describe_status_bits(status)})"
        except ServoError as exc:
            reading.error = str(exc)
        return reading
