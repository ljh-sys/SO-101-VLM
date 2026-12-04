"""测试退出示教就地锁位：兼容 J5 负值(bit15=0x8000)、多圈值(>4095)与非位置模式防自转。"""
from __future__ import annotations

from so101.hardware.servo_bus import REG_GOAL_POSITION, REG_GOAL_SPEED, REG_OPERATING_MODE, REG_PRESENT_POSITION, ServoBus


class _FakeServoBus(ServoBus):
    def __init__(self, raw_pos: int, mode: int = 0) -> None:
        self.raw_pos = raw_pos
        self.mode = mode
        self.writes: list[tuple[int, int, bytes]] = []
        self.torques: list[tuple[int, bool]] = []

    def read_raw(self, sid: int, address: int, length: int) -> tuple[int, bytes]:
        if address == REG_PRESENT_POSITION:
            return 0, bytes([self.raw_pos & 0xFF, (self.raw_pos >> 8) & 0xFF])
        if address == REG_OPERATING_MODE:
            return 0, bytes([self.mode])
        return 0, bytes(length)

    def write(self, sid: int, address: int, data: bytes, ignore_status: bool = False) -> None:
        self.writes.append((sid, address, bytes(data)))

    def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
        self.torques.append((sid, bool(enable)))


def test_lock_in_place_preserves_negative_sign_magnitude_j5() -> None:
    # STS3215 -80 编码为 0x8050 (32848)，原样回写 0x8050，绝不截断成 4095 (0x0FFF)
    bus = _FakeServoBus(raw_pos=0x8050, mode=0)
    info = bus.lock_in_place(5)
    assert info["signed"] == -80
    assert info["goal_raw"] == 0x8050
    assert (5, REG_GOAL_POSITION, bytes([0x50, 0x80])) in bus.writes
    assert bus.torques == [(5, True)]


def test_lock_in_place_preserves_multiturn_over_4095() -> None:
    # 多圈值 4500 (0x1194) 原样回写，绝不截断成 4095 倒转
    bus = _FakeServoBus(raw_pos=4500, mode=0)
    info = bus.lock_in_place(5)
    assert info["signed"] == 4500
    assert info["goal_raw"] == 4500
    assert (5, REG_GOAL_POSITION, bytes([4500 & 0xFF, (4500 >> 8) & 0xFF])) in bus.writes


def test_lock_in_place_stops_wheel_mode_servo() -> None:
    # Operating_Mode=1 (恒速轮模式) 清零 Goal_Speed，不写 Goal_Position 也不按全局速度旋转
    bus = _FakeServoBus(raw_pos=2048, mode=1)
    info = bus.lock_in_place(5)
    assert info["mode"] == 1
    assert (5, REG_GOAL_SPEED, bytes([0, 0])) in bus.writes
    assert all(addr != REG_GOAL_POSITION for _, addr, _ in bus.writes)
    assert bus.torques == [(5, True)]


def test_teach_goto_prelocks_current_then_torque_then_atomic_target() -> None:
    from so101.services.teach_service import TeachService

    calls: list[str] = []

    class _DummyBus:
        def sync_set_goals(self, pos_dict):
            calls.append(f"goals:{pos_dict[5]}")

        def sync_set_torque(self, ids, enable):
            calls.append(f"torque:{enable}")

        def sync_write_pos_ex(self, pos_dict, speeds=None, accel=24):
            calls.append(f"pos_ex:{pos_dict[5]}:acc={accel}")

    svc = TeachService(
        repo=None,  # type: ignore[arg-type]
        get_bus=lambda: _DummyBus(),
        get_ids=lambda: [5],
        is_teach_mode=lambda: False,
        get_servos=lambda: {"5": {"position": 2034}},
    )
    svc._send_smooth_pose(_DummyBus(), {5: 2155})
    assert calls == ["goals:2034", "torque:True", "pos_ex:2155:acc=24"]
