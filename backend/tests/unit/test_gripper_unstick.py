"""测试 J6 夹爪防硬限位卡死、细小物体闭环稳力夹紧（150~225 负载不掉不触发 250 过载）、空闭泄压与搬运保压。"""
from __future__ import annotations

from dataclasses import dataclass

from so101.kinematics.gripper import is_gripper_holding
from so101.motion.gripper import (
    GRIPPER_GRIP_LOAD_MAX,
    GRIPPER_GRIP_LOAD_MIN,
    _clamp_gripper_target_to_hw,
    execute_gripper,
)
from so101.motion.trajectory import clear_hardware_joint_limits, execute_cartesian_path, set_hardware_joint_limits


@dataclass
class _Reading:
    position: int
    load: int = 0
    error: str | None = None


class _MockGripperBus:
    def __init__(self, start_pos: int, *, reset_breaks_free: bool) -> None:
        self.pos = start_pos
        self.torque_limit = 500
        self.torque_limit_history: list[int] = []
        self.torque_history: list[bool] = []
        self.accel_history: list[int] = []
        self.goal_speed_history: list[tuple[int, int]] = []
        self.reset_breaks_free = reset_breaks_free
        self.target = start_pos
        self.reset_done = False

    def read_status(self, sid: int) -> _Reading:
        if self.reset_done and self.reset_breaks_free and self.pos < self.target:
            self.pos = min(self.target, self.pos + 350)
        load = 1524 if (self.pos != self.target) else 0
        return _Reading(position=self.pos, load=load, error=None)

    def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
        self.torque_history.append(bool(enable))
        if not enable:
            self.reset_done = True

    def sync_set_acceleration(self, ids: list[int], accel: int) -> None:
        self.accel_history.append(int(accel))

    def set_goal_with_speed(self, sid: int, position: int, speed: int, ignore_status: bool = False) -> None:
        self.target = int(position)
        self.goal_speed_history.append((int(position), int(speed)))

    def set_goal(self, sid: int, position: int, ignore_status: bool = False) -> None:
        self.target = int(position)

    def read_torque_limit(self, sid: int) -> int:
        return self.torque_limit

    def set_torque_limit(self, sid: int, limit: int, ignore_status: bool = True) -> None:
        self.torque_limit = int(limit)
        self.torque_limit_history.append(int(limit))


class _SmallObjectGripBus:
    """模拟夹取细小物体（停在 object_pos，越往闭合压负载按 P 增益线性上升）。"""

    def __init__(self, start_pos: int, object_pos: int, stiffness: float = 10.0) -> None:
        self.pos = start_pos
        self.object_pos = object_pos
        self.stiffness = stiffness
        self.target = start_pos
        self.goals: list[int] = []

    def sync_set_acceleration(self, ids: list[int], accel: int) -> None:
        pass

    def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
        pass

    def set_goal_with_speed(self, sid: int, position: int, speed: int, ignore_status: bool = False) -> None:
        self.set_goal(sid, position, ignore_status=ignore_status)

    def set_goal(self, sid: int, position: int, ignore_status: bool = False) -> None:
        self.target = int(position)
        self.goals.append(self.target)
        # 爪子只能走到 object_pos，越往闭合压产生弹性/接触负载
        self.pos = max(self.object_pos, self.target)

    def read_status(self, sid: int) -> _Reading:
        squeeze = max(0, self.pos - self.target)
        load = min(500, int(round(squeeze * self.stiffness)))
        return _Reading(position=self.pos, load=load, error=None)


def test_gripper_hw_margin_clamp() -> None:
    try:
        set_hardware_joint_limits({6: (1434, 2903)})
        # 尊重完整 EEPROM 行程，不再强行内缩 20/25 tick 余量（保障细小物体贴合夹紧）
        assert _clamp_gripper_target_to_hw(1434, 2850, 1434) == 1434
        assert _clamp_gripper_target_to_hw(1400, 2850, 1434) == 1434
        assert _clamp_gripper_target_to_hw(2903, 2903, 1450) == 2903
        assert _clamp_gripper_target_to_hw(3000, 2903, 1450) == 2903
        assert _clamp_gripper_target_to_hw(2000, 2850, 1450) == 2000
    finally:
        clear_hardware_joint_limits()


def test_gripper_never_exceeds_rated_torque_or_uses_zero_accel() -> None:
    clear_hardware_joint_limits()
    bus = _MockGripperBus(1454, reset_breaks_free=True)
    res = execute_gripper(bus, open_gripper=True, timeout_s=3.0)  # type: ignore[arg-type]
    assert res["timed_out"] is False
    assert res["warning"] == ""
    assert res["gripper_tick"] >= 2700
    assert bus.torque_limit_history == []
    assert bus.torque_limit == 500
    assert all(a >= 20 for a in bus.accel_history)
    assert True not in bus.torque_history


def test_gripper_open_timeout_relieves_safely_within_rated_torque() -> None:
    clear_hardware_joint_limits()
    bus = _MockGripperBus(1443, reset_breaks_free=False)
    res = execute_gripper(bus, open_gripper=True, timeout_s=1.0)  # type: ignore[arg-type]
    assert res["timed_out"] is True
    assert "超时受阻" in res["warning"]
    assert bus.torque_limit == 500
    assert bus.torque_limit_history == []
    assert res["gripper_goal_tick"] <= 1443


def test_small_object_closed_loop_firm_grip_without_overload() -> None:
    try:
        # 模拟 Arm #3 硬件限位 1415..2888；细小物体停在 1465（高于默认空闭 1450 仅 15 tick）能直接夹紧不掉
        set_hardware_joint_limits({6: (1415, 2888)})
        bus = _SmallObjectGripBus(start_pos=2400, object_pos=1465, stiffness=12.0)
        res = execute_gripper(bus, open_gripper=False, timeout_s=2.0)  # type: ignore[arg-type]
        assert res["holding"] is True
        # 最终夹持负载精准收敛在 [150, 225] 安全黄金区（不掉也不触发 250 过载卸力）
        assert GRIPPER_GRIP_LOAD_MIN <= res["load"] <= GRIPPER_GRIP_LOAD_MAX
        # 最终目标保留有效预紧（target < pos），且不越过物理 EEPROM 下限 1415
        assert bus.target < bus.pos
        assert bus.target >= 1415
    finally:
        clear_hardware_joint_limits()


def test_cross_arm_empty_close_not_misclassified_as_holding() -> None:
    try:
        # 旧臂标定 close=1440，换到 Min=1528 的新臂 -> 有效空闭以新臂真实 EEPROM 下限 1528 为准
        set_hardware_joint_limits({6: (1528, 3015)})
        assert is_gripper_holding(1528, load=80) is False
        # 新臂上夹到细小物体（停在 1544，delta=16 tick 且 load=160）应准确判为持物
        assert is_gripper_holding(1544, load=160) is True
    finally:
        clear_hardware_joint_limits()


def test_arm_only_transport_never_overwrites_j6_grip_preload() -> None:
    clear_hardware_joint_limits()
    j6_touched: list[str] = []

    class _TransportBus:
        def read_status(self, sid: int) -> _Reading:
            return _Reading(position=2048, load=0, error=None)

        def sync_set_goals(self, pos_dict: dict[int, int]) -> None:
            if 6 in pos_dict:
                j6_touched.append(f"goals:{pos_dict[6]}")

        def sync_set_torque(self, ids: list[int], enable: bool) -> None:
            if 6 in ids:
                j6_touched.append(f"torque:{enable}")

        def sync_set_acceleration(self, ids: list[int], accel: int) -> None:
            pass

        def sync_set_goal_speeds(self, speeds: dict[int, int]) -> None:
            pass

    start = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 1650}
    wp = {1: 2050, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 1650}
    execute_cartesian_path(_TransportBus(), start, [wp], timeout_s=0.4)  # type: ignore[arg-type]
    # arm_only 搬运过程严禁触碰 J6 的 Goal_Position 或 Torque_Enable
    assert j6_touched == []


def test_servo_bus_set_goal_pos_ex_atomic_frame() -> None:
    from so101.domain.servo import GOAL_SPEED_MAX
    from so101.hardware.servo_bus import REG_ACCELERATION, REG_GOAL_POSITION, ServoBus

    writes: list[tuple[int, int, bytes, bool]] = []
    bus = ServoBus.__new__(ServoBus)

    def _fake_write(sid: int, address: int, data: bytes, ignore_status: bool = False) -> None:
        writes.append((sid, address, bytes(data), ignore_status))

    bus.write = _fake_write  # type: ignore[method-assign]

    bus.set_goal_pos_ex(6, 2618, GOAL_SPEED_MAX, 254, ignore_status=True)
    assert len(writes) == 1
    assert writes[0] == (
        6,
        REG_ACCELERATION,
        bytes(
            [
                254,
                2618 & 0xFF,
                (2618 >> 8) & 0xFF,
                0,
                0,
                GOAL_SPEED_MAX & 0xFF,
                (GOAL_SPEED_MAX >> 8) & 0xFF,
            ]
        ),
        True,
    )

    writes.clear()
    bus.set_goal_with_speed(6, 2618, GOAL_SPEED_MAX, ignore_status=True)
    assert len(writes) == 1
    assert writes[0] == (
        6,
        REG_GOAL_POSITION,
        bytes(
            [
                2618 & 0xFF,
                (2618 >> 8) & 0xFF,
                0,
                0,
                GOAL_SPEED_MAX & 0xFF,
                (GOAL_SPEED_MAX >> 8) & 0xFF,
            ]
        ),
        True,
    )

    writes.clear()
    bus.set_goal_pos_ex(6, 9999, 9999, 300, ignore_status=False)
    assert writes[0][2] == bytes([254, 0xFF, 0x0F, 0, 0, 0xFF, 0x0F])
    assert writes[0][3] is False


def test_fast_release_after_overload_applies_atomic_speed_and_accel() -> None:
    from so101.domain.servo import GOAL_SPEED_MAX
    from so101.hardware.servo_bus import REG_GOAL_SPEED
    from so101.kinematics.gripper import gripper_open_tick
    from so101.motion.gripper import GRIPPER_RELEASE_ACCEL

    clear_hardware_joint_limits()
    target_expected = gripper_open_tick()
    events: list[tuple] = []

    @dataclass
    class _StatusReading:
        position: int
        load: int = 0
        error: str | None = None
        status_bits: int = 0

    class _AtomicOverloadBus:
        def __init__(self) -> None:
            self.reads = 0

        def read_status(self, sid: int) -> _StatusReading:
            self.reads += 1
            if self.reads == 1:
                # 含过热位 0x04 + 过载位 0x20 时上层 error 为 None，仍必须触发复位
                return _StatusReading(position=1340, load=500, error=None, status_bits=0x24)
            return _StatusReading(position=target_expected, load=20, error=None, status_bits=0)

        def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
            events.append(("torque", sid, bool(enable)))

        def set_goal_pos_ex(
            self, sid: int, position: int, speed: int, accel: int, ignore_status: bool = False
        ) -> None:
            events.append(("pos_ex", sid, int(position), int(speed), int(accel)))

        def write_u16(self, sid: int, address: int, value: int, ignore_status: bool = False) -> None:
            events.append(("u16", sid, int(address), int(value)))

    res = execute_gripper(_AtomicOverloadBus(), open_gripper=True, timeout_s=1.0, fast_release=True)  # type: ignore[arg-type]
    assert res["timed_out"] is False
    assert res["warning"] == ""
    assert res["gripper_tick"] >= target_expected - 55
    assert events[0] == ("torque", 6, False)
    assert events[1] == ("pos_ex", 6, target_expected, GOAL_SPEED_MAX, GRIPPER_RELEASE_ACCEL)
    assert events[2] == ("u16", 6, REG_GOAL_SPEED, GOAL_SPEED_MAX)


def test_fast_release_10ms_poll_does_not_false_reset_or_early_abort() -> None:
    import time

    from so101.kinematics.gripper import gripper_open_tick

    clear_hardware_joint_limits()
    target_expected = gripper_open_tick()
    torque_resets: list[bool] = []

    class _SlowStartPauseOpenBus:
        def __init__(self) -> None:
            self.t_start: float | None = None

        def read_status(self, sid: int) -> _Reading:
            if self.t_start is None:
                self.t_start = time.monotonic()
                return _Reading(position=1340, load=120, error=None)
            dt = time.monotonic() - self.t_start
            if dt < 0.12:
                # 120ms 内仅动 8 tick，旧逻辑 8 次*10ms=80ms 会误判起步受阻复位
                return _Reading(position=1348, load=120, error=None)
            if dt < 0.18:
                # 60ms 短暂滞留半开位置 1600，旧逻辑 moved_far 且 5 次*10ms=50ms 会误判到位提前退出
                return _Reading(position=1600, load=110, error=None)
            return _Reading(position=target_expected, load=20, error=None)

        def set_torque(self, sid: int, enable: bool, ignore_status: bool = False) -> None:
            torque_resets.append(bool(enable))

        def set_goal_pos_ex(
            self, sid: int, position: int, speed: int, accel: int, ignore_status: bool = False
        ) -> None:
            pass

    res = execute_gripper(_SlowStartPauseOpenBus(), open_gripper=True, timeout_s=1.0, fast_release=True)  # type: ignore[arg-type]
    assert torque_resets == []
    assert res["open"] is True
    assert res["timed_out"] is False
    assert res["warning"] == ""
    assert res["gripper_tick"] >= target_expected - 55
