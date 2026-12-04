"""测试 J6 夹爪防硬限位楔死/扫齿：60 tick 闭合安全余量、严禁超 500 力矩与 Accel=0、过载泄压与卡滞告警。"""
from __future__ import annotations

from dataclasses import dataclass

from so101.motion.gripper import _clamp_gripper_target_to_hw, execute_gripper
from so101.motion.trajectory import clear_hardware_joint_limits, set_hardware_joint_limits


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


def test_gripper_hw_margin_clamp() -> None:
    try:
        set_hardware_joint_limits({6: (1434, 2903)})
        # 闭合侧留 60 tick (1434+60=1494)，张开侧留 35 tick (2903-35=2868)
        assert _clamp_gripper_target_to_hw(1434, 2850, 1434) == 1494
        assert _clamp_gripper_target_to_hw(1450, 2850, 1450) == 1494
        assert _clamp_gripper_target_to_hw(2903, 2903, 1450) == 2868
        assert _clamp_gripper_target_to_hw(2000, 2850, 1450) == 2000
    finally:
        clear_hardware_joint_limits()


def test_gripper_never_exceeds_rated_torque_or_uses_zero_accel() -> None:
    clear_hardware_joint_limits()
    bus = _MockGripperBus(1494, reset_breaks_free=True)
    res = execute_gripper(bus, open_gripper=True, timeout_s=3.0)  # type: ignore[arg-type]
    assert res["jammed"] is False
    assert res["warning"] == ""
    assert res["gripper_tick"] >= 2700
    # 严禁超 500 额定力矩、严禁 Accel=0、严禁先写 set_torque(True) 触发 Goal=0
    assert bus.torque_limit_history == []
    assert bus.torque_limit == 500
    assert all(a >= 20 for a in bus.accel_history)
    assert True not in bus.torque_history


def test_gripper_true_jam_aborts_fast_and_locks_in_place() -> None:
    clear_hardware_joint_limits()
    bus = _MockGripperBus(1443, reset_breaks_free=False)
    res = execute_gripper(bus, open_gripper=True, timeout_s=2.5)  # type: ignore[arg-type]
    assert res["jammed"] is True
    assert "卡滞" in res["warning"]
    assert bus.torque_limit == 500
    assert bus.torque_limit_history == []
    assert bus.target == 1443
