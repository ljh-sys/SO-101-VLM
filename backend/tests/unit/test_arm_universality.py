"""测试异构装机机械臂通用性：不硬编码 2048、尊重各舵机 EEPROM 真实限位、J5 不绕路撞限位。"""
from __future__ import annotations

from contextlib import contextmanager
from typing import Iterator

from so101.kinematics import fk
from so101.motion.presets import _needs_pre_park, build_pre_park_ticks
from so101.motion.trajectory import (
    clamp_joint_tick_to_limits,
    clear_hardware_joint_limits,
    set_hardware_joint_limits,
)


@contextmanager
def _with_joint_calib(calib: dict[int, tuple[int, float]]) -> Iterator[None]:
    orig = fk.get_arm_joint_calib
    fk.get_arm_joint_calib = lambda: dict(calib)  # type: ignore[assignment]
    try:
        yield
    finally:
        fk.get_arm_joint_calib = orig  # type: ignore[assignment]


def test_pre_park_never_forces_j5_to_2048() -> None:
    clear_hardware_joint_limits()
    neutral = {sid: (1, 0.0) for sid in range(1, 6)}
    with _with_joint_calib(neutral):
        curr = {1: 2048, 2: 2048, 3: 2048, 4: 2900, 5: 1120, 6: 2200}
        home = {1: 2048, 2: 1400, 3: 2800, 4: 2400, 5: 1100, 6: 2200}

        pre = build_pre_park_ticks(curr, home)
        # 传入目标位姿时，J5 应直接朝目标 1100 过渡，绝不绕路 2048
        assert pre[5] == 1100

        # 未传入目标位姿时，J5 应保持当前 1120，绝不强拉到 2048
        pre_no_tgt = build_pre_park_ticks(curr)
        assert pre_no_tgt[5] == 1120

        # 当 J4 未大下折且 J5 已经接近目标（仅差 20 tick）时，不应因 curr[5] 远离 2048 误触发 pre-park
        curr_flat = {1: 2048, 2: 2048, 3: 2048, 4: 2200, 5: 1120, 6: 2200}
        assert _needs_pre_park(curr_flat, home) is False


def test_hardware_eeprom_limits_override_and_intersect() -> None:
    neutral = {sid: (1, 0.0) for sid in range(1, 6)}
    with _with_joint_calib(neutral):
        try:
            # 场景 1：J6 硬件 EEPROM 限位 [1528, 3015]，尊重完整物理行程不人为内缩（1450 裁剪至 1528，3500 裁剪至 3015）
            set_hardware_joint_limits({6: (1528, 3015), 5: (200, 1200)})
            assert clamp_joint_tick_to_limits(6, 1450) == 1528
            assert clamp_joint_tick_to_limits(6, 3500) == 3015
            assert clamp_joint_tick_to_limits(6, 2000) == 2000

            # 场景 2a：硬件 EEPROM [200, 1200] 与软件 URDF [341, 3755] 有交集 -> 取更安全交集 [341, 1200]
            assert clamp_joint_tick_to_limits(5, 2048) == 1200
            assert clamp_joint_tick_to_limits(5, 100) == 341
            assert clamp_joint_tick_to_limits(5, 800) == 800

            # 场景 2b：未标定导致装机硬件限位 [50, 300] 与软件 [341, 3755] 无交集 -> 以物理 EEPROM 为准防撞
            set_hardware_joint_limits({5: (50, 300)})
            assert clamp_joint_tick_to_limits(5, 2048) == 300
            assert clamp_joint_tick_to_limits(5, 10) == 50
            assert clamp_joint_tick_to_limits(5, 180) == 180

            # 忽略 (0, 4095) 出厂无限制哨兵
            set_hardware_joint_limits({5: (0, 4095)})
            assert clamp_joint_tick_to_limits(5, 2048) == 2048
        finally:
            clear_hardware_joint_limits()


def test_calibrated_j5_zero_used_instead_of_raw_2048() -> None:
    # 模拟某台机械臂 J5 装机偏置了 +90°（即 URDF 0° 对应舵机刻度约 1024）
    calib = {1: (1, 0.0), 2: (1, 0.0), 3: (1, 0.0), 4: (1, 0.0), 5: (1, 90.0)}
    with _with_joint_calib(calib):
        t5_zero = fk.joint_deg_to_tick(5, 0.0)
        assert abs(t5_zero - 1024) <= 1
