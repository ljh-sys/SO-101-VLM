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


def test_eeprom_auto_align_estimates_lgg123_and_ljh123_offsets() -> None:
    # lgg123 实机硬件限位：J3 中点相对 2048 偏 -10.0°、J4 偏 +4.6°
    lgg_limits = {1: (705, 3421), 2: (891, 3256), 3: (831, 3038), 4: (928, 3273), 6: (1426, 2928)}
    est_lgg = fk.estimate_joint_offsets_from_eeprom_limits(lgg_limits, None)
    assert est_lgg["available"] is True
    assert est_lgg["needs_align"] is True
    rec = est_lgg["recommended_offsets"]
    assert abs(rec["2"] - (-6.7)) <= 0.2
    assert abs(rec["3"] - 13.2) <= 0.2
    assert abs(rec["4"] - (-10.6)) <= 0.2
    assert "1" not in rec and "5" not in rec

    # 对齐后再次检测应不再提示需对齐
    aligned_joints = {
        "1": {"sign": 1, "offset_deg": 0.0},
        "2": {"sign": 1, "offset_deg": rec["2"]},
        "3": {"sign": 1, "offset_deg": rec["3"]},
        "4": {"sign": 1, "offset_deg": rec["4"]},
        "5": {"sign": 1, "offset_deg": 0.0},
    }
    est_after = fk.estimate_joint_offsets_from_eeprom_limits(lgg_limits, aligned_joints)
    assert est_after["available"] is True
    assert est_after["needs_align"] is False
    assert est_after["max_delta_deg"] == 0.0

    # ljh123 实机硬件限位（零位接近标准）不应误报 needs_align
    ljh_limits = {1: (823, 3541), 2: (804, 3182), 3: (980, 3189), 4: (818, 3153), 6: (1128, 2638)}
    est_ljh = fk.estimate_joint_offsets_from_eeprom_limits(ljh_limits, None)
    assert est_ljh["available"] is True
    assert est_ljh["needs_align"] is False
    assert est_ljh["max_delta_deg"] < 3.0


def test_eeprom_auto_align_respects_sign_and_rejects_invalid_limits() -> None:
    # 反向舵机（sign = -1）符号换算正确
    limits = {2: (891, 3256), 3: (831, 3038), 4: (928, 3273)}
    rev_joints = {"3": {"sign": -1, "offset_deg": 0.0}}
    est_rev = fk.estimate_joint_offsets_from_eeprom_limits(limits, rev_joints)
    assert est_rev["available"] is True
    # mid=1934.5 => (mid-2048)*deg = -10.0°, sign=-1 => actual_mid=+10.0°, nominal=+3.2° => offset=-6.8°
    assert abs(est_rev["recommended_offsets"]["3"] - (-6.8)) <= 0.2

    # 出厂无限制哨兵 (0, 4095) 与异常窄跨度均拒绝
    assert fk.estimate_joint_offsets_from_eeprom_limits({2: (0, 4095), 3: (831, 3038), 4: (928, 3273)})["available"] is False
    assert fk.estimate_joint_offsets_from_eeprom_limits({2: (1500, 2200), 3: (831, 3038), 4: (928, 3273)})["available"] is False
    assert fk.estimate_joint_offsets_from_eeprom_limits({})["available"] is False
