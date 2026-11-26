import pytest

from so101 import kinematics


def test_gripper_percentage_matches_physical_endpoints() -> None:
    assert kinematics.gripper_tick_to_pct(kinematics.GRIPPER_CLOSE) == 0.0
    assert kinematics.gripper_tick_to_pct(kinematics.GRIPPER_OPEN) == 100.0
    assert kinematics.gripper_tick_to_pct(1400) == 0.0
    assert kinematics.gripper_tick_to_pct(3000) == 100.0


@pytest.mark.parametrize(
    ("x_mm", "y_mm", "z_mm", "pitch_deg"),
    [
        (200.0, 0.0, 150.0, 90.0),
        (250.0, 60.0, 120.0, 60.0),
        (180.0, -80.0, 180.0, 45.0),
    ],
)
def test_ik_roundtrip_reaches_requested_position(x_mm: float, y_mm: float, z_mm: float, pitch_deg: float) -> None:
    seed = dict(kinematics.SAFE_HOME_TICKS)

    solution, error_mm, message = kinematics.solve_ik_flexible_pitch(
        x_mm, y_mm, z_mm, preferred_pitch_deg=pitch_deg, roll_deg=0.0, seed_ticks=seed
    )

    assert solution is not None, message
    assert error_mm <= 5.0
    pose = kinematics.fk_ticks({**seed, **solution})
    assert pose["x_mm"] == pytest.approx(x_mm, abs=3.0)
    assert pose["y_mm"] == pytest.approx(y_mm, abs=3.0)
    assert pose["z_mm"] == pytest.approx(z_mm, abs=3.0)
