from so101.hardware.servo_bus import HEADER, build_frame


def test_build_frame_uses_sync_write_layout() -> None:
    frame = build_frame(6, 0x83, b"\x01\x02")

    assert frame[:2] == HEADER
    assert frame[2] == 6
    assert frame[3] == 4
    assert frame[4] == 0x83
    assert frame[5:7] == b"\x01\x02"
    assert (sum(frame[2:-1]) + frame[-1]) & 0xFF == 0xFF
