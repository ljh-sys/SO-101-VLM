from so101.agent.verifier import verify_done


def _check(**overrides: object):
    base = {
        "success": True,
        "instruction": "抓取网球",
        "blocked": False,
        "aborted": False,
        "close_commanded": True,
        "last_holding": True,
        "ever_held": True,
        "z_mm": 100.0,
        "grasp_z": 12.0,
    }
    base.update(overrides)
    return verify_done(**base)  # type: ignore[arg-type]


def test_done_rejects_empty_close() -> None:
    check = _check(last_holding=False, ever_held=False)

    assert not check.ok
    assert "holding=false" in check.reason


def test_done_rejects_pick_without_ever_held() -> None:
    check = _check(close_commanded=False, last_holding=False, ever_held=False)

    assert not check.ok
    assert "全程未检测到夹持物体" in check.reason


def test_done_rejects_holding_below_lift_clearance() -> None:
    check = _check(z_mm=20.0, grasp_z=12.0)

    assert not check.ok
    assert "安全净空" in check.reason


def test_done_rejects_blocked_motion() -> None:
    check = _check(blocked=True)

    assert not check.ok
    assert "blocked=true" in check.reason


def test_done_allows_failure_claim() -> None:
    check = _check(success=False)

    assert check.ok


def test_done_allows_verified_pick() -> None:
    check = _check()

    assert check.ok
    assert check.evidence["ever_held"] is True
