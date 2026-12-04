"""测试初始位姿默认不自动创建、支持删除、以及缺失时安全归位提示示教。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import pytest
from fastapi import HTTPException

from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.domain.agent import AgentRunSpec
from so101.repositories.teach_repo import HOME_ID, HOME_NAME
from so101.services.agent_service import AgentService
from so101.services.teach_service import TeachService


class _InMemoryTeachRepo:
    def __init__(self) -> None:
        self.rows: dict[str, dict[str, Any]] = {}

    def list_actions(self) -> list[dict[str, Any]]:
        return list(self.rows.values())

    def get_action(self, action_id: str) -> dict[str, Any] | None:
        return self.rows.get(action_id)

    def get_home_action(self) -> dict[str, Any] | None:
        if HOME_ID in self.rows:
            return self.rows[HOME_ID]
        for row in self.rows.values():
            if row["name"] == HOME_NAME:
                return row
        return None

    def create_action(
        self, name: str, positions: dict[str, int], *, is_home: bool = False
    ) -> dict[str, Any]:
        clean = name.strip()
        save_home = is_home or (clean == HOME_NAME and HOME_ID not in self.rows)
        aid = HOME_ID if save_home else f"act_{len(self.rows) + 1}"
        row = {
            "id": aid,
            "name": clean,
            "locked": False,
            "is_home": aid == HOME_ID,
            "duration_ms": 1200,
            "positions": dict(positions),
        }
        self.rows[aid] = row
        return row

    def delete_action(self, action_id: str) -> None:
        self.rows.pop(action_id, None)


@dataclass
class _FakeReading:
    position: int
    error: str | None = None


class _FakeBus:
    def read_status(self, sid: int) -> _FakeReading:
        return _FakeReading(position=2000 + sid * 10)


def test_default_no_home_and_home_deletable() -> None:
    repo = _InMemoryTeachRepo()
    svc = TeachService(
        repo=repo,  # type: ignore[arg-type]
        get_bus=lambda: _FakeBus(),  # type: ignore[return-value]
        get_ids=lambda: [1, 2, 3, 4, 5, 6],
        is_teach_mode=lambda: False,
    )

    # 默认列表为空，不会自动创建初始位姿
    assert svc.list_actions() == {"actions": []}

    # 记录普通动作不会隐式生成初始位姿
    normal = svc.add_action("抓取预备位")
    assert normal["id"] != HOME_ID
    assert repo.get_home_action() is None

    # 显式设为初始位姿
    home = svc.add_action("安全初始位", is_home=True)
    assert home["id"] == HOME_ID
    assert home["is_home"] is True
    assert home["locked"] is False

    # 即使历史库中 home 曾标记 locked=True，依然允许删除
    repo.rows[HOME_ID]["locked"] = True
    res = svc.delete_action(HOME_ID)
    assert res == {"ok": True}
    assert repo.get_home_action() is None

    # 直接以「初始位姿」命名也会保存为 home
    home2 = svc.add_action(HOME_NAME)
    assert home2["id"] == HOME_ID
    assert svc.delete_action(HOME_ID) == {"ok": True}


def test_reset_arm_prompts_teach_when_home_missing() -> None:
    repo = _InMemoryTeachRepo()
    svc = AgentService(
        get_bus=lambda: _FakeBus(),  # type: ignore[return-value]
        get_ids=lambda: [1, 2, 3, 4, 5, 6],
        get_servos=lambda: {str(i): {"position": 2048} for i in range(1, 7)},
        teach_repo=repo,  # type: ignore[arg-type]
    )

    assert svc._home_ticks() is None
    with pytest.raises(HTTPException) as exc_info:
        svc.reset_arm()
    assert exc_info.value.status_code == 409
    assert "初始位姿" in str(exc_info.value.detail)
    assert "示教" in str(exc_info.value.detail)


def test_dispatch_go_home_prompts_when_home_missing() -> None:
    init_ticks = {i: 2048 for i in range(1, 7)}
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="安全归位", dry_run=True),
        bus=None,
        dry_arm=None,
        init_ticks=init_ticks,
        handeye_calib=None,
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=None,
        cruise_z=120.0,
        grasp_z=30.0,
        get_home_ticks=lambda: None,
    )
    res, elapsed, _, _, _ = dispatch_tool_call(ctx, "go_home", {}, init_ticks)
    assert res["ok"] is False
    assert res["at_home"] is False
    assert elapsed == 0.0
    assert "初始位姿" in res["error"]
    assert "示教" in res["error"]
