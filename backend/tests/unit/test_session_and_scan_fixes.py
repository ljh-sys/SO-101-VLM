"""扫描位免重复移动、僵尸会话收敛与 Planner 思考预算调优单元测试。"""
from __future__ import annotations

import unittest
from contextlib import contextmanager
from typing import Any

from so101.agent.loop import _is_at_scan_pose
from so101.agent.planning.decomposer import plan_complex_task
from so101.repositories.agent_repo import AgentRepository


class _FakeCursor:
    def __init__(self, rowcount: int) -> None:
        self.rowcount = rowcount


class _FakeConn:
    def __init__(self, rowcount: int) -> None:
        self.rowcount = rowcount
        self.calls: list[tuple[str, tuple[Any, ...]]] = []

    def execute(self, sql: str, params: tuple[Any, ...] = ()) -> _FakeCursor:
        self.calls.append((sql, params))
        return _FakeCursor(self.rowcount)


class _FakeDB:
    def __init__(self, rowcount: int = 3) -> None:
        self.conn = _FakeConn(rowcount)

    @contextmanager
    def connection(self):
        yield self.conn


class TestSessionAndScanFixes(unittest.TestCase):
    def test_is_at_scan_pose_boundaries(self) -> None:
        scan = {1: 2048, 2: 1800, 3: 2200, 4: 1950, 5: 2050, 6: 1650}
        # J1~J5 在 14 tick 容差内，即使 J6 差异很大也判定已在扫描位
        self.assertTrue(
            _is_at_scan_pose(
                {1: 2062, 2: 1786, 3: 2210, 4: 1940, 5: 2064, 6: 3000},
                scan,
            )
        )
        # 任一 J1~J5 超出 14 tick 则返回 False
        self.assertFalse(
            _is_at_scan_pose(
                {1: 2063, 2: 1800, 3: 2200, 4: 1950, 5: 2050, 6: 1650},
                scan,
            )
        )
        # 缺少关键关节或空字典返回 False
        self.assertFalse(_is_at_scan_pose({1: 2048, 2: 1800, 3: 2200, 4: 1950}, scan))
        self.assertFalse(_is_at_scan_pose(None, scan))
        self.assertFalse(_is_at_scan_pose(scan, None))

    def test_recover_stale_running_sessions_sql_and_count(self) -> None:
        db = _FakeDB(rowcount=3)
        repo = AgentRepository(db)  # type: ignore[arg-type]
        recovered = repo.recover_stale_running_sessions()
        self.assertEqual(recovered, 3)
        self.assertEqual(len(db.conn.calls), 1)
        sql, params = db.conn.calls[0]
        self.assertIn("UPDATE agent_sessions", sql)
        self.assertIn("status = 'aborted'", sql)
        self.assertIn("WHERE s.status = 'running'", sql)
        self.assertIn("GREATEST(", sql)
        self.assertIn("agent_steps", sql)
        self.assertIn("ended_at", sql)
        self.assertEqual(len(params), 1)
        self.assertTrue(bool(params[0]))

    def test_planner_uses_tuned_thinking_budget(self) -> None:
        captured: list[dict[str, Any]] = []

        def _fake_caller(_cfg, _msgs, _tools, **kwargs):
            captured.append(kwargs)
            return {
                "tool_args": {
                    "feasible": True,
                    "subtasks": [
                        {"title": "抓红果", "instruction": "抓起红果放左盒", "goal_type": "pick_place"},
                        {"title": "抓青果", "instruction": "抓起青果放右盒", "goal_type": "pick_place"},
                    ],
                },
                "latency_ms": 120,
            }

        plan_complex_task(
            instruction="把红果放左盒，把青果放右盒",
            scan_image_b64="ZmFrZQ==",
            cfg={"model": "test"},
            llm_caller=_fake_caller,
        )
        plan_complex_task(
            instruction="按成熟度分类桌面的水果放到对应盒子",
            scan_image_b64="ZmFrZQ==",
            cfg={"model": "test"},
            llm_caller=_fake_caller,
        )
        self.assertEqual(len(captured), 2)
        self.assertEqual(captured[0]["thinking_budget"], 384)
        self.assertEqual(captured[0]["max_tokens"], 2560)
        self.assertEqual(captured[1]["thinking_budget"], 512)
        self.assertEqual(captured[1]["max_tokens"], 2560)


if __name__ == "__main__":
    unittest.main()
