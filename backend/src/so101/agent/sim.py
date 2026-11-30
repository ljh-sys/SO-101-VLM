"""Dry-Run 虚拟机械臂：纯 Python 轻量运动学模拟（供离线试跑与单元测试使用）。"""
from __future__ import annotations

import time
from typing import Any

from so101 import kinematics


class DryRunArm:
    def __init__(self, initial_ticks: dict[int, int] | None = None) -> None:
        self.ticks = dict(initial_ticks or kinematics.SAFE_HOME_TICKS)
        self.holding_sim = False

    def snapshot_ticks(self) -> dict[int, int]:
        return dict(self.ticks)

    def move_to_ticks(self, target_ticks: dict[int, int]) -> kinematics.MotionResult:
        time.sleep(0.15)
        for sid in range(1, 7):
            if sid in target_ticks:
                self.ticks[sid] = int(target_ticks[sid])
        return kinematics.MotionResult(
            achieved_ticks=dict(self.ticks),
            achieved_pose=kinematics.fk_ticks(self.ticks),
            elapsed_s=0.15,
            blocked=False,
            aborted=False,
        )

    def gripper(self, open_gripper: bool) -> dict[str, Any]:
        time.sleep(0.1)
        pose = kinematics.fk_ticks(self.ticks)
        if open_gripper:
            self.ticks[6] = kinematics.GRIPPER_OPEN
            self.holding_sim = False
            return {
                "open": True,
                "gripper_tick": kinematics.GRIPPER_OPEN,
                "gripper_pct": 100.0,
                "holding": False,
                "load": 0,
                "elapsed_s": 0.1,
            }
        near_table = -10.0 <= pose["z_mm"] <= 35.0
        if near_table:
            sim_tick = 2160
            self.holding_sim = True
        else:
            sim_tick = kinematics.GRIPPER_CLOSE
            self.holding_sim = False
        self.ticks[6] = sim_tick
        return {
            "open": False,
            "gripper_tick": sim_tick,
            "gripper_pct": kinematics.gripper_tick_to_pct(sim_tick),
            "holding": self.holding_sim,
            "load": 180 if self.holding_sim else 20,
            "elapsed_s": 0.1,
        }
