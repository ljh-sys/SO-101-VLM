"""Dry-Run 虚拟机械臂：优先接入 MuJoCo 真实物理仿真，不可用时回退轻量运动学模拟。"""
from __future__ import annotations

import logging
import time
from typing import Any

from so101 import kinematics
from so101.hardware.mujoco_sim import mujoco_sim

logger = logging.getLogger(__name__)


class DryRunArm:
    def __init__(self, initial_ticks: dict[int, int] | None = None) -> None:
        self._use_mujoco = False
        if mujoco_sim.available:
            try:
                mujoco_sim.ensure_started()
                self._use_mujoco = True
                if initial_ticks:
                    mujoco_sim.set_target_ticks(initial_ticks)
                self.ticks = mujoco_sim.snapshot_ticks()
                self.holding_sim = False
                return
            except Exception as exc:
                logger.warning("MuJoCo 物理后端启动失败，回退轻量模拟: %s", exc)
        self.ticks = dict(initial_ticks or kinematics.SAFE_HOME_TICKS)
        self.holding_sim = False

    def snapshot_ticks(self) -> dict[int, int]:
        if self._use_mujoco:
            self.ticks = mujoco_sim.snapshot_ticks()
        return dict(self.ticks)

    def move_to_ticks(self, target_ticks: dict[int, int]) -> kinematics.MotionResult:
        t0 = time.monotonic()
        if self._use_mujoco:
            achieved = mujoco_sim.move_to_ticks_blocking(target_ticks, duration_s=0.55)
            self.ticks = achieved
            return kinematics.MotionResult(
                achieved_ticks=dict(achieved),
                achieved_pose=kinematics.fk_ticks(achieved),
                elapsed_s=round(time.monotonic() - t0, 3),
                blocked=False,
                aborted=False,
            )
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
        t0 = time.monotonic()
        if self._use_mujoco:
            target_g = kinematics.GRIPPER_OPEN if open_gripper else kinematics.GRIPPER_CLOSE
            achieved = mujoco_sim.move_to_ticks_blocking({6: target_g}, duration_s=0.45)
            self.ticks = achieved
            g_tick = achieved[6]
            holding = (not open_gripper) and (
                kinematics.GRIPPER_HOLD_MIN <= g_tick <= kinematics.GRIPPER_HOLD_MAX
            )
            self.holding_sim = holding
            return {
                "open": open_gripper,
                "gripper_tick": g_tick,
                "gripper_pct": kinematics.gripper_tick_to_pct(g_tick),
                "holding": holding,
                "load": 180 if holding else 20,
                "elapsed_s": round(time.monotonic() - t0, 3),
            }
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
