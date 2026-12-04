"""已录 LeRobot Episode 真机开环回放验收（验证同步精度、标定单位与夹紧力）。"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable

from so101.dataset.schema import DEFAULT_FPS, state_vec_to_ticks
from so101.dataset.store import DatasetStore, dataset_store
from so101.hardware.servo_bus import ServoBus, ServoError
from so101.motion.presets import safe_move_to_preset
from so101.motion.trajectory import clamp_joint_tick_to_limits

logger = logging.getLogger(__name__)


def replay_episode_open_loop(
    slug: str,
    episode_index: int,
    *,
    bus: ServoBus,
    current_ticks: dict[int, int],
    abort_fn: Callable[[], bool] | None = None,
    store: DatasetStore | None = None,
) -> dict[str, Any]:
    """在真机上以数据集记录的 FPS 开环回放指定 Episode 的 `action` 序列。

    步骤：
    1. 安全平滑移动至 Episode 首帧 `observation.state[0]`；
    2. 按 30Hz 节拍依次将 `action[t]` 反算为 6 轴舵机刻度并下发 `sync_set_goals`；
    3. 全程支持急停信号 33ms 内中断并原地锁停。
    """
    ds = store or dataset_store
    traj = ds.read_episode_trajectory(slug, episode_index)
    states: list[list[float]] = traj["states"]
    actions: list[list[float]] = traj["actions"]
    fps = max(10, min(60, int(traj.get("fps") or DEFAULT_FPS)))
    if not states or not actions:
        raise ValueError("该 Episode 无可回放轨迹")

    # 1. 安全移到起始位姿（state[0]）
    start_ticks = state_vec_to_ticks(states[0])
    _, mr_start = safe_move_to_preset(bus, current_ticks, start_ticks, abort_fn=abort_fn)
    if mr_start.aborted:
        return {"ok": False, "aborted": True, "frames_played": 0, "total_frames": len(actions), "message": "回放准备阶段已急停中断"}

    # 2. 放宽硬件单轴速度上限，确保 30Hz 流式位置跟踪顺滑无滞后
    try:
        lock_map = {sid: int(start_ticks[sid]) for sid in range(1, 7) if sid in start_ticks}
        if lock_map:
            bus.sync_set_goals(lock_map)
        bus.sync_set_torque([1, 2, 3, 4, 5, 6], True)
        if hasattr(bus, "sync_set_acceleration"):
            bus.sync_set_acceleration([1, 2, 3, 4, 5], 50)
        if hasattr(bus, "sync_set_goal_speeds"):
            bus.sync_set_goal_speeds({sid: 1800 for sid in range(1, 7)})
    except ServoError:
        pass

    period = 1.0 / float(fps)
    t0 = time.monotonic()
    played = 0
    aborted = False
    for idx, act_vec in enumerate(actions):
        if abort_fn is not None and abort_fn():
            aborted = True
            break
        raw_ticks = state_vec_to_ticks(act_vec)
        safe_ticks = {sid: clamp_joint_tick_to_limits(sid, raw_ticks[sid]) for sid in range(1, 7)}
        try:
            bus.sync_set_goals(safe_ticks)
        except ServoError as exc:
            logger.warning("开环回放第 %d 帧下发失败: %s", idx, exc)
            return {
                "ok": False,
                "aborted": False,
                "frames_played": played,
                "total_frames": len(actions),
                "message": f"第 {idx} 帧舵机下发失败: {exc}",
            }
        played += 1
        target_t = t0 + (idx + 1) * period
        rem = target_t - time.monotonic()
        if rem > 0:
            time.sleep(rem)

    elapsed = round(time.monotonic() - t0, 2)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "frames_played": played,
        "total_frames": len(actions),
        "elapsed_s": elapsed,
        "message": (
            f"开环回放已急停中断（已播放 {played}/{len(actions)} 帧）"
            if aborted
            else f"开环回放完成（{played} 帧 / {elapsed}s）"
        ),
    }
