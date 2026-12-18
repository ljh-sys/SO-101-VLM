"""LeRobot v2.1 数采引擎单元测试：状态/动作换算、四层成功门禁、Parquet/MP4 落盘、删除重排、校验与导出。"""
from __future__ import annotations

import json
import tarfile
import time
from pathlib import Path

import pyarrow.parquet as pq

from so101.dataset.recorder import EpisodeRecorderHook, _make_dry_run_jpeg, audit_agent_episode
from so101.dataset.schema import (
    CAMERA_KEY,
    LEROBOT_CODEBASE_VERSION,
    RAW_VIDEO_KEY,
    RecordedFrame,
    compute_actions,
    state_vec_to_ticks,
    ticks_to_state_vec,
)
from so101.dataset.store import DatasetStore


def _make_sample_frames(n: int = 36, *, base_deg: float = 0.0) -> list[RecordedFrame]:
    frames: list[RecordedFrame] = []
    for i in range(n):
        j1 = base_deg + i * 0.5
        # 前半程张爪 90%，后半程夹住物体停在 30% 但夹爪下发闭合目标 12%（模拟真实压紧过冲）
        g_cur = 90.0 if i < n // 2 else 30.0
        g_goal = 90.0 if i < n // 2 else 12.0
        frames.append(
            RecordedFrame(
                timestamp_s=i / 30.0,
                state=[j1, -15.0, 25.0, 40.0, 0.0, g_cur],
                gripper_goal_pct=g_goal,
                jpeg_bytes=_make_dry_run_jpeg(i),
            )
        )
    return frames


def test_state_ticks_roundtrip_and_gripper_squeeze_action() -> None:
    ticks = {1: 2048, 2: 1850, 3: 2300, 4: 2600, 5: 2048, 6: 2200}
    vec = ticks_to_state_vec(ticks)
    assert len(vec) == 6
    back = state_vec_to_ticks(vec)
    for sid in range(1, 7):
        assert abs(back[sid] - ticks[sid]) <= 2, f"sid={sid}: {back[sid]} vs {ticks[sid]}"

    states = [
        [0.0, 10.0, 20.0, 30.0, 0.0, 80.0],
        [1.5, 11.0, 21.0, 31.0, 0.0, 35.0],
        [3.0, 12.0, 22.0, 32.0, 0.0, 35.0],
    ]
    g_goals: list[float | None] = [80.0, 10.0, 10.0]
    actions = compute_actions(states, g_goals)
    assert len(actions) == 3
    # J1..J5 使用下一步平滑状态
    assert actions[0][:5] == [1.5, 11.0, 21.0, 31.0, 0.0]
    assert actions[1][:5] == [3.0, 12.0, 22.0, 32.0, 0.0]
    # J6 夹紧持物阶段保留更低闭合指令（10% < 实测 35%）
    assert actions[1][5] == 10.0
    assert actions[2][5] == 10.0


def test_audit_gate_rejects_failed_and_incomplete_episodes() -> None:
    frames = _make_sample_frames(40)

    # 1. 非 success 一律拒绝
    for bad_status in ("failed", "aborted", "error"):
        r = audit_agent_episode(final_status=bad_status, frames=frames)
        assert not r.accepted

    # 2. 帧数不足拒绝
    r_short = audit_agent_episode(final_status="success", frames=frames[:10])
    assert not r_short.accepted

    # 3. 成功的通用轨迹直接通过，不再按步数或轨迹长度过滤
    r_ok = audit_agent_episode(final_status="success", frames=frames)
    assert r_ok.accepted

    r_long = audit_agent_episode(final_status="success", frames=_make_sample_frames(2000))
    assert r_long.accepted


def test_lerobot_v21_store_commit_delete_reindex_validate_and_export(tmp_path: Path) -> None:
    store = DatasetStore(root=tmp_path)
    ds = store.create_dataset(
        name="网球抓取测试",
        task="把桌上的小球拿起来",
        slug="tennis_pick_test",
        target_episodes=20,
    )
    assert ds["slug"] == "tennis_pick_test"
    assert ds["total_episodes"] == 0

    raw0 = [f.jpeg_bytes for f in _make_sample_frames(60, base_deg=0.0)]
    raw1 = [f.jpeg_bytes for f in _make_sample_frames(75, base_deg=10.0)]
    ep0 = store.commit_episode("tennis_pick_test", _make_sample_frames(30, base_deg=0.0), raw_jpegs=raw0, session_id="s0", steps=3)
    ep1 = store.commit_episode("tennis_pick_test", _make_sample_frames(36, base_deg=10.0), raw_jpegs=raw1, session_id="s1", steps=4)
    assert ep0["episode_index"] == 0
    assert ep1["episode_index"] == 1
    assert ep0["duration_s"] == 1.0 and ep0["raw_duration_s"] == 2.0
    assert ep1["duration_s"] == 1.2 and ep1["raw_duration_s"] == 2.5
    assert store.episode_raw_video_path("tennis_pick_test", 0).is_file()
    assert store.episode_raw_video_path("tennis_pick_test", 1).is_file()

    # 校验标准 LeRobot v2.1 文件树与元数据
    ds_dir = store.dataset_dir("tennis_pick_test")
    info = json.loads((ds_dir / "meta" / "info.json").read_text(encoding="utf-8"))
    assert info["codebase_version"] == LEROBOT_CODEBASE_VERSION
    assert info["total_episodes"] == 2
    assert info["total_frames"] == 66
    assert CAMERA_KEY in info["features"]
    assert RAW_VIDEO_KEY not in info["features"]
    assert (ds_dir / "calibration_snapshot.json").is_file()
    assert (ds_dir / "README.md").is_file()

    v_before = store.validate_dataset("tennis_pick_test")
    assert v_before["ok"] is True
    assert v_before["checked_episodes"] == 2
    assert v_before["checked_frames"] == 66

    # 删除第 0 条，确认原第 1 条无缝重排为第 0 条且全局 index 从 0 开始连续
    after_del = store.delete_episode("tennis_pick_test", 0)
    assert after_del["total_episodes"] == 1
    assert after_del["total_frames"] == 36
    assert after_del["total_raw_duration_s"] == 2.5
    assert after_del["episodes"][0]["raw_duration_s"] == 2.5
    assert store.episode_raw_video_path("tennis_pick_test", 0).is_file()
    assert not store.episode_raw_video_path("tennis_pick_test", 1).exists()
    t_proc = store.get_episode_video_target("tennis_pick_test", 0, track="processed")
    t_raw = store.get_episode_video_target("tennis_pick_test", 0, track="raw")
    assert t_proc["path"] != t_raw["path"]
    tbl0 = pq.read_table(store.episode_parquet_path("tennis_pick_test", 0))
    assert tbl0.num_rows == 36
    assert tbl0.column("episode_index").to_pylist() == [0] * 36
    assert tbl0.column("index").to_pylist() == list(range(36))

    v_after = store.validate_dataset("tennis_pick_test")
    assert v_after["ok"] is True
    assert v_after["checked_episodes"] == 1
    assert v_after["checked_frames"] == 36

    # 校验导出 .tar.gz 压缩包结构完整
    tar_path = store.build_export_tar_gz("tennis_pick_test")
    assert tar_path.is_file()
    with tarfile.open(tar_path, "r:gz") as tf:
        names = tf.getnames()
    assert any(n.endswith("meta/info.json") for n in names)
    assert any(n.endswith("data/chunk-000/episode_000000.parquet") for n in names)
    assert any(n.endswith(f"videos/chunk-000/{CAMERA_KEY}/episode_000000.mp4") for n in names)
    # 导出数据包只打包处理后的短训练视频，不得包含原始视频
    assert not any(f"/{RAW_VIDEO_KEY}/" in f"/{n}" for n in names)


def test_motion_gated_recorder_skips_vlm_pauses_and_discards_failures(tmp_path: Path) -> None:
    store = DatasetStore(root=tmp_path)
    store.create_dataset(name="门控验证", task="抓取方块", slug="gate_test")

    # 1. 成功会话：VLM 空等期不录帧，仅物理动作窗口录帧并成功入库
    hook = EpisodeRecorderHook(
        slug="gate_test",
        session_id="ok1",
        fps=30,
        dry_run=True,
        store=store,
    )
    hook.start()
    time.sleep(0.12)  # VLM 首轮思考等待：应保持 0 帧
    assert hook.frame_count() == 0

    hook.on_tool_start("hover_pixel")
    hook.on_tool_end("hover_pixel", move_s=0.6)
    hook.on_tool_start("descend_and_pick")
    hook.on_tool_end("descend_and_pick", move_s=0.8)
    hook.on_tool_start("done")  # done 不是物理运动工具，不应打开门控
    hook.on_tool_end("done", move_s=0.0)

    res_ok = hook.finish(
        final_status="success",
        final_summary="成功抓起",
        steps=[
            {"step": 1, "tool": "hover_pixel", "failure_tag": "", "blocked": False, "result": {}},
            {"step": 2, "tool": "descend_and_pick", "failure_tag": "", "blocked": False, "result": {"holding": True}},
            {"step": 3, "tool": "done", "failure_tag": "", "blocked": False, "result": {"verify_ok": True}},
        ],
    )
    assert res_ok["outcome"] == "committed"
    ds_gate = store.get_dataset("gate_test")
    assert ds_gate["total_episodes"] == 1
    assert ds_gate["episodes"][0]["raw_duration_s"] > ds_gate["episodes"][0]["duration_s"]

    # 2. 失败会话：即使录到了帧，也必须自动丢弃不污染数据集
    hook_fail = EpisodeRecorderHook(
        slug="gate_test",
        session_id="fail1",
        fps=30,
        dry_run=True,
        store=store,
    )
    hook_fail.start()
    hook_fail.on_tool_start("hover_pixel")
    hook_fail.on_tool_end("hover_pixel", move_s=1.0)
    res_fail = hook_fail.finish(
        final_status="failed",
        final_summary="未抓到",
        steps=[{"step": 1, "tool": "hover_pixel", "failure_tag": "", "blocked": False, "result": {}}],
    )
    assert res_fail["outcome"] == "discarded"
    assert store.get_dataset("gate_test")["total_episodes"] == 1


def test_dataset_single_scene_tag_create_update_and_validation(tmp_path: Path) -> None:
    store = DatasetStore(root=tmp_path)
    ds = store.create_dataset(
        name="工业分拣",
        task="把零件放进料盒",
        scene_tag="工业",
        slug="industrial_sort",
    )
    assert ds["scene_tag"] == "工业"
    readme = (store.dataset_dir("industrial_sort") / "README.md").read_text(encoding="utf-8")
    assert "- **Scene**: `工业`" in readme

    # 切换单选场景标签
    updated = store.update_dataset("industrial_sort", scene_tag="家庭服务")
    assert updated["scene_tag"] == "家庭服务"
    readme2 = (store.dataset_dir("industrial_sort") / "README.md").read_text(encoding="utf-8")
    assert "- **Scene**: `家庭服务`" in readme2
    assert "- **Scene**: `工业`" not in readme2

    # 列表摘要同步返回 scene_tag
    listed = store.list_datasets()
    assert listed[0]["scene_tag"] == "家庭服务"

    # 允许清空标签
    cleared = store.update_dataset("industrial_sort", scene_tag="")
    assert cleared["scene_tag"] == ""
    readme3 = (store.dataset_dir("industrial_sort") / "README.md").read_text(encoding="utf-8")
    assert "- **Scene**:" not in readme3

    # 拒绝非法或多选拼接标签
    for bad in ("医疗", "工业,农业", "工业 农业"):
        try:
            store.update_dataset("industrial_sort", scene_tag=bad)
            raise AssertionError(f"应拒绝非法标签: {bad}")
        except ValueError:
            pass
