"""P1 感知稳定、抓取精度与平滑运动单元测试。"""
from __future__ import annotations

import io
from types import SimpleNamespace
from unittest.mock import MagicMock

from PIL import Image

from so101 import kinematics
from so101.domain.vision import (
    check_handeye_reprojection,
    compress_vlm_image,
    draw_vlm_coordinate_grid,
)
from so101.hardware.camera_hub import apply_v4l2_locks, default_camera_lock_config, probe_v4l2_controls
from so101.motion.calibrated_pick import (
    _move_cartesian_linear,
    execute_hover_xy,
    preflight_cartesian_waypoints,
)
from so101.motion.trajectory import clamp_joint_tick_to_limits, execute_safe_trajectory


def test_handeye_reprojection_self_check_pass_and_fail():
    # 恒等线性映射：u->x, v->y 零误差应通过
    good_calib = {
        "calibrated": True,
        "homography": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        "points": {
            "P1": {"u": 200.0, "v": 100.0, "x_mm": 200.0, "y_mm": 100.0},
            "P2": {"u": 250.0, "v": 100.0, "x_mm": 250.5, "y_mm": 100.2},
            "P3": {"u": 200.0, "v": -50.0, "x_mm": 199.4, "y_mm": -50.1},
            "P4": {"u": 250.0, "v": -50.0, "x_mm": 250.0, "y_mm": -49.5},
        },
    }
    res_ok = check_handeye_reprojection(good_calib)
    assert res_ok["ok"] is True and res_ok["checked"] is True
    assert res_ok["max_error_mm"] < 2.0

    # 偏移 25mm 的损坏标定应判定失败并给出降级提示
    bad_calib = {
        "calibrated": True,
        "homography": [[1.0, 0.0, 25.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        "points": good_calib["points"],
    }
    res_bad = check_handeye_reprojection(bad_calib)
    assert res_bad["ok"] is False and res_bad["checked"] is True
    assert res_bad["max_error_mm"] >= 24.0
    assert "move_relative" in res_bad["warning"]


def test_vlm_image_resize_and_compression():
    # 构造 1280x960 大图（短边 960 > 640）
    im = Image.new("RGB", (1280, 960), (120, 150, 180))
    raw_buf = io.BytesIO()
    im.save(raw_buf, format="JPEG", quality=95)
    raw_bytes = raw_buf.getvalue()

    comp = compress_vlm_image(raw_bytes, max_short_side=640, jpeg_quality=80)
    with Image.open(io.BytesIO(comp)) as out_im:
        assert min(out_im.size) == 640
        assert out_im.size == (853, 640)

    gridded = draw_vlm_coordinate_grid(raw_bytes, show_horizontal_guide=True, max_short_side=512, jpeg_quality=80)
    with Image.open(io.BytesIO(gridded)) as grid_im:
        assert min(grid_im.size) == 512


def test_v4l2_lock_disabled_and_nonexistent_device_graceful():
    cfg = default_camera_lock_config()
    assert cfg["enabled"] is False
    res_off = apply_v4l2_locks("/dev/video99", cfg)
    assert res_off["enabled"] is False and res_off["applied"] == {}

    assert probe_v4l2_controls("/dev/video99") == {}
    res_missing = apply_v4l2_locks("/dev/video99", {**cfg, "enabled": True})
    assert res_missing["enabled"] is True and res_missing["applied"] == {}


def test_endpoint_preflight_blocks_unreachable_before_moving():
    ok, msg, sols = preflight_cartesian_waypoints(
        [
            ("悬停", 210.0, 20.0, 100.0, 90.0, -90.0),
            ("抓取", 210.0, 20.0, 22.0, 90.0, -90.0),
        ]
    )
    assert ok is True and len(sols) == 2

    bad_ok, bad_msg, _ = preflight_cartesian_waypoints(
        [
            ("悬停", 210.0, 20.0, 100.0, 90.0, -90.0),
            ("越界", 450.0, 0.0, 50.0, 90.0, -90.0),
        ]
    )
    assert bad_ok is False and "越界" in bad_msg

    # 验证 execute_hover_xy 预检失败时不向总线发任何指令
    bus = MagicMock()
    curr = dict(kinematics.SAFE_HOME_TICKS)
    res = execute_hover_xy(bus, curr, target_x_mm=320.0, target_y_mm=235.0, surface_z_mm=0.0, hover_clearance_mm=150.0)
    assert res["ok"] is False and res.get("unreachable") is True
    bus.sync_set_goals.assert_not_called()


def test_cartesian_linear_vertical_descent_streams_blended_waypoints(monkeypatch):
    sol_start, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 20.0, 105.0, 90.0, -90.0)
    assert sol_start is not None
    start_ticks = {**sol_start, 6: kinematics.gripper_open_tick()}

    captured_wps: list[dict[int, int]] = []

    def fake_path(bus, start, waypoints, **kw):
        captured_wps.extend(waypoints)
        return SimpleNamespace(
            achieved_ticks=dict(waypoints[-1]),
            achieved_pose=kinematics.fk_ticks(waypoints[-1]),
            elapsed_s=0.6,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.calibrated_pick.motion.execute_cartesian_path", fake_path)
    _, _, aborted, blocked, _ = _move_cartesian_linear(
        MagicMock(),
        start_ticks,
        tx=210.0,
        ty=20.0,
        tz=21.0,
        pitch_deg=90.0,
        roll_deg=-90.0,
        keep_grip=False,
        abort=lambda: False,
        step_mm=24.0,
    )
    assert not aborted and not blocked
    # 一次性把 4 个直线路点交给单次连续融合执行器（不再分 4 次启停顿挫）
    assert len(captured_wps) == 4
    for wp in captured_wps:
        fk = kinematics.fk_ticks(wp)
        assert abs(fk["x_mm"] - 210.0) <= 1.0 and abs(fk["y_mm"] - 20.0) <= 1.0
    assert abs(kinematics.fk_ticks(captured_wps[-1])["z_mm"] - 21.0) <= 1.0


def test_joint_limit_clamp_and_hardware_smooth_profile():
    # 1. 关节限位双重裁剪：超过 J4 上限 102° 应被裁剪回 102° 对应刻度内
    j4_hi = kinematics.joint_deg_to_tick(4, 102.0)
    j4_lo = kinematics.joint_deg_to_tick(4, -102.0)
    hi_b, lo_b = max(j4_hi, j4_lo), min(j4_hi, j4_lo)
    assert clamp_joint_tick_to_limits(4, 4095) <= hi_b
    assert clamp_joint_tick_to_limits(4, 0) >= lo_b

    # 2. 硬件平滑加减速 + 多轴同步速度 + 连续目标牵引（不再做软件微步顿挫）
    accel_calls: list[int] = []
    speed_calls: list[dict[int, int]] = []
    pos = {sid: 2048 for sid in range(1, 7)}

    class SimBus:
        def __init__(self):
            self.goal = dict(pos)

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            accel_calls.append(accel)

        def sync_set_goal_speeds(self, speeds):
            speed_calls.append(dict(speeds))

        def read_status(self, sid):
            # 模拟真实舵机内部控制器持续向已写入的 Goal_Position 平滑移动
            diff = self.goal[sid] - pos[sid]
            pos[sid] += max(-90, min(90, diff))
            return SimpleNamespace(position=pos[sid], load=40)

        def sync_set_goals(self, goals):
            self.goal.update(goals)

    target = {**pos, 1: 2448, 2: 2248}  # J1 行程 400，J2 行程 200（应按 2:1 分配同步速度）
    mr = execute_safe_trajectory(
        SimBus(),
        pos,
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
        max_speed_rad_s=1.05,
    )
    assert not mr.aborted and not mr.blocked
    assert abs(mr.achieved_ticks[1] - 2448) <= 9
    assert accel_calls and accel_calls[0] == 24
    assert speed_calls and speed_calls[0][1] > speed_calls[0][2] >= 240  # 长行程轴快、短行程轴同步且不低于下限


def test_slow_synchronized_motion_never_winds_up_trim_or_overshoots():
    # 模拟低速同步移动（每拍仅前进 5 ticks），验证 J1/J5 不积分、J2/J3/J4 不在运动中积分过冲导致末端来回晃动
    sent_goals: list[dict[int, int]] = []
    pos = {sid: 2048 for sid in range(1, 7)}

    class SlowSimBus:
        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def read_status(self, sid):
            return SimpleNamespace(position=pos[sid], load=80)

        def sync_set_goals(self, goals):
            sent_goals.append(dict(goals))
            for k, v in goals.items():
                diff = v - pos[k]
                pos[k] += max(-5, min(5, diff))

    # 覆盖目标在 LEAD_TICKS (240) 范围内，每拍走 5 ticks 正常慢速滑行
    target = {**pos, 1: 2110, 2: 2100, 5: 2090}
    # 在模拟中持续追踪目标直到抵达（由于 cmd_step 去重，每次目标不变时舵机仍在以 5 tick/拍滑行）
    class GlidingBus(SlowSimBus):
        def read_status(self, sid):
            if sent_goals:
                g = sent_goals[-1][sid]
                diff = g - pos[sid]
                pos[sid] += max(-5, min(5, diff))
            return SimpleNamespace(position=pos[sid], load=80)

        def sync_set_goals(self, goals):
            sent_goals.append(dict(goals))

    mr = execute_safe_trajectory(
        GlidingBus(),
        dict(pos),
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
    )
    assert not mr.aborted and not mr.blocked
    # 所有下发的指令绝不能超过目标值（零过冲、零积分风up）
    assert all(g[1] <= 2110 for g in sent_goals)
    assert all(g[2] <= 2100 for g in sent_goals)
    assert all(g[5] <= 2090 for g in sent_goals)
    # 目标在 LEAD_TICKS 内只需发 1 次 sync_set_goals，不重复刷写打断舵机内部减速曲线
    assert len(sent_goals) == 1


    # 同样验证大行程（450 ticks > 旧 240 LEAD_TICKS）在放宽牵引绳后只需发 1 次 Goal_Position，不打断硬件 S 曲线
    big_goals: list[dict[int, int]] = []
    pos_big = {sid: 2048 for sid in range(1, 7)}

    class BigGlideBus(SlowSimBus):
        def read_status(self, sid):
            if big_goals:
                g = big_goals[-1][sid]
                diff = g - pos_big[sid]
                pos_big[sid] += max(-35, min(35, diff))
            return SimpleNamespace(position=pos_big[sid], load=80)

        def sync_set_goals(self, goals):
            big_goals.append(dict(goals))

    mr_big = execute_safe_trajectory(
        BigGlideBus(),
        dict(pos_big),
        {**pos_big, 2: 2498},
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert not mr_big.aborted and not mr_big.blocked
    assert len(big_goals) == 1


def test_gravity_trim_overshoot_damps_without_halving_bounce():
    """重力补偿在突破静摩擦轻微过冲后，绝不可把 trim 直接砍半造成反向回弹抽动。"""
    sent_j2: list[int] = []
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 2: 2048}

    class StictionBus:
        def __init__(self):
            self.goal = dict(pos)
            self.broken = False

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            self.goal.update(goals)
            sent_j2.append(int(goals[2]))

        def read_status(self, sid):
            if sid == 2:
                # 模拟粘滑静摩擦：goal 达到 2048+18 前纹丝不动（差 16 ticks），突破后冲过头到 2060（过冲 +12 ticks）
                if not self.broken:
                    if self.goal[2] >= 2048 + 18:
                        self.broken = True
                        pos[2] = 2060
                    else:
                        pos[2] = 2032
                else:
                    pos[2] = max(2046, self.goal[2] - 6)
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=150)

    mr = execute_safe_trajectory(
        StictionBus(),
        dict(pos),
        target,
        timeout_s=2.5,
        keep_vertical=False,
        settle_after_s=0.0,
    )
    assert not mr.aborted and not mr.blocked
    # 相邻两拍目标回撤幅度不得超过 2 ticks（彻底杜绝旧版 trim*0.5 瞬间掉 10+ ticks 的回弹抽动）
    max_drop = max((sent_j2[i] - sent_j2[i + 1] for i in range(len(sent_j2) - 1)), default=0)
    assert max_drop <= 2, f"unexpected recoil drop {max_drop} in {sent_j2}"


def test_cartesian_linear_lift_has_no_branch_flip_or_reversal(monkeypatch):
    """垂直直线抬升应使用起点→终点插值初值与平滑俯仰过渡，相邻路点不得出现关节反向猛甩。"""
    sol_start, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 105.0, 4.0, 90.0, -90.0)
    assert sol_start is not None
    start_ticks = {**sol_start, 6: kinematics.gripper_close_tick()}

    captured_wps: list[dict[int, int]] = []

    def fake_path(bus, start, waypoints, **kw):
        captured_wps.extend(waypoints)
        return SimpleNamespace(
            achieved_ticks=dict(waypoints[-1]),
            achieved_pose=kinematics.fk_ticks(waypoints[-1]),
            elapsed_s=0.6,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.calibrated_pick.motion.execute_cartesian_path", fake_path)
    _, _, aborted, blocked, _ = _move_cartesian_linear(
        MagicMock(),
        start_ticks,
        tx=200.0,
        ty=105.0,
        tz=104.0,
        pitch_deg=83.0,
        roll_deg=-90.0,
        keep_grip=True,
        abort=lambda: False,
        enable_gravity_trim=False,
    )
    assert not aborted and not blocked
    assert len(captured_wps) >= 4
    prev = start_ticks
    j2_deltas: list[int] = []
    for wp in captured_wps:
        j2_deltas.append(wp[2] - prev[2])
        assert max(abs(wp[sid] - prev[sid]) for sid in range(1, 6)) < 140
        prev = wp
    # J2 在垂直抬升过程中单调同向变化，不出现先正向再猛反折
    assert all(d <= 5 for d in j2_deltas) or all(d >= -5 for d in j2_deltas), f"non-monotonic J2 deltas: {j2_deltas}"


def test_gravity_droop_over_55_ticks_compensates_without_false_blocked():
    # 模拟 J2 在远端伸展时有 65 ticks 重力下垂，验证停稳后能正常通过 trim 补偿拉回，不超时也不误报 blocked
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 2: 2048}

    class DroopBus:
        def __init__(self):
            self.goal = dict(pos)

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            self.goal.update(goals)

        def read_status(self, sid):
            # J2 存在 -65 ticks 重力下垂（实际停在 goal - 65）
            if sid == 2:
                pos[2] = self.goal[2] - 65
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=220)

    mr = execute_safe_trajectory(
        DroopBus(),
        dict(pos),
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
    )
    assert not mr.aborted and not mr.blocked
    assert abs(mr.achieved_ticks[2] - 2048) <= 12


def test_j1_deadband_exits_promptly_without_waiting_full_timeout():
    # 模拟 J1 存在 24 ticks 机械死区（不启用 trim），验证停稳后立即结束而不空等到 4.5s 超时
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 1: 2300}

    class DeadbandBus:
        def __init__(self):
            self.goal = dict(pos)

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            self.goal.update(goals)

        def read_status(self, sid):
            # J1 在距目标 24 ticks 时因死区停住，其余轴精确到位
            if sid == 1:
                pos[1] = self.goal[1] - 24
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=60)

    mr = execute_safe_trajectory(
        DeadbandBus(),
        dict(pos),
        target,
        timeout_s=4.5,
        keep_vertical=False,
        settle_after_s=0.0,
    )
    assert not mr.aborted and not mr.blocked
    assert mr.elapsed_s < 1.5
    # J1 停稳静摩擦微补应将 24 ticks 死区拉回 <= 9 ticks（< 2.5mm），不再静默偏出 6~8mm
    assert abs(mr.achieved_ticks[1] - 2300) <= 9


def test_tilted_drop_compensates_held_object_center_3d():
    """高空投放导致 pitch<90° 时，grip_center_up_mm 应精准抵消指轴倾斜带来的向内偏移。"""
    import math
    from so101 import kinematics
    from so101.kinematics import fk, gripper, transforms

    dst_x, dst_y, drop_z = 149.2, 121.1, 132.7
    held_w = 60.0
    up_mm = min(18.0, held_w * 0.25)
    cmd_x, cmd_y, _ = kinematics.compensate_single_jaw_xy(
        dst_x,
        dst_y,
        drop_z,
        object_width_mm=held_w,
        pitch_deg=90.0,
        roll_deg=-90.0,
        clearance_mm=0.0,
        grip_center_up_mm=up_mm,
    )
    sol, err, _ = kinematics.solve_ik_flexible_pitch(
        cmd_x, cmd_y, drop_z, preferred_pitch_deg=90.0, roll_deg=-90.0
    )
    assert sol is not None and err < 2.0
    pose = kinematics.fk_ticks(sol)
    ex, ey, _ = fk.jaw_opening_dir_world(sol)
    tw = fk.fk_wrist_tf_ticks(sol)
    tt = transforms.matmul(tw, gripper.get_tcp_tip_tf())
    ux, uy, uz = tw[0][3] - tt[0][3], tw[1][3] - tt[1][3], tw[2][3] - tt[2][3]
    un = math.sqrt(ux * ux + uy * uy + uz * uz)
    ball_x = pose["x_mm"] + ex * (held_w * 0.5) + (ux / un) * up_mm
    ball_y = pose["y_mm"] + ey * (held_w * 0.5) + (uy / un) * up_mm
    assert math.hypot(ball_x - dst_x, ball_y - dst_y) < 1.0
