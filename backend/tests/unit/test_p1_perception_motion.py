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
from so101.motion.trajectory import DEFAULT_SERVO_ACCEL, clamp_joint_tick_to_limits, execute_safe_trajectory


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

    # 验证 execute_hover_xy 预检失败时不向总线发任何指令（(460, 235, 150) 明确超出 3D 球形臂展）
    bus = MagicMock()
    curr = dict(kinematics.SAFE_HOME_TICKS)
    res = execute_hover_xy(bus, curr, target_x_mm=460.0, target_y_mm=235.0, surface_z_mm=0.0, hover_clearance_mm=150.0)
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
    assert accel_calls and accel_calls[0] == DEFAULT_SERVO_ACCEL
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
                g = sent_goals[-1].get(sid, pos[sid])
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
    # 开启力矩前先同步 1 次当前位置防上电跳变，随后在 LEAD_TICKS 内仅发 1 次目标 Goal_Position，不打断硬件减速曲线
    motion_goals = [g for g in sent_goals if any(g[sid] != 2048 for sid in range(1, 6))]
    assert len(motion_goals) == 1
    assert len(sent_goals) <= 2


    # 同样验证大行程（450 ticks > 旧 240 LEAD_TICKS）在放宽牵引绳后只需发 1 次 Goal_Position，不打断硬件 S 曲线
    big_goals: list[dict[int, int]] = []
    pos_big = {sid: 2048 for sid in range(1, 7)}

    class BigGlideBus(SlowSimBus):
        def read_status(self, sid):
            if big_goals:
                g = big_goals[-1].get(sid, pos_big[sid])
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
    big_motion_goals = [g for g in big_goals if any(g[sid] != 2048 for sid in range(1, 6))]
    assert len(big_motion_goals) == 1
    assert len(big_goals) <= 2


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


def test_small_object_grasp_depth_clearance_and_empty_lift_accuracy(monkeypatch):
    """小物品抓取深度更贴合腰线、定爪退让更紧凑防推滚，且抓空抬回必须保持重力补偿不漂移。"""
    from so101.motion.calibrated_pick import (
        _compute_grasp_z,
        compute_fixed_jaw_clearance_mm,
        execute_descend_and_pick,
    )

    # 1. 小番茄(22mm)稳落在离桌 +1.8~1.9mm（>=1.5mm 防砸桌偏移），误估 50mm 也仅 +3.8mm
    assert -6.0 <= _compute_grasp_z(-7.6, 22.0) <= -5.5
    assert _compute_grasp_z(-7.6, 50.0) <= -3.5
    # 2. 紧凑小物品(22~30mm)定爪退让适配 6-DoF 精度（~8.5mm），细件 ~9.5mm
    c_small = compute_fixed_jaw_clearance_mm(25.0, 105.0)
    assert 7.5 <= c_small <= 9.5
    c_pen = compute_fixed_jaw_clearance_mm(10.0, 105.0)
    assert 8.5 <= c_pen <= 10.0

    # 3. 验证 execute_descend_and_pick：抓空抬回开启 enable_gravity_trim=True，持物抬升关闭 enable_gravity_trim=False
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 50.0, 80.0, 90.0, -90.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}

    trim_flags: list[bool] = []

    def fake_linear(bus, ticks, **kw):
        trim_flags.append(bool(kw.get("enable_gravity_trim", True)))
        return dict(ticks), 0.2, False, False, 0.1

    monkeypatch.setattr("so101.motion.calibrated_pick._move_cartesian_linear", fake_linear)
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", lambda bus, fb: dict(fb))
    monkeypatch.setattr("so101.motion.calibrated_pick.time.sleep", lambda _s: None)

    # 空抓：第 2 段抬回 enable_gravity_trim 应为 True
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {
            "open": open_gripper,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": False,
            "gripper_tick": kinematics.gripper_close_tick() + 5,
            "gripper_pct": 0.4,
            "load": 40,
        },
    )
    res_empty = execute_descend_and_pick(MagicMock(), hover_ticks, surface_z_mm=-7.0, object_height_mm=24.0)
    assert res_empty["holding"] is False
    assert res_empty["grasp_height_above_table_mm"] <= 8.0
    # 下探末端必须关闭重力积分微调（防触桌后积分顶死），抓空抬回则开启重力补偿防承重下垂漂移
    assert trim_flags == [False, True]

    # 抓稳：第 2 段持物抬升 enable_gravity_trim 应为 False 防抽动
    trim_flags.clear()
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {
            "open": open_gripper,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": True,
            "gripper_tick": 1820,
            "gripper_pct": 16.0,
            "load": 180,
        },
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.read_arm_ticks",
        lambda bus, fb: {**fb, 6: 1820},
    )
    hold_bus = MagicMock()
    hold_bus.read_status.return_value = SimpleNamespace(position=1820, load=180)
    res_ok = execute_descend_and_pick(hold_bus, hover_ticks, surface_z_mm=-7.0, object_height_mm=24.0)
    assert res_ok["holding"] is True
    # 持物抬升同样保持重力微调关闭，杜绝二次抽动晃落物体
    assert trim_flags == [False, False]


def test_no_trim_trajectory_waits_for_gripper_open():
    """enable_gravity_trim=False 抬升时若同时要求张开夹爪，绝不可在夹爪半开(51%)时提前退出。"""
    pos = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 1600}
    target = {**pos, 2: 2060, 6: 3054}

    class SlowGripBus:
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
            # J1..J5 瞬间到位，J6 每拍张开 180 ticks
            if sid == 6:
                diff = self.goal[6] - pos[6]
                pos[6] += max(-180, min(180, diff))
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=40)

    mr = execute_safe_trajectory(
        SlowGripBus(),
        dict(pos),
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert not mr.aborted and not mr.blocked
    assert abs(mr.achieved_ticks[6] - 3054) <= 55


def test_no_trim_settled_gravity_sag_exits_early_without_timeout():
    """enable_gravity_trim=False 高空过渡段停稳且静差 62 ticks（45 < 62 <= 95）时，应提前退出而非干等 7s 超时。"""
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 2: 2200, 3: 1900}

    class SagTransitBus:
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
            # 模拟承重俯仰轴 J2/J3 快速到位后稳定停在 62 ticks 重力静差处
            if sid == 2:
                pos[sid] = self.goal[sid] - 62
            elif sid == 3:
                pos[sid] = self.goal[sid] + 58
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=180)

    mr = execute_safe_trajectory(
        SagTransitBus(),
        dict(pos),
        target,
        timeout_s=7.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert mr.aborted is False
    assert mr.blocked is False
    assert mr.elapsed_s < 2.0


def test_no_trim_settled_large_obstruction_flags_blocked_early():
    """enable_gravity_trim=False 过渡段发生真实阻挡（静差 140 ticks > 95）时，停稳后应快速退出并标记 blocked=True。"""
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 2: 2250}

    class BlockedTransitBus:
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
            if sid == 2:
                pos[sid] = self.goal[sid] - 140
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=200)

    mr = execute_safe_trajectory(
        BlockedTransitBus(),
        dict(pos),
        target,
        timeout_s=7.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=False,
    )
    assert mr.aborted is False
    assert mr.blocked is True
    assert mr.elapsed_s < 2.0


def test_gravity_trim_stiction_oscillation_exits_without_timeout():
    """enable_gravity_trim=True 时 J2 在粘滑死区内围绕目标 ±11 ticks 来回反转震荡，应冻结 trim 并在超时前退出。"""
    pos = {sid: 2048 for sid in range(1, 7)}
    target = {**pos, 2: 2148}

    class HuntingBus:
        def __init__(self):
            self.goal = dict(pos)
            self.sent_j2 = 2048

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            pass

        def sync_set_goals(self, goals):
            self.goal.update(goals)
            if 2 in goals:
                self.sent_j2 = int(goals[2])

        def read_status(self, sid):
            if sid == 2:
                # 模拟粘滑：下发目标一旦高于 2148 就跳到 +11，低于或等于 2148 就落回 -11
                if self.sent_j2 > 2148:
                    pos[2] = 2148 + 11
                else:
                    pos[2] = 2148 - 11
            else:
                pos[sid] = self.goal[sid]
            return SimpleNamespace(position=pos[sid], load=120)

    mr = execute_safe_trajectory(
        HuntingBus(),
        dict(pos),
        target,
        timeout_s=5.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=True,
    )
    assert mr.aborted is False
    assert mr.blocked is False
    assert mr.elapsed_s < 2.8


def test_cartesian_linear_clamps_fk_edge_overshoot(monkeypatch):
    """起点 FK 略超 X_MAX_MM=325 时，直线路点应自动钳制至工作区内而非抛出不可达异常。"""
    sol_edge, _, _ = kinematics.solve_ik_flexible_pitch(320.0, 40.0, 110.0, 80.0, -90.0)
    assert sol_edge is not None
    start_ticks = {**sol_edge, 6: kinematics.gripper_open_tick()}

    orig_fk = kinematics.fk_ticks
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.kinematics.fk_ticks",
        lambda t: {**orig_fk(t), "x_mm": 326.5} if t == start_ticks else orig_fk(t),
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_cartesian_path",
        lambda bus, start, wps, **kw: SimpleNamespace(
            achieved_ticks=dict(wps[-1]),
            achieved_pose=orig_fk(wps[-1]),
            elapsed_s=0.3,
            blocked=False,
            aborted=False,
        ),
    )
    _, _, aborted, blocked, _ = _move_cartesian_linear(
        MagicMock(),
        start_ticks,
        tx=324.0,
        ty=40.0,
        tz=115.0,
        pitch_deg=80.0,
        roll_deg=-90.0,
        keep_grip=True,
        abort=lambda: False,
    )
    assert not aborted and not blocked


def test_dispatch_descend_auto_lowers_and_preserves_hover_xy_on_empty_retry(monkeypatch):
    """连续空抓且未触桌时，dispatch 应自动温和降深并保留标定悬停 XY，防止小物品反复擦顶或漂移。"""
    from so101.agent.dispatch import SessionContext, dispatch_tool_call
    from so101.domain.agent import AgentRunSpec

    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(210.0, 60.0, 80.0, 90.0, -90.0)
    assert sol_h is not None
    ticks = {**sol_h, 6: kinematics.gripper_open_tick()}

    seen_heights: list[float] = []
    seen_targets: list[tuple[float, float] | None] = []

    def fake_descend(bus, curr_ticks, **kw):
        seen_heights.append(float(kw["object_height_mm"]))
        seen_targets.append(kw.get("target_xy_mm"))
        return {
            "ok": False,
            "holding": False,
            "aborted": False,
            "blocked": False,
            "descent_contact": False,
            "grasp_z_mm": 10.0,
            "grasp_height_above_table_mm": 17.0,
            "achieved": kinematics.fk_ticks(curr_ticks),
            "elapsed_s": 0.4,
        }

    monkeypatch.setattr("so101.agent.dispatch.execute_descend_and_pick", fake_descend)
    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把熟番茄放到框里"),
        bus=MagicMock(),
        dry_arm=None,
        init_ticks=dict(ticks),
        handeye_calib=None,
        surface_z_mm=-7.0,
        table_plane=None,
        scan_ticks_map=None,
        cruise_z=100.0,
        grasp_z=10.0,
        last_hover_target_xy=(210.0, 60.0),
    )

    out1, _, _, _, hold1 = dispatch_tool_call(
        ctx, "descend_and_pick", {"object_height_mm": 50.0, "why": "first"}, ticks
    )
    assert hold1 is False and out1["ok"] is False
    assert ctx.last_hover_target_xy == (210.0, 60.0)

    out2, _, _, _, hold2 = dispatch_tool_call(
        ctx, "descend_and_pick", {"object_height_mm": 50.0, "why": "retry"}, ticks
    )
    assert hold2 is False
    assert seen_heights == [50.0, 31.0]
    assert seen_targets == [(210.0, 60.0), (210.0, 60.0)]
    assert out2.get("auto_lowered_object_height_mm") == 31.0


def test_homography_object_footprint_overrides_vlm_overestimate():
    """标定单应矩阵实测像素跨度 (span_u, span_v) 应直接纠正 VLM 对任意小物品的高估尺寸。"""
    from so101.agent.dispatch import _fuse_homography_object_size
    from so101.domain.vision import estimate_object_footprint_mm

    # 构造 640x480 图像对应桌面 320x240mm 的单应矩阵（1 px = 0.5mm，即 100 归一化 u = 32mm）
    calib = {
        "calibrated": True,
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": 0.0,
        "homography": [[0.5, 0.0, 100.0], [0.0, 0.5, -120.0], [0.0, 0.0, 1.0]],
    }
    fp = estimate_object_footprint_mm(calib, 500.0, 500.0, span_u_norm=80.0, span_v_norm=100.0)
    assert fp is not None
    # 80/1000 * 640 * 0.5 * 0.88 = 22.5mm; 100/1000 * 480 * 0.5 * 0.88 = 21.1mm
    assert 20.0 <= fp["short_mm"] <= 23.0
    # 即使 VLM 误估 60×60mm，单应融合后也应自动拉回真实物理尺寸 ~21~34mm
    w_fused, h_fused, _ = _fuse_homography_object_size(
        calib, 500.0, 500.0, {"span_u": 80.0, "span_v": 100.0}, 60.0, 60.0
    )
    assert 20.0 <= w_fused <= 24.0
    assert h_fused is not None and h_fused <= 35.0


def test_adaptive_pre_grasp_aperture_and_scan_pose_gravity_trim(monkeypatch):
    """小物体自动收窄预张口防碰撞/推滚，大物体全张开；回到标定扫描位必须透传 enable_gravity_trim=True。"""
    from so101.motion.calibrated_pick import compute_pre_grasp_tick
    from so101.motion.presets import safe_move_to_preset

    open_t = kinematics.gripper_open_tick()
    small_t = compute_pre_grasp_tick(22.0, 12.8)
    big_t = compute_pre_grasp_tick(65.0, 7.0)
    assert big_t == open_t
    # 22mm 小物品预张口应明显窄于 115mm 全张口，但仍保留 >= 65mm 充裕安全开口
    small_open_mm = kinematics.estimate_jaw_opening_mm(small_t)
    assert 65.0 <= small_open_mm <= 82.0

    captured_kw: dict = {}

    def fake_path(bus, start, wps, **kw):
        captured_kw.update(kw)
        last = dict(wps[-1])
        return SimpleNamespace(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.3,
            blocked=False,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.presets.execute_cartesian_path", fake_path)
    curr = {1: 2000, 2: 1700, 3: 2200, 4: 3100, 5: 920, 6: 3000}
    scan = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3000}
    already, _ = safe_move_to_preset(
        MagicMock(), curr, scan, enable_gravity_trim=True, settle_after_s=0.14
    )
    assert already is False
    assert captured_kw.get("enable_gravity_trim") is True
    assert captured_kw.get("settle_after_s") == 0.14


def test_container_place_height_guards_tall_object_and_caps_bounce(monkeypatch):
    """高容器投放既保护细高物体底端不撞翻杯沿，也限制小物体高抛防弹飞出杯口。"""
    from so101.motion.calibrated_pick import execute_place_xy
    from so101.domain.pose import MotionResult

    sol_s, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 40.0, 130.0, 82.0, -90.0)
    assert sol_s is not None
    start_ticks = {**sol_s, 6: 1800}

    monkeypatch.setattr(
        "so101.motion.calibrated_pick._move_cartesian_linear",
        lambda bus, ticks, **kw: (dict(ticks), 0.2, False, False, 0.1),
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_cartesian_path",
        lambda bus, ticks, wps, **kw: MotionResult(
            achieved_ticks=dict(wps[-1]),
            achieved_pose=kinematics.fk_ticks(wps[-1]),
            elapsed_s=0.3,
            blocked=False,
            aborted=False,
        ),
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": False},
    )
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.read_arm_ticks",
        lambda bus, fb: dict(fb),
    )

    # 1. 小物体(20×20mm)投放 85mm 杯子，即使 VLM 误传过高 165mm 也应自动限高防弹飞
    res_cup = execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=240.0,
        place_y_mm=-20.0,
        surface_z_mm=0.0,
        place_height_mm=165.0,
        held_width_mm=20.0,
        held_height_mm=20.0,
        target_height_mm=85.0,
    )
    assert res_cup["ok"] is True
    assert 100.0 <= res_cup["drop_z_mm"] <= 137.0

    # 2. 细高物体(宽 12mm, 高 70mm)投放 60mm 容器，底端保护必须按高度抬到 >= 60 + 31.5 + 8 = 99.5mm
    res_tall = execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=240.0,
        place_y_mm=-20.0,
        surface_z_mm=0.0,
        place_height_mm=70.0,
        held_width_mm=12.0,
        held_height_mm=70.0,
        target_height_mm=60.0,
    )
    assert res_tall["ok"] is True
    assert res_tall["drop_z_mm"] >= 99.0


def test_place_xy_releases_when_transit_blocked_but_horizontally_arrived(monkeypatch):
    """高空平移关闭重力微调时承重轴静差可置 blocked，但指尖已水平到位仍须垂降松爪，不得保物空抖。"""
    from so101.motion.calibrated_pick import execute_place_xy
    from so101.domain.pose import MotionResult

    sol_s, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 40.0, 130.0, 82.0, -90.0)
    assert sol_s is not None
    start_ticks = {**sol_s, 6: 1800}

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=kw.get("pitch_deg", 90.0), roll_deg=-90.0)
        nxt = dict(ticks)
        if sol:
            nxt.update(sol)
        return nxt, 0.2, False, False, 0.1

    # 越障平移路点已水平到位，但模拟重力静差导致 blocked=True（旧逻辑会据此拒绝松爪）
    def fake_path(bus, ticks, wps, **kw):
        last = dict(wps[-1])
        return MotionResult(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.3,
            blocked=True,
            aborted=False,
        )

    monkeypatch.setattr("so101.motion.calibrated_pick._move_cartesian_linear", fake_linear)
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.execute_cartesian_path", fake_path)
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": False},
    )
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", lambda bus, fb: dict(fb))

    res = execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=240.0,
        place_y_mm=-20.0,
        surface_z_mm=0.0,
        place_height_mm=105.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=70.0,
    )
    assert res["ok"] is True
    assert res["placed"] is True
    assert res["holding"] is False


def test_place_xy_overlaps_late_refine_during_flight_and_fuses_post_release_scan(monkeypatch):
    """验证抓起即飞与后台精读并行重叠（抵达高空后安全微调再垂降）以及松爪后融合直返扫描位。"""
    from so101.motion.calibrated_pick import execute_place_xy
    from so101.domain.pose import MotionResult

    sol_s, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 60.0, 165.0, 82.0, -90.0)
    assert sol_s is not None
    start_ticks = {**sol_s, 6: 1800}
    scan_ticks = {1: 1969, 2: 1631, 3: 2113, 4: 3153, 5: 918, 6: 3040}

    events: list[str] = []
    descent_xy: list[tuple[float, float]] = []

    def fake_path(bus, ticks, wps, **kw):
        events.append(f"path:{len(wps)}:trim={kw.get('enable_gravity_trim')}")
        last = dict(wps[-1])
        return MotionResult(
            achieved_ticks=last,
            achieved_pose=kinematics.fk_ticks(last),
            elapsed_s=0.4,
            blocked=False,
            aborted=False,
        )

    def fake_linear(bus, ticks, *, tx, ty, tz, **kw):
        events.append("descend")
        descent_xy.append((round(tx, 1), round(ty, 1)))
        sol, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=90.0, roll_deg=-90.0)
        nxt = dict(ticks)
        if sol:
            nxt.update(sol)
        return nxt, 0.3, False, False, 0.1

    def late_cb():
        events.append("late_refine")
        # 模拟飞行期间后台精读将目标中心右移 18mm
        return 255.0, -38.0, {"ok": True, "u": 680.0, "v": 140.0, "wait_ms": 0}

    monkeypatch.setattr("so101.motion.calibrated_pick.motion.execute_cartesian_path", fake_path)
    monkeypatch.setattr("so101.motion.calibrated_pick._move_cartesian_linear", fake_linear)
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {"elapsed_s": 0.1, "aborted": False, "holding": False},
    )
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", lambda bus, fb: dict(fb))

    res = execute_place_xy(
        MagicMock(),
        start_ticks,
        place_x_mm=255.0,
        place_y_mm=-20.0,
        surface_z_mm=0.0,
        place_height_mm=105.0,
        held_width_mm=22.0,
        held_height_mm=22.0,
        target_height_mm=70.0,
        refine_xy_callback=late_cb,
        post_release_scan_ticks=scan_ticks,
    )
    assert res["ok"] is True
    assert res["at_scan_pose"] is True
    # 顺序必须是：先高空起飞(path) → 抵达后再收口精读(late_refine) → 高空安全横移修正(path) → 垂降(descend) → 融合回扫(path:trim=True)
    assert events[0].startswith("path:")
    assert events.index("late_refine") > 0
    assert events.index("descend") > events.index("late_refine")
    assert events[-1].endswith("trim=True")
    # 最终垂降坐标已采纳精读修正后的 destination_xy_mm
    assert res["destination_xy_mm"] == [255.0, -38.0]
    assert descent_xy and abs(descent_xy[0][1] - res["placed_xy_mm"][1]) < 0.2


def test_session_context_place_cache_and_nonblocking_peek():
    """验证 peek_place_pixel 严格非阻塞，以及同容器精读结果跨子任务 0ms 缓存命中。"""
    import threading
    from so101.agent.dispatch import SessionContext
    from so101.domain.agent import AgentRunSpec

    gate = threading.Event()
    calls = {"n": 0}

    def slow_refine(raw_jpg, u0, v0, why, target_h=0.0):
        calls["n"] += 1
        gate.wait(2.0)
        return {"ok": True, "status": "ok", "u": u0 + 4.0, "v": v0 - 3.0, "latency_ms": 120, "why": "cached"}

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="把番茄分类放到盒子"),
        bus=MagicMock(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib=None,
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=None,
        cruise_z=100.0,
        grasp_z=10.0,
        scan_raw_primary=b"\xff\xd8\xff\xd9",
        refine_pixel_fn=slow_refine,
    )
    ctx.start_place_prefetch(680.0, 130.0, "right box", target_height_mm=70.0)
    # 后台仍在跑时，peek 必须立刻返回 False 不阻塞
    ready0, res0 = ctx.peek_place_pixel(680.0, 130.0, target_height_mm=70.0)
    assert ready0 is False and res0 is None

    # 放行后台线程后，resolve 完成并写入容器缓存；下一子任务同容器 0ms 命中且不再重复调 VLM
    gate.set()
    res1 = ctx.resolve_place_pixel(680.0, 130.0, "right box", target_height_mm=70.0, max_wait_s=2.0)
    assert res1 is not None and res1["ok"] is True and res1["u"] == 684.0
    ctx._place_prefetch = None
    ctx.start_place_prefetch(688.0, 135.0, "right box again", target_height_mm=70.0)
    ready2, res2 = ctx.peek_place_pixel(688.0, 135.0, target_height_mm=70.0)
    assert ready2 is True and res2 is not None and res2["status"] == "cache_hit"
    assert calls["n"] == 1


def test_sphere_grasp_depth_and_empty_grasp_stays_at_hover_height(monkeypatch):
    """65mm 圆球抓取深度需压低以使单动爪尖低于赤道；抓空后即使传入高越障 lift_clearance 也只退回悬停位。"""
    from so101.motion.calibrated_pick import (
        _compute_grasp_z,
        compute_fixed_jaw_clearance_mm,
        execute_descend_and_pick,
    )

    # 65mm 球体定爪稳落桌面以上 +5.0mm，保证单铰链动爪尖端稳落在 32.5mm 赤道下方且不砸桌
    gz = _compute_grasp_z(-8.0, 65.0)
    assert -3.5 <= gz <= -2.5  # -8 + 5.0 = -3.0mm
    # 65mm 宽球按全物宽连续退让留 ~6.0mm 净隙，定爪贴近外缘且给动爪留足包夹余量
    assert 5.5 <= compute_fixed_jaw_clearance_mm(65.0, 115.0) <= 7.5

    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(200.0, 80.0, 92.0, 85.0, -90.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}
    lift_targets: list[tuple[float, float, bool]] = []

    def fake_linear(bus, ticks, *, tx, ty, tz, pitch_deg, **kw):
        lift_targets.append((round(tz, 1), round(pitch_deg, 1), bool(kw.get("enable_gravity_trim", True))))
        return dict(ticks), 0.2, False, False, 0.1

    monkeypatch.setattr("so101.motion.calibrated_pick._move_cartesian_linear", fake_linear)
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", lambda bus, fb: dict(fb))
    monkeypatch.setattr("so101.motion.calibrated_pick.time.sleep", lambda _s: None)
    monkeypatch.setattr(
        "so101.motion.calibrated_pick.motion.execute_gripper",
        lambda bus, open_gripper, **kw: {
            "open": open_gripper,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": False,
            "gripper_tick": kinematics.gripper_close_tick() + 6,
            "gripper_pct": 0.4,
            "load": 45,
        },
    )

    # 传入抓放接力高越障 lift_clearance_mm=180.0，但因为抓空，只应退回原悬停高度 ~92mm 而非飙到 170mm
    res = execute_descend_and_pick(
        MagicMock(),
        hover_ticks,
        surface_z_mm=-8.0,
        object_height_mm=65.0,
        object_width_mm=65.0,
        lift_clearance_mm=180.0,
        settle_after_lift_s=0.0,
    )
    assert res["holding"] is False
    assert len(lift_targets) == 2
    lift_z_used, lift_pitch_used, lift_trim = lift_targets[1]
    assert lift_z_used <= 105.0
    assert lift_pitch_used >= 78.0
    assert lift_trim is True


def test_estimate_scan_camera_pos_from_homography_adapts_to_camera_offset():
    """单应矩阵反解真实光心可消除不同相机（如 RealSense D405）相对 URDF 默认偏置带来的 +X 前偏。"""
    import numpy as np
    from so101.domain.vision import estimate_scan_camera_pos_mm

    # 构造垂直俯视相机在真实世界 (205, -5, 220)mm、焦距 f=400px 投影到 Z=-6mm 桌面的单应矩阵
    fx = fy = 400.0
    cx, cy = 320.0, 240.0
    xc_true, yc_true, zc_true = 205.0, -5.0, 220.0
    z_table = -6.0
    dz = zc_true - z_table
    # 相机光轴竖直朝下：u = cx - fx*(Y - yc)/dz, v = cy - fy*(X - xc)/dz
    h_w2p = np.array(
        [
            [0.0, -fx / dz, cx + fx * yc_true / dz],
            [-fy / dz, 0.0, cy + fy * xc_true / dz],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    h_p2w = np.linalg.inv(h_w2p)
    calib = {
        "homography": h_p2w.tolist(),
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": z_table,
    }
    est_x, est_y, est_z = estimate_scan_camera_pos_mm(calib, (232.0, 15.0, 211.0))
    assert abs(est_x - xc_true) < 1.0
    assert abs(est_y - yc_true) < 1.0
    assert abs(est_z - 211.0) < 2.0

    # 退化矩阵或偏离过大时必须安全回退 URDF 先验
    bad_calib = {**calib, "homography": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}
    assert estimate_scan_camera_pos_mm(bad_calib, (232.0, 15.0, 211.0)) == (232.0, 15.0, 211.0)


def test_gravity_trim_settled_waits_for_gripper_open():
    """enable_gravity_trim=True 时若机械臂先稳而夹爪 J6 尚未张开到位，绝不可在半开态提前退出。"""
    pos = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 1591}
    target = {**pos, 2: 2055, 6: 3054}

    class SlowOpenBus:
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
            if sid == 6:
                diff = self.goal[6] - pos[6]
                pos[6] += max(-90, min(90, diff))
            else:
                # J1..J5 滞留 12 ticks 触发 settled 路径，验证不会被 settled 截断 J6
                diff = self.goal[sid] - pos[sid]
                if abs(diff) > 12:
                    pos[sid] += max(-20, min(20, diff))
            return SimpleNamespace(position=pos[sid], load=40)

    mr = execute_safe_trajectory(
        SlowOpenBus(),
        dict(pos),
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=True,
    )
    assert not mr.aborted and not mr.blocked
    assert abs(mr.achieved_ticks[6] - 3054) <= 55


def test_hover_observation_warns_pan_rotation_and_no_right_undo(monkeypatch):
    """底座大偏航悬停时必须输出实时旋转方向映射，且明确禁止因单动爪偏右 u≈550..690 而右移破坏补偿。"""
    from so101.agent.observe import build_observation

    sol_left, _, _ = kinematics.solve_ik_flexible_pitch(180.0, 140.0, 92.0, 85.0, -90.0)
    assert sol_left is not None
    ticks = {**sol_left, 6: kinematics.gripper_open_tick()}
    monkeypatch.setattr("so101.agent.observe.capture_fresh_frame", lambda **kw: b"\xff\xd8\xff\xd9")
    monkeypatch.setattr("so101.agent.observe.camera_hub.current_seq", lambda _d: 1)
    monkeypatch.setattr("so101.agent.observe.draw_vlm_coordinate_grid", lambda raw, **kw: raw)

    obs = build_observation(
        step_idx=1,
        instruction="把小球放到杯子里",
        primary_camera="/dev/video0",
        last_seq_primary=0,
        dry_run=True,
        curr_ticks=ticks,
        at_scan_pose=False,
        close_commanded=False,
        held_object_width_mm=65.0,
        surface_z_mm=-8.0,
        table_plane=None,
        is_place_task=True,
        placed_ok=False,
        ever_held=False,
        wants_home=False,
        at_home_after_task=False,
        grasp_z=12.0,
        max_motion_s=90.0,
        motion_used=2.0,
        recent_steps=[],
        last_motion_alert="",
    )
    txt = obs.content[0]["text"]
    assert "u≈550..690" in txt
    assert "pan=" in txt and "实时映射" in txt


def test_trajectory_sets_j6_speed_and_fast_exit_waits_for_gripper():
    """轨迹同时驱动夹爪时必须显式设置 J6 速度，且 fast-exit 不得因 J6 单拍缓动提前截断。"""
    pos = {1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2420}
    target = {**pos, 6: 3042}
    recorded_speeds: list[dict[int, int]] = []
    calls = {"j6": 0}

    class SlowStartGripBus:
        def __init__(self):
            self.goal = dict(pos)

        def sync_set_torque(self, ids, en):
            pass

        def sync_set_acceleration(self, ids, accel):
            pass

        def sync_set_goal_speeds(self, speeds):
            recorded_speeds.append(dict(speeds))

        def sync_set_goals(self, goals):
            self.goal.update(goals)

        def read_status(self, sid):
            if sid == 6:
                calls["j6"] += 1
                # 前 6 拍模拟 J6 刚开始加速（每拍仅动 1 tick），检验 fast-exit 不会误判收敛
                if calls["j6"] <= 6:
                    pos[6] += 1
                else:
                    diff = self.goal[6] - pos[6]
                    pos[6] += max(-120, min(120, diff))
            return SimpleNamespace(position=pos[sid], load=30)

    mr = execute_safe_trajectory(
        SlowStartGripBus(),
        dict(pos),
        target,
        timeout_s=3.0,
        keep_vertical=False,
        settle_after_s=0.0,
        enable_gravity_trim=True,
    )
    assert not mr.aborted and not mr.blocked
    assert any(6 in sp and sp[6] >= 1500 for sp in recorded_speeds)
    assert abs(mr.achieved_ticks[6] - 3042) <= 30


def test_hover_and_place_here_unreachable_return_dict_without_raising(monkeypatch):
    """execute_hover_xy 与 execute_place_here 逆解不可达时必须返回结构化 dict 而非抛出 RuntimeError。"""
    from so101.motion.calibrated_pick import execute_hover_xy, execute_place_here

    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
    monkeypatch.setattr("so101.motion.calibrated_pick.preflight_cartesian_waypoints", lambda *a, **kw: (True, "ok", []))
    monkeypatch.setattr("so101.motion.calibrated_pick.kinematics.solve_ik_flexible_pitch", lambda *a, **kw: (None, 99.0, "out"))

    res_h = execute_hover_xy(
        bus=SimpleNamespace(),
        curr_ticks=init_ticks,
        target_x_mm=200.0,
        target_y_mm=0.0,
        surface_z_mm=0.0,
    )
    assert res_h["ok"] is False and res_h.get("unreachable") is True

    monkeypatch.setattr(
        "so101.motion.calibrated_pick._move_cartesian_linear",
        lambda *a, **kw: (_ for _ in ()).throw(RuntimeError("ik fail")),
    )
    res_p = execute_place_here(bus=SimpleNamespace(), curr_ticks=init_ticks, surface_z_mm=0.0)
    assert res_p["ok"] is False and res_p.get("unreachable") is True and res_p.get("placed") is False


def test_place_prefetch_invalidation_epoch_and_container_regex():
    """子任务清空缓存后旧后台精读线程不得污染新缓存；盘/碗/托盘均识别为容器；瓶盖不误触发复杂规划器。"""
    import threading
    import time
    from so101.agent.dispatch import (
        SessionContext,
        _CONTAINER_INSTR_RE,
        _OPEN_CONTAINER_DROP_RE,
        dispatch_tool_call,
    )
    from so101.agent.loop import _extract_refine_uv_fallback
    from so101.agent.crop_refiner import _extract_refine_uv
    from so101.agent.dispatch import AgentRunSpec
    from so101.agent.planning.router import is_complex_instruction

    # 1. 容器正则统一覆盖碗/盘/托盘/罐
    for txt in ("把苹果放到盘子里", "把番茄放进碗里", "put into tray", "放进罐子里"):
        assert _CONTAINER_INSTR_RE.search(txt) is not None
        assert _OPEN_CONTAINER_DROP_RE.search(txt) is not None

    # 2. 瓶盖/笔盖/盖子不误触发复杂规划，真实罩/盖动作仍触发
    assert is_complex_instruction("把瓶盖放到杯子里") is False
    assert is_complex_instruction("把笔盖拿起来") is False
    assert is_complex_instruction("把盖子放桌上") is False
    assert is_complex_instruction("用杯子把小球盖住") is True
    assert is_complex_instruction("把碗盖在番茄上") is True

    # 3. 精读纯文本兜底解析
    fb = _extract_refine_uv_fallback({"thought": '中心位于 {"u": 215, "v": 560}'})
    assert fb is not None and fb["u"] == 215.0 and fb["v"] == 560.0
    assert _extract_refine_uv_fallback({"thought": "无法识别"}) is None
    # 工具调用参数为空时从 assistant 文本兜底，且不再抛 KeyError 'u'
    fb_empty = _extract_refine_uv(
        {"tool_name": "confirm_place_pixel", "tool_args": {}, "assistant_message": {"content": '{"u": 300, "v": 400}'}}
    )
    assert fb_empty is not None and fb_empty["u"] == 300.0 and fb_empty["v"] == 400.0
    assert _extract_refine_uv({"tool_name": "confirm_place_pixel", "tool_args": {}}) is None

    # 4. 后台预取线程代次隔离：清空缓存后旧线程结果不回写
    gate = threading.Event()
    started = threading.Event()

    def slow_refine(_raw, u0, v0, _why, _th):
        started.set()
        gate.wait(timeout=2.0)
        return {"ok": True, "u": u0 + 5.0, "v": v0 - 5.0, "why": "stale"}

    ctx = SessionContext(
        spec=AgentRunSpec(instruction="测试", dry_run=False),
        bus=SimpleNamespace(),
        dry_arm=None,
        init_ticks=dict(kinematics.SAFE_HOME_TICKS),
        handeye_calib={
            "calibrated": True,
            "homography": [[0.5, 0.0, 100.0], [0.0, 0.5, -120.0], [0.0, 0.0, 1.0]],
            "image_width": 640,
            "image_height": 480,
            "surface_z_mm": 0.0,
        },
        surface_z_mm=0.0,
        table_plane=None,
        scan_ticks_map=dict(kinematics.SAFE_HOME_TICKS),
        cruise_z=95.0,
        grasp_z=18.0,
        scan_raw_primary=b"\xff\xd8\xff\xd9",
        refine_pixel_fn=slow_refine,
    )
    ctx.start_place_prefetch(200.0, 300.0, "old", target_height_mm=80.0)
    assert started.wait(timeout=1.0)
    ctx.clear_place_cache(clear_prefetch=True)
    gate.set()
    time.sleep(0.05)
    assert ctx._lookup_place_cache(200.0, 300.0, 80.0) is None

    # 5. 非扫描位且无初始扫描图时，实机调用 hover_pixel 应被护栏拦截
    out_blk, _, _, _, _ = dispatch_tool_call(
        ctx, "hover_pixel", {"u": 500, "v": 500}, dict(kinematics.SAFE_HOME_TICKS)
    )
    assert out_blk["ok"] is False and out_blk.get("guardrail_blocked") is True


def test_thin_flat_object_flush_table_grasp(monkeypatch):
    """扁平/矮薄物体（<=18mm，无任何物体名硬编码）应贴桌抓取：不被倾斜桌面退让高侧架空、不反抬悬空且未触桌时轻柔贴桌探底。"""
    from so101.motion.calibrated_pick import _compute_grasp_z, execute_descend_and_pick

    # 1. 连续抓深曲线：<=15mm 稳落在桌面上方 +1.5mm（防砸桌偏移），15~35mm 平滑过渡到 +2.5mm
    assert _compute_grasp_z(-89.0, 8.0) == -87.5
    assert _compute_grasp_z(-89.0, 12.0) == -87.5
    assert _compute_grasp_z(-89.0, 15.0) == -87.5
    assert _compute_grasp_z(-89.0, 25.0) == -87.0
    assert _compute_grasp_z(-89.0, 35.0) == -86.5

    # 2. 倾斜桌面 + 矮薄物体（10mm）：物体中心桌面 -89.2mm，退让后爪尖处桌面 -85.1mm（高 4.1mm）
    #    不应按高侧 -85.1mm 把物体架空，且下探未触桌时必须执行一次轻柔贴桌探底（contact_stop_on_load=True），绝不反抬悬空
    table_plane = [0.1394, 0.0207, -120.393]
    obj_center = (219.0, 31.6)
    tip_xy = (247.0, 43.8)
    sol_h, _, _ = kinematics.solve_ik_flexible_pitch(tip_xy[0], tip_xy[1], -25.0, 90.0, 0.0)
    assert sol_h is not None
    hover_ticks = {**sol_h, 6: kinematics.gripper_open_tick()}

    calls: list[dict] = []

    def fake_linear(bus, ticks, **kw):
        calls.append({
            "tx": kw.get("tx"),
            "ty": kw.get("ty"),
            "tz": kw.get("tz"),
            "trim": kw.get("enable_gravity_trim", True),
            "contact": kw.get("contact_stop_on_load", False),
            "speed": kw.get("max_speed_rad_s"),
        })
        tz = float(kw.get("tz"))
        sol_t, _, _ = kinematics.solve_ik_flexible_pitch(float(kw.get("tx")), float(kw.get("ty")), tz, 90.0, 0.0, seed_ticks=ticks)
        out_ticks = {**ticks, **(sol_t or {})}
        # 模拟第二次轻柔贴桌探底时触到真实物理桌面并软停
        blocked = bool(kw.get("contact_stop_on_load")) and len(calls) >= 2 and tz < -89.5
        return out_ticks, 0.2, False, blocked, 0.1

    held_tick = kinematics.gripper_close_tick() + 180
    grip_state = {"tick": kinematics.gripper_open_tick()}

    def fake_gripper(bus, open_gripper, **kw):
        grip_state["tick"] = kinematics.gripper_open_tick() if open_gripper else held_tick
        return {
            "open": open_gripper,
            "elapsed_s": 0.1,
            "aborted": False,
            "holding": not open_gripper,
            "gripper_tick": grip_state["tick"],
            "gripper_pct": 12.0,
            "load": 180,
        }

    fake_bus = MagicMock()
    fake_bus.read_status.side_effect = lambda sid: SimpleNamespace(position=grip_state["tick"], load=180, error=None)
    monkeypatch.setattr("so101.motion.calibrated_pick._move_cartesian_linear", fake_linear)
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.read_arm_ticks", lambda bus, fb: {**fb, 6: grip_state["tick"]})
    monkeypatch.setattr("so101.motion.calibrated_pick.time.sleep", lambda _s: None)
    monkeypatch.setattr("so101.motion.calibrated_pick.motion.execute_gripper", fake_gripper)

    res = execute_descend_and_pick(
        fake_bus,
        hover_ticks,
        surface_z_mm=-78.9,
        table_plane=table_plane,
        object_height_mm=10.0,
        object_width_mm=9.0,
        roll_deg=0.0,
        target_xy_mm=tip_xy,
        min_table_z_mm=-89.2,
        object_center_xy_mm=obj_center,
    )
    assert res["holding"] is True
    # 扁矮物稳落在桌面上方 >=1.0mm（绝不向桌面以下硬砸），且末段下探使用低速平稳落位（<=0.90 rad/s）
    assert res["grasp_z_mm"] >= res["local_table_z_mm"] + 1.0
    desc_calls = [c for c in calls if c["contact"] and c["trim"] is False]
    assert len(desc_calls) >= 1, calls
    assert desc_calls[0]["speed"] <= 0.90
    assert all(float(c["tz"]) >= res["local_table_z_mm"] + 1.0 for c in desc_calls)
