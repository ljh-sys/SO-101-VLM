"""MuJoCo 物理仿真引擎：SO-101 机械臂 + 6.3cm 网球 + 9.2cm 单层波纹纸杯 + 离屏相机渲染。"""
from __future__ import annotations

import io
import logging
import math
import os
import threading
import time
from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

from so101 import kinematics
from so101.domain.servo import (
    GRIPPER_CLOSE,
    GRIPPER_HOLD_MAX,
    GRIPPER_HOLD_MIN,
    GRIPPER_OPEN,
    POSITION_CENTER,
)

try:
    import mujoco
    import numpy as np
    from PIL import Image

    MUJOCO_AVAILABLE = True
except Exception:  # pragma: no cover - optional runtime fallback
    mujoco = None  # type: ignore[assignment]
    np = None  # type: ignore[assignment]
    Image = None  # type: ignore[assignment]
    MUJOCO_AVAILABLE = False

logger = logging.getLogger(__name__)

SO101_XML_PATH = Path(__file__).resolve().parent.parent / "assets" / "so101" / "so101.xml"

JOINT_SPECS: tuple[tuple[str, float, float], ...] = (
    ("shoulder_pan", -1.91986, 1.91986),
    ("shoulder_lift", -1.74533, 1.74533),
    ("elbow_flex", -1.69, 1.69),
    ("wrist_flex", -1.65806, 1.65806),
    ("wrist_roll", -2.74385, 2.84121),
    ("gripper", -0.17453, 1.74533),
)

BALL_DIAMETER_M = 0.063
BALL_RADIUS_M = BALL_DIAMETER_M / 2.0  # 0.0315 m
DEFAULT_BALL_XY = (0.22, -0.08)
CUP_XY = (0.21, 0.09)
CUP_HEIGHT_M = 0.092
CUP_R_BOT_M = 0.033
CUP_R_TOP_M = 0.043

GRIP_OPEN_RAD = 1.35
GRIP_CLOSE_RAD = 0.12
GRIP_RAD_CLOSED_REF = 0.0


def _quat_z_then_y(z_rad: float, y_rad: float) -> list[float]:
    cz, sz = math.cos(0.5 * z_rad), math.sin(0.5 * z_rad)
    cy, sy = math.cos(0.5 * y_rad), math.sin(0.5 * y_rad)
    return [cz * cy, -sz * sy, cz * sy, sz * cy]


def ticks_to_rad(ticks: dict[int, int]) -> list[float]:
    """将 robot_ljh 的 1..6 舵机刻度转换为 MuJoCo 关节弧度。"""
    rads: list[float] = []
    for sid in range(1, 6):
        deg = kinematics.tick_to_deg(ticks.get(sid, POSITION_CENTER))
        _, lo, hi = JOINT_SPECS[sid - 1]
        rads.append(max(lo, min(hi, math.radians(deg))))
    g_tick = ticks.get(6, GRIPPER_OPEN)
    frac = (float(g_tick) - GRIPPER_CLOSE) / max(1.0, float(GRIPPER_OPEN - GRIPPER_CLOSE))
    g_rad = GRIP_RAD_CLOSED_REF + max(-0.12, min(1.25, frac)) * (GRIP_OPEN_RAD - GRIP_RAD_CLOSED_REF)
    _, glo, ghi = JOINT_SPECS[5]
    rads.append(max(glo, min(ghi, g_rad)))
    return rads


def rad_to_ticks(rads: Sequence[float]) -> dict[int, int]:
    """将 MuJoCo 6 关节弧度转换为 robot_ljh 的 1..6 舵机刻度。"""
    out: dict[int, int] = {}
    for sid in range(1, 6):
        out[sid] = kinematics.deg_to_tick(math.degrees(float(rads[sid - 1])))
    frac = (float(rads[5]) - GRIP_RAD_CLOSED_REF) / max(1e-6, GRIP_OPEN_RAD - GRIP_RAD_CLOSED_REF)
    g_tick = int(round(GRIPPER_CLOSE + frac * (GRIPPER_OPEN - GRIPPER_CLOSE)))
    out[6] = max(0, min(4095, g_tick))
    return out


def _safe_clamp(arr: Any, lo: Any, hi: Any) -> Any:
    return np.array([min(float(b), max(float(a), float(v))) for v, a, b in zip(arr, lo, hi)], dtype=np.float64)


def _solve_site_ik(
    model: Any,
    site_id: int,
    qpos_indices: Sequence[int],
    dof_indices: Sequence[int],
    q_min: Any,
    q_max: Any,
    pos_world: Sequence[float],
    *,
    q_seed: Any,
    q_posture: Any,
    approach_dir_world: Sequence[float] | None = (0.0, 0.0, -1.0),
    pos_tol_m: float = 3e-3,
    ori_tol_rad: float = 5e-2,
    max_iters: int = 200,
    damping: float = 2e-2,
) -> Any:
    data = mujoco.MjData(model)
    pos_des = np.asarray(pos_world, dtype=np.float64)[:3]
    ax_ee = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    seed0 = np.asarray(q_seed, dtype=np.float64).copy()
    q_nom = np.asarray(q_posture, dtype=np.float64)
    a_des = None
    if approach_dir_world is not None:
        a_des = np.asarray(approach_dir_world, dtype=np.float64)[:3]
        a_des /= float(np.linalg.norm(a_des))

    n_dof = len(dof_indices)
    ba, bb = np.zeros(n_dof), np.zeros(n_dof)
    ba[1], ba[2], bb[1], bb[2] = 1.0, -1.6, -1.0, 1.6
    seeds = [seed0, q_nom, 0.5 * (q_min + q_max), ba, bb]
    seeds += [np.array([p, *q_nom[1:]]) for p in (-0.6, 0.6)]

    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    q_idx = list(qpos_indices)
    eye_d = np.eye(n_dof)
    best_q, best_err = seed0, float("inf")

    for s in seeds:
        q = _safe_clamp(s, q_min, q_max)
        for _ in range(max_iters):
            data.qpos[:] = model.qpos0
            data.qpos[q_idx] = q
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
            r_cur = data.site_xmat[site_id].reshape(3, 3)
            e_pos = pos_des - data.site_xpos[site_id]
            e_rot = np.cross(r_cur @ ax_ee, a_des) if a_des is not None else np.zeros(3)

            p_err = float(np.linalg.norm(e_pos))
            if p_err < best_err:
                best_err, best_q = p_err, q.copy()
            if p_err <= pos_tol_m and float(np.linalg.norm(e_rot)) <= ori_tol_rad:
                return q

            mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
            jp, jr = jacp[:, dof_indices], jacr[:, dof_indices]
            if a_des is None:
                j_mat, err = jp, e_pos
            else:
                j_mat = np.vstack([jp, 0.35 * jr])
                err = np.concatenate([e_pos, 0.35 * e_rot])
            jjt = j_mat @ j_mat.T + (damping**2) * np.eye(j_mat.shape[0])
            j_pinv = j_mat.T @ np.linalg.solve(jjt, np.eye(j_mat.shape[0]))
            dq = j_pinv @ err + 0.05 * ((eye_d - j_pinv @ j_mat) @ (q_nom - q))
            step = float(np.max(np.abs(dq)))
            q = _safe_clamp(q + (dq * (0.15 / step) if step > 0.15 else dq), q_min, q_max)

    return best_q


def _build_single_wall_cup_meshes(spec: Any) -> None:
    n_theta = 72
    wall_t = 0.0012
    n_waves = 42
    z_col = 0.010
    z_b0 = 0.022
    z_b1 = 0.068
    z_rip_top = 0.086

    def r_inner_at(z: float) -> float:
        return CUP_R_BOT_M + (CUP_R_TOP_M - CUP_R_BOT_M) * (z / CUP_HEIGHT_M)

    def r_outer_at(z: float, theta: float) -> float:
        r = r_inner_at(z) + wall_t
        if z_col < z < z_rip_top:
            env = min(1.0, (z - z_col) / 0.004, (z_rip_top - z) / 0.004)
            phase = 1.5 * math.sin(2.0 * math.pi * (z - z_col) / (z_rip_top - z_col))
            r += 0.00075 * env * math.sin(n_waves * theta + phase)
        return r

    def make_strip_mesh(
        name: str,
        rings: list[tuple[float, list[float]]],
        *,
        cap_bottom_z: float | None = None,
        cap_top_z: float | None = None,
    ) -> None:
        verts: list[float] = []
        faces: list[int] = []
        for z_val, radii in rings:
            for i in range(n_theta):
                th = 2.0 * math.pi * i / n_theta
                rv = radii[i]
                verts.extend((rv * math.cos(th), rv * math.sin(th), z_val))
        for r_idx in range(len(rings) - 1):
            row0 = r_idx * n_theta
            row1 = (r_idx + 1) * n_theta
            for i in range(n_theta):
                j = (i + 1) % n_theta
                a, b, c, d = row0 + i, row0 + j, row1 + j, row1 + i
                faces.extend((a, b, c, a, c, d))
        if cap_bottom_z is not None:
            c_idx = len(verts) // 3
            verts.extend((0.0, 0.0, cap_bottom_z))
            for i in range(n_theta):
                j = (i + 1) % n_theta
                faces.extend((c_idx, j, i))
        if cap_top_z is not None:
            c_idx = len(verts) // 3
            verts.extend((0.0, 0.0, cap_top_z))
            last_row = (len(rings) - 1) * n_theta
            for i in range(n_theta):
                j = (i + 1) % n_theta
                faces.extend((c_idx, last_row + i, last_row + j))
        spec.add_mesh(name=name, uservert=verts, userface=faces)

    thetas = [2.0 * math.pi * i / n_theta for i in range(n_theta)]
    z_low = [0.0, 0.005, 0.010, 0.014, 0.018, z_b0]
    make_strip_mesh(
        "cup_outer_low_mesh",
        [(z, [r_outer_at(z, th) for th in thetas]) for z in z_low],
        cap_bottom_z=0.0,
    )
    z_mid = [z_b0 + (z_b1 - z_b0) * k / 10.0 for k in range(11)]
    make_strip_mesh(
        "cup_burgundy_mesh",
        [(z, [r_outer_at(z, th) for th in thetas]) for z in z_mid],
    )
    z_up_outer = [z_b1, 0.072, 0.076, 0.080, 0.084, z_rip_top, 0.089]
    rings_up = [(z, [r_outer_at(z, th) for th in thetas]) for z in z_up_outer]
    for z_lip, r_lip in (
        (0.0902, CUP_R_TOP_M + wall_t + 0.0014),
        (0.0914, CUP_R_TOP_M + wall_t + 0.0012),
        (0.0920, CUP_R_TOP_M + 0.0006),
        (0.0912, CUP_R_TOP_M),
        (0.0895, CUP_R_TOP_M - 0.0002),
    ):
        rings_up.append((z_lip, [r_lip] * n_theta))
    for z_in in (0.060, 0.030, 0.003):
        rings_up.append((z_in, [r_inner_at(z_in)] * n_theta))
    make_strip_mesh("cup_upper_inner_mesh", rings_up, cap_top_z=0.003)


def build_so101_scene_model() -> Any:
    """构建 SO-101 桌面网球+单层纸杯 MuJoCo 模型。"""
    spec = mujoco.MjSpec()
    spec.modelname = "so101_console_sim"
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.timestep = 0.005
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.iterations = 10
    spec.option.ls_iterations = 20
    spec.option.impratio = 10.0

    spec.visual.headlight.diffuse = [0.68, 0.68, 0.68]
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.specular = [0.1, 0.1, 0.1]
    spec.visual.global_.offwidth = 640
    spec.visual.global_.offheight = 480

    spec.add_texture(
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.28, 0.45, 0.65],
        rgb2=[0.06, 0.09, 0.14],
        width=256,
        height=1536,
    )
    spec.add_texture(
        name="groundplane",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.22, 0.28, 0.36],
        rgb2=[0.14, 0.18, 0.24],
        markrgb=[0.75, 0.78, 0.82],
        width=256,
        height=256,
    )
    ground_mat = spec.add_material(
        name="groundplane", texrepeat=[5, 5], texuniform=True, reflectance=0.15
    )
    ground_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"

    spec.add_material(name="table_mat", rgba=[0.86, 0.80, 0.72, 1.0], specular=0.1)
    spec.add_material(name="tennis_mat", rgba=[0.78, 0.92, 0.14, 1.0], roughness=0.85)
    spec.add_material(name="seam_mat", rgba=[0.96, 0.96, 0.96, 1.0], roughness=0.9)
    spec.add_material(name="cup_white_mat", rgba=[0.95, 0.94, 0.91, 1.0], roughness=0.75)
    spec.add_material(name="cup_burgundy_mat", rgba=[0.52, 0.11, 0.14, 1.0], roughness=0.82)

    world = spec.worldbody
    world.add_light(
        pos=[0.4, -0.4, 2.0],
        dir=[-0.2, 0.2, -1.0],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )
    world.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[0, 0, 0.05],
        material="groundplane",
        pos=[0, 0, -0.02],
    )
    world.add_geom(
        name="tabletop",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.45, 0.40, 0.01],
        pos=[0.15, 0.0, -0.01],
        material="table_mat",
        condim=3,
        friction=[0.8, 0.01, 0.001],
    )

    robot_spec = mujoco.MjSpec.from_file(str(SO101_XML_PATH))
    spec.attach(robot_spec, frame=world.add_frame(pos=[0.0, 0.0, 0.0]), prefix="so101_")

    ball = world.add_body(
        name="tennis_ball",
        pos=[DEFAULT_BALL_XY[0], DEFAULT_BALL_XY[1], BALL_RADIUS_M],
    )
    ball.add_freejoint(name="tennis_ball_free")
    ball.add_geom(
        name="tennis_ball_geom",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[BALL_RADIUS_M],
        material="tennis_mat",
        mass=0.056,
        condim=6,
        friction=[1.5, 0.008, 0.002],
        solref=[0.015, 1.0],
    )
    ball.add_geom(
        name="tennis_seam_a",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[BALL_RADIUS_M + 0.0004, 0.0016],
        material="seam_mat",
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
        euler=[0.6, 0.4, 0.0],
    )
    ball.add_geom(
        name="tennis_seam_b",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[BALL_RADIUS_M + 0.0004, 0.0016],
        material="seam_mat",
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
        euler=[-0.6, -0.4, 1.57],
    )

    _build_single_wall_cup_meshes(spec)
    cup = world.add_body(name="cup", pos=[CUP_XY[0], CUP_XY[1], 0.0])
    base_half_h = 0.0015
    base_z_top = 2.0 * base_half_h
    thick = 0.0012
    wall_h = CUP_HEIGHT_M - base_z_top
    tilt = math.atan2(CUP_R_TOP_M - CUP_R_BOT_M, wall_h)
    wall_len = math.hypot(CUP_R_TOP_M - CUP_R_BOT_M, wall_h)
    r_mid = 0.5 * (CUP_R_BOT_M + CUP_R_TOP_M) + thick

    cup.add_geom(
        name="cup_base_col",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[CUP_R_BOT_M + thick, base_half_h],
        pos=[0.0, 0.0, base_half_h],
        group=3,
        rgba=[0.9, 0.9, 0.9, 0.45],
        condim=3,
        friction=[0.8, 0.01, 0.001],
    )
    n_col = 20
    col_w = 2.0 * (CUP_R_TOP_M + thick) * math.tan(math.pi / n_col) * 0.55
    for i in range(n_col):
        ang = 2.0 * math.pi * i / n_col
        cup.add_geom(
            name=f"cup_wall_col_{i}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[thick, col_w, wall_len / 2.0],
            pos=[r_mid * math.cos(ang), r_mid * math.sin(ang), base_z_top + 0.5 * wall_h],
            quat=_quat_z_then_y(ang, -tilt),
            group=3,
            rgba=[0.9, 0.9, 0.9, 0.45],
            condim=3,
            friction=[0.5, 0.005, 0.0005],
        )
    for gname, mname, mat in (
        ("cup_outer_low_vis", "cup_outer_low_mesh", "cup_white_mat"),
        ("cup_burgundy_vis", "cup_burgundy_mesh", "cup_burgundy_mat"),
        ("cup_upper_inner_vis", "cup_upper_inner_mesh", "cup_white_mat"),
    ):
        cup.add_geom(
            name=gname,
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mname,
            material=mat,
            group=2,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )

    world.add_camera(
        name="overview",
        pos=[0.52, -0.42, 0.36],
        xyaxes=[0.66, 0.75, 0.0, -0.34, 0.30, 0.89],
        fovy=45.0,
    )
    return spec.compile()


class MujocoSimEngine:
    """线程安全的后台 MuJoCo 仿真与单腕部/全局离屏相机服务。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._frame_cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._thread: threading.Thread | None = None

        self._model: Any = None
        self._data: Any = None
        self._act_ids: tuple[int, ...] = ()
        self._qpos_adrs: tuple[int, ...] = ()
        self._arm_dof_indices: tuple[int, ...] = ()
        self._q_min: Any = None
        self._q_max: Any = None
        self._ee_site_id: int = -1
        self._ball_body_id: int = -1
        self._ball_qpos_adr: int = -1
        self._cup_body_id: int = -1
        self._fixed_jaw_id: int = -1
        self._moving_jaw_id: int = -1

        self._init_error: str | None = None
        self._running_demo: bool = False
        self._loop_demo: bool = True
        self._wrist_roll_deg: float = -90.0
        self._ball_xy: tuple[float, float] = DEFAULT_BALL_XY
        self._rng_seed: int = 0
        self._phase: str = "就绪"
        self._schedule: list[tuple[float, float, Any, Any, float, float, str]] = []
        self._target_ctrl: list[float] = [0.0, -0.65, 0.85, 0.75, -math.pi / 2.0, GRIP_OPEN_RAD]

        self._frames: dict[str, bytes] = {}
        self._frame_seq: int = 0
        self._last_demand_ts: float = 0.0
        self._render_width: int = 480
        self._render_height: int = 360

    @property
    def available(self) -> bool:
        return MUJOCO_AVAILABLE and SO101_XML_PATH.is_file()

    def ensure_started(self) -> None:
        if not self.available:
            raise RuntimeError("MuJoCo 或 SO-101 模型未就绪")
        with self._lock:
            self._last_demand_ts = time.monotonic()
            if self._thread is None or not self._thread.is_alive():
                self._stop_event.clear()
                self._init_error = None
                self._ready_event = threading.Event()
                self._thread = threading.Thread(
                    target=self._run_loop, args=(self._ready_event,), daemon=True, name="mujoco-sim"
                )
                self._thread.start()
            ready = self._ready_event
        if not ready.wait(timeout=15.0):
            raise RuntimeError("MuJoCo 仿真初始化超时")
        with self._lock:
            if self._init_error:
                raise RuntimeError(self._init_error)
            if self._model is None or self._data is None or len(self._qpos_adrs) < 6:
                raise RuntimeError("MuJoCo 仿真尚未就绪")

    def shutdown(self) -> None:
        self._stop_event.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=3.0)
        self._thread = None
        self._ready_event.clear()

    def _home_q(self) -> list[float]:
        return [0.0, -0.65, 0.85, 0.75, math.radians(self._wrist_roll_deg), GRIP_OPEN_RAD]

    def _reset_state_locked(self) -> None:
        mujoco.mj_resetData(self._model, self._data)
        q0 = self._home_q()
        for adr, val in zip(self._qpos_adrs, q0):
            self._data.qpos[adr] = val
        for aid, val in zip(self._act_ids, q0):
            self._data.ctrl[aid] = val
        self._target_ctrl = list(q0)
        self._data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3] = [
            self._ball_xy[0],
            self._ball_xy[1],
            BALL_RADIUS_M,
        ]
        self._data.qpos[self._ball_qpos_adr + 3 : self._ball_qpos_adr + 7] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(self._model, self._data)

    def _plan_demo_locked(self) -> None:
        ball_p = self._data.xpos[self._ball_body_id].copy()
        cup_p = self._data.xpos[self._cup_body_id].copy()
        q_cur = np.array([float(self._data.qpos[a]) for a in self._qpos_adrs[:5]], dtype=np.float64)
        g_cur = float(self._data.qpos[self._qpos_adrs[5]])
        wr = math.radians(self._wrist_roll_deg)
        q_home = np.array([0.0, -0.65, 0.85, 0.75, wr], dtype=np.float64)

        q_min_l = self._q_min.copy()
        q_max_l = self._q_max.copy()
        q_min_l[4] = wr - 1e-4
        q_max_l[4] = wr + 1e-4

        def ik(
            pos: Sequence[float],
            q_seed: Any,
            app: Sequence[float] = (0.0, 0.0, -1.0),
            ori_tol: float = 0.05,
        ) -> Any:
            return _solve_site_ik(
                self._model,
                self._ee_site_id,
                self._qpos_adrs[:5],
                self._arm_dof_indices,
                q_min_l,
                q_max_l,
                pos,
                q_seed=q_seed,
                q_posture=q_home,
                approach_dir_world=app,
                ori_tol_rad=ori_tol,
            )

        bx, by = float(ball_p[0]), float(ball_p[1])
        cx, cy = float(cup_p[0]), float(cup_p[1])

        q_probe = ik([bx, by, 0.026], q_home)
        fk = mujoco.MjData(self._model)
        fk.qpos[:] = self._model.qpos0
        fk.qpos[list(self._qpos_adrs[:5])] = q_probe
        fk.qpos[self._qpos_adrs[5]] = GRIP_OPEN_RAD
        mujoco.mj_kinematics(self._model, fk)
        off_open = 0.5 * (fk.geom_xpos[self._fixed_jaw_id] + fk.geom_xpos[self._moving_jaw_id]) - fk.site_xpos[self._ee_site_id]
        fk.qpos[self._qpos_adrs[5]] = 0.55
        mujoco.mj_kinematics(self._model, fk)
        off_closed = 0.5 * (fk.geom_xpos[self._fixed_jaw_id] + fk.geom_xpos[self._moving_jaw_id]) - fk.site_xpos[self._ee_site_id]

        rb = max(1e-6, math.hypot(bx, by))
        ux, uy = bx / rb, by / rb
        gx, gy = bx - 0.70 * float(off_open[0]), by - 0.70 * float(off_open[1])

        rc = max(1e-6, math.hypot(cx, cy))
        cux, cuy = cx / rc, cy / rc
        dx, dy = cx - float(off_closed[0]), cy - float(off_closed[1])

        q_pre = ik([gx, gy, 0.115], q_cur)
        q_grasp = ik([gx, gy, 0.022], q_pre)
        q_lift = ik([gx, gy, 0.145], q_grasp, app=(0.35 * ux, 0.35 * uy, -1.0), ori_tol=0.15)
        q_over = ik([dx, dy, 0.145], q_lift, app=(0.35 * cux, 0.35 * cuy, -1.0), ori_tol=0.15)
        q_drop = ik([dx, dy, 0.118], q_over, app=(0.0, 0.0, -1.0), ori_tol=0.06)

        segs = [
            (0.4, q_cur, q_cur, g_cur, GRIP_OPEN_RAD, "1. 准备张开夹爪"),
            (1.1, q_cur, q_pre, GRIP_OPEN_RAD, GRIP_OPEN_RAD, "2. 移至网球上方"),
            (1.0, q_pre, q_grasp, GRIP_OPEN_RAD, GRIP_OPEN_RAD, "3. 垂直下降对准"),
            (0.8, q_grasp, q_grasp, GRIP_OPEN_RAD, GRIP_CLOSE_RAD, "4. 闭合夹取网球"),
            (1.2, q_grasp, q_lift, GRIP_CLOSE_RAD, GRIP_CLOSE_RAD, "5. 提球越过杯沿"),
            (1.4, q_lift, q_over, GRIP_CLOSE_RAD, GRIP_CLOSE_RAD, "6. 平移至杯口上方"),
            (0.9, q_over, q_drop, GRIP_CLOSE_RAD, GRIP_CLOSE_RAD, "7. 降入杯口上方"),
            (0.6, q_drop, q_drop, GRIP_CLOSE_RAD, GRIP_OPEN_RAD, "8. 松爪落入纸杯"),
            (0.9, q_drop, q_over, GRIP_OPEN_RAD, GRIP_OPEN_RAD, "9. 垂直抬起退回"),
            (1.0, q_over, q_home, GRIP_OPEN_RAD, GRIP_OPEN_RAD, "10. 返回安全归位"),
        ]
        t0 = float(self._data.time)
        self._schedule = []
        for dur, qa, qb, ga, gb, lbl in segs:
            self._schedule.append((t0, t0 + dur, qa, qb, ga, gb, lbl))
            t0 += dur

    def _encode_jpeg(self, rgb: Any) -> bytes:
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="JPEG", quality=82)
        return buf.getvalue()

    def _run_loop(self, ready: threading.Event) -> None:
        renderer = None
        try:
            model = build_so101_scene_model()
            data = mujoco.MjData(model)
            renderer = mujoco.Renderer(model, height=self._render_height, width=self._render_width)
            with self._lock:
                self._model = model
                self._data = data
                self._act_ids = tuple(int(model.actuator(f"so101_{n}").id) for n, _, _ in JOINT_SPECS)
                self._qpos_adrs = tuple(int(model.joint(f"so101_{n}").qposadr[0]) for n, _, _ in JOINT_SPECS)
                self._arm_dof_indices = tuple(int(model.joint(f"so101_{n}").dofadr[0]) for n, _, _ in JOINT_SPECS[:5])
                self._q_min = np.array([lo for _, lo, _ in JOINT_SPECS[:5]], dtype=np.float64)
                self._q_max = np.array([hi for _, _, hi in JOINT_SPECS[:5]], dtype=np.float64)
                self._ee_site_id = int(model.site("so101_gripperframe").id)
                self._ball_body_id = int(model.body("tennis_ball").id)
                self._ball_qpos_adr = int(model.joint("tennis_ball_free").qposadr[0])
                self._cup_body_id = int(model.body("cup").id)
                self._fixed_jaw_id = int(model.geom("so101_fixed_jaw_sph_tip1").id)
                self._moving_jaw_id = int(model.geom("so101_moving_jaw_sph_tip1").id)
                self._reset_state_locked()
        except Exception as exc:
            logger.exception("MuJoCo 仿真线程初始化失败")
            with self._lock:
                self._init_error = f"MuJoCo 初始化失败: {exc}"
            ready.set()
            return
        ready.set()

        step_dt = float(self._model.opt.timestep)
        render_interval = 1.0 / 30.0
        last_render = 0.0
        try:
            while not self._stop_event.is_set():
                loop_start = time.monotonic()
                with self._lock:
                    # 保持后台常驻步进与渲染，切换标签页零延迟无闪烁
                    if False:
                        idle_sleep = True
                    else:
                        idle_sleep = False
                        # Step ~20ms of simulation time (4 steps of 5ms) per tick.
                        for _ in range(4):
                            if self._running_demo:
                                now_t = float(self._data.time)
                                if self._loop_demo and self._schedule and now_t > self._schedule[-1][1] + 1.5:
                                    self._reset_state_locked()
                                    self._plan_demo_locked()
                                    now_t = float(self._data.time)
                                chosen = next((s for s in self._schedule if now_t <= s[1]), None)
                                if chosen is not None:
                                    t0, t1, qa, qb, ga, gb, lbl = chosen
                                    u = min(1.0, max(0.0, (now_t - t0) / max(1e-6, t1 - t0)))
                                    alpha = 0.5 * (1.0 - math.cos(math.pi * u))
                                    q_arm = (1.0 - alpha) * qa + alpha * qb
                                    grip = (1.0 - alpha) * ga + alpha * gb
                                    self._target_ctrl = [float(x) for x in q_arm] + [float(grip)]
                                    self._phase = lbl
                                elif self._schedule:
                                    _, _, _, q_end, _, g_end, _ = self._schedule[-1]
                                    self._target_ctrl = [float(x) for x in q_end] + [float(g_end)]
                                    self._phase = "已完成放入"
                            for aid, val in zip(self._act_ids, self._target_ctrl):
                                self._data.ctrl[aid] = val
                            mujoco.mj_step(self._model, self._data)

                        if loop_start - last_render >= render_interval or self._frame_seq == 0:
                            last_render = loop_start
                            renderer.update_scene(self._data, camera="so101_wrist_cam")
                            wrist_jpg = self._encode_jpeg(renderer.render())
                            renderer.update_scene(self._data, camera="overview")
                            over_jpg = self._encode_jpeg(renderer.render())
                            self._frames["wrist"] = wrist_jpg
                            self._frames["overview"] = over_jpg
                            self._frame_seq += 1
                            self._frame_cond.notify_all()

                if idle_sleep:
                    time.sleep(0.1)
                else:
                    elapsed = time.monotonic() - loop_start
                    rem = (4 * step_dt) - elapsed
                    if rem > 0.001:
                        time.sleep(rem)
        finally:
            if renderer is not None:
                try:
                    renderer.close()
                except Exception:
                    pass

    def _status_locked(self) -> dict[str, Any]:
        q_meas = [float(self._data.qpos[a]) for a in self._qpos_adrs]
        ticks = rad_to_ticks(q_meas)
        pose = kinematics.fk_ticks(ticks)
        bp = self._data.xpos[self._ball_body_id].copy()
        cp = self._data.xpos[self._cup_body_id].copy()
        xy_dist = float(np.linalg.norm(bp[:2] - cp[:2]))
        in_cup = xy_dist < (CUP_R_TOP_M - 0.005) and 0.020 < float(bp[2]) < (CUP_HEIGHT_M + 0.005)
        g_tick = ticks[6]
        return {
            "available": True,
            "running_demo": self._running_demo,
            "loop_demo": self._loop_demo,
            "phase": self._phase,
            "wrist_roll_deg": self._wrist_roll_deg,
            "sim_time": round(float(self._data.time), 2),
            "ticks": {str(k): v for k, v in ticks.items()},
            "joints_rad": [round(x, 4) for x in q_meas],
            "pose": pose,
            "holding": GRIPPER_HOLD_MIN <= g_tick <= GRIPPER_HOLD_MAX,
            "ball_in_cup": in_cup,
            "ball_xyz": [round(float(bp[0]), 4), round(float(bp[1]), 4), round(float(bp[2]), 4)],
            "cup_xyz": [round(float(cp[0]), 4), round(float(cp[1]), 4), round(float(cp[2]), 4)],
            "xy_error_mm": round(xy_dist * 1000.0, 1),
        }

    def status(self) -> dict[str, Any]:
        if not self.available:
            return {"available": False, "error": "MuJoCo 未安装或模型缺失"}
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            return self._status_locked()

    def start_demo(
        self,
        *,
        randomize_ball: bool = False,
        wrist_roll_deg: float | None = None,
        loop_demo: bool | None = None,
    ) -> dict[str, Any]:
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            if wrist_roll_deg is not None:
                self._wrist_roll_deg = float(wrist_roll_deg)
            if loop_demo is not None:
                self._loop_demo = bool(loop_demo)
            if randomize_ball:
                self._rng_seed += 1
                rng = np.random.default_rng(self._rng_seed)
                self._ball_xy = (
                    float(rng.uniform(0.20, 0.24)),
                    float(rng.uniform(-0.11, -0.05)),
                )
            else:
                self._ball_xy = DEFAULT_BALL_XY
            self._reset_state_locked()
            self._plan_demo_locked()
            self._running_demo = True
            return self._status_locked()

    def stop_demo(self) -> dict[str, Any]:
        self.ensure_started()
        with self._lock:
            self._running_demo = False
            self._phase = "已停止（手动模式）"
            return self._status_locked()

    def reset(
        self,
        *,
        randomize_ball: bool = False,
        wrist_roll_deg: float | None = None,
    ) -> dict[str, Any]:
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            if wrist_roll_deg is not None:
                self._wrist_roll_deg = float(wrist_roll_deg)
            if randomize_ball:
                self._rng_seed += 1
                rng = np.random.default_rng(self._rng_seed)
                self._ball_xy = (
                    float(rng.uniform(0.20, 0.24)),
                    float(rng.uniform(-0.11, -0.05)),
                )
            else:
                self._ball_xy = DEFAULT_BALL_XY
            self._running_demo = False
            self._phase = "已重置"
            self._reset_state_locked()
            return self._status_locked()

    def set_target_ticks(self, target_ticks: dict[int, int]) -> dict[str, Any]:
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            self._running_demo = False
            self._phase = "手动控制"
            cur_ticks = rad_to_ticks([float(self._data.qpos[a]) for a in self._qpos_adrs])
            cur_ticks.update({int(k): int(v) for k, v in target_ticks.items() if 1 <= int(k) <= 6})
            self._target_ctrl = ticks_to_rad(cur_ticks)
            return self._status_locked()

    def snapshot_ticks(self) -> dict[int, int]:
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            return rad_to_ticks([float(self._data.qpos[a]) for a in self._qpos_adrs])

    def move_to_ticks_blocking(self, target_ticks: dict[int, int], duration_s: float = 0.6) -> dict[int, int]:
        """平滑移动到目标刻度，供 VLM Agent Dry-Run 闭环调用。"""
        self.ensure_started()
        with self._lock:
            self._last_demand_ts = time.monotonic()
            self._running_demo = False
            self._phase = "Agent 视觉闭环控制"
            cur_ticks = rad_to_ticks([float(self._data.qpos[a]) for a in self._qpos_adrs])
            merged = dict(cur_ticks)
            merged.update({int(k): int(v) for k, v in target_ticks.items() if 1 <= int(k) <= 6})
            q_start = list(self._target_ctrl)
            q_end = ticks_to_rad(merged)
        steps = max(4, int(duration_s / 0.04))
        for i in range(1, steps + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * i / steps))
            with self._lock:
                self._last_demand_ts = time.monotonic()
                self._target_ctrl = [
                    (1.0 - alpha) * a + alpha * b for a, b in zip(q_start, q_end)
                ]
            time.sleep(duration_s / steps)
        time.sleep(0.12)
        return self.snapshot_ticks()

    def get_jpeg(self, camera: str = "wrist", after_seq: int = 0, timeout_s: float = 3.0) -> bytes:
        self.ensure_started()
        cam_key = "overview" if camera == "overview" else "wrist"
        deadline = time.monotonic() + timeout_s
        with self._lock:
            self._last_demand_ts = time.monotonic()
            while (cam_key not in self._frames) or (after_seq > 0 and self._frame_seq <= after_seq):
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                self._frame_cond.wait(timeout=rem)
            data = self._frames.get(cam_key)
        if not data:
            raise RuntimeError(f"MuJoCo 相机 {cam_key} 暂未出图")
        return data

    def iter_mjpeg(self, camera: str = "wrist") -> Iterator[bytes]:
        self.ensure_started()
        cam_key = "overview" if camera == "overview" else "wrist"
        last_seq = 0
        while not self._stop_event.is_set():
            with self._lock:
                self._last_demand_ts = time.monotonic()
                if self._frame_seq <= last_seq:
                    self._frame_cond.wait(timeout=0.5)
                frame = self._frames.get(cam_key)
                seq = self._frame_seq
            if frame and seq != last_seq:
                last_seq = seq
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                    + frame
                    + b"\r\n"
                )


mujoco_sim = MujocoSimEngine()
