"""通用 RGB-D 3D 几何感知模块（纯 NumPy + Pillow，零特定物体过拟合）。

核心能力（阶段 1）：
- 从现有标定单应矩阵导出扫描位针孔内参 (fx, fy, cx, cy) 与 6-DoF 相机位姿 (R_c2b, t_c2b)；
- 深度尺度自校验（防 0.1mm vs 1.0mm 数量级错配）；
- 扫描位任意像素 3D 探针（距离、基坐标系 XYZ、距桌面高度）；
- 目标物体通用 3D 实测（真实顶高 height_mm、PCA 短/长边宽度 width_mm/length_mm、3D 质心）；
- 容器口沿通用 3D 实测（rim_height_mm、口沿外径与中心），遇透明表面深度空洞自动标记 reliable=False 触发无感降级；
- 轻量深度伪彩预览图渲染（纯 NumPy + Pillow）。
"""
from __future__ import annotations

import io
import math
import threading
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any

import numpy as np
from PIL import Image

from so101.domain.handeye import eval_table_z, pixel_to_robot_xy
from so101.hardware.depth_cam import DepthFrame

# D405 近距有效深度范围（mm）：<65mm 为双目近距盲区，>750mm 超出桌面工作区
DEPTH_MIN_VALID_MM = 65.0
DEPTH_MAX_VALID_MM = 750.0
MIN_RELIABLE_VALID_RATIO = 0.35

_CACHE_LOCK = threading.Lock()
_GEOM_CACHE: OrderedDict[tuple[Any, ...], ScanDepthGeometry] = OrderedDict()
_SCALE_CACHE: OrderedDict[tuple[Any, ...], float] = OrderedDict()
_MAX_CACHE_ENTRIES = 16


@dataclass(frozen=True)
class ScanDepthGeometry:
    """扫描位相机针孔内参与基坐标系位姿（6-DoF 标定直读真实 K/D/T_wc；旧版由单应矩阵反解）。"""

    fx: float
    fy: float
    cx: float
    cy: float
    img_w: float
    img_h: float
    r_c2b: np.ndarray  # (3, 3) 相机坐标系 -> 机器人基坐标系
    c_base: np.ndarray  # (3,) 相机光心在机器人基坐标系的位置 (mm)
    z_table: float
    table_plane: list[float] | None
    dist_coeffs: tuple[float, ...] | None = None
    depth_z_bias_mm: float = 0.0
    physical_table_plane: list[float] | None = None


def build_scan_depth_geometry(calib: dict[str, Any] | None) -> ScanDepthGeometry | None:
    """构建扫描位 3D 反投影几何参数：6-DoF 标定优先直读真实内参/外参，旧 5 点标定保持原反解路径。"""
    if not isinstance(calib, dict):
        return None
    # 6-DoF 标定直通路径：直接使用标定得到的真实 K、D、T_wrist_cam 与 D405 Z 偏置，零焦距猜测误差
    if (
        calib.get("version") == "v2_6dof"
        and isinstance(calib.get("camera_matrix"), list)
        and isinstance(calib.get("cam_in_ee_tf"), list)
    ):
        try:
            K = np.asarray(calib["camera_matrix"], dtype=np.float64).reshape(3, 3)
            t_w_c = np.asarray(calib["cam_in_ee_tf"], dtype=np.float64).reshape(4, 4)
            img_w = float(calib.get("image_width") or 640.0)
            img_h = float(calib.get("image_height") or 480.0)
            raw_st = calib.get("scan_ticks")
            if (
                np.all(np.isfinite(K))
                and np.all(np.isfinite(t_w_c))
                and isinstance(raw_st, dict)
                and len(raw_st) >= 5
            ):
                scan_ticks = {int(k): int(v) for k, v in raw_st.items()}
                t_b_w = _wrist_tf_mm(scan_ticks)
                t_b_c = t_b_w @ t_w_c
                table_plane = calib.get("table_plane") if isinstance(calib.get("table_plane"), list) else None
                phys_plane = (
                    calib.get("physical_table_plane")
                    if isinstance(calib.get("physical_table_plane"), list)
                    else (calib.get("board_plane_base") if isinstance(calib.get("board_plane_base"), list) else table_plane)
                )
                z_table = float(calib.get("surface_z_mm") or 0.0)
                if phys_plane is not None and len(phys_plane) == 3:
                    z_phys_center = float(phys_plane[0]) * 225.0 + float(phys_plane[2])
                else:
                    z_phys_center = z_table
                raw_d = calib.get("dist_coeffs")
                dist_t = tuple(float(v) for v in raw_d[:5]) if isinstance(raw_d, list) and raw_d else None
                depth_bias = float(calib.get("depth_z_bias_mm") or 0.0)
                return ScanDepthGeometry(
                    fx=float(K[0, 0]),
                    fy=float(K[1, 1]),
                    cx=float(K[0, 2]),
                    cy=float(K[1, 2]),
                    img_w=img_w,
                    img_h=img_h,
                    r_c2b=t_b_c[:3, :3].copy(),
                    c_base=t_b_c[:3, 3].copy(),
                    z_table=z_phys_center,
                    table_plane=table_plane,
                    dist_coeffs=dist_t,
                    depth_z_bias_mm=depth_bias,
                    physical_table_plane=phys_plane,
                )
        except Exception:
            pass

    if not calib.get("homography"):
        return None
    try:
        h_p2w = np.asarray(calib["homography"], dtype=np.float64).reshape(3, 3)
        img_w = float(calib.get("image_width") or 640.0)
        img_h = float(calib.get("image_height") or 480.0)
        if img_w < 80.0 or img_h < 60.0:
            return None
        cx, cy = img_w * 0.5, img_h * 0.5
        z_table = float(calib.get("surface_z_mm") or 0.0)
        table_plane = calib.get("table_plane") if isinstance(calib.get("table_plane"), list) else None

        # 获取 URDF 扫描位相机高度先验 dz_prior
        dz_prior = 215.0
        raw_st = calib.get("scan_ticks")
        if isinstance(raw_st, dict) and raw_st:
            try:
                from so101.kinematics.fk import wrist_camera_pos_mm

                scan_ticks = {int(k): int(v) for k, v in raw_st.items()}
                _, _, zc_urdf = wrist_camera_pos_mm(scan_ticks)
                if float(zc_urdf) - z_table > 50.0:
                    dz_prior = float(zc_urdf) - z_table
            except Exception:
                pass

        cache_key = (
            tuple(round(float(v), 9) for v in h_p2w.ravel()),
            round(img_w, 2),
            round(img_h, 2),
            round(z_table, 3),
            tuple(round(float(v), 8) for v in table_plane) if table_plane else None,
            round(dz_prior, 3),
        )
        with _CACHE_LOCK:
            cached_geom = _GEOM_CACHE.get(cache_key)
            if cached_geom is not None:
                _GEOM_CACHE.move_to_end(cache_key)
                return cached_geom

        h_w2p = np.linalg.inv(h_p2w)

        # 用图像中心在桌面上的投影点校验相机前方符号（Z_cam > 0）
        x_mid, y_mid = pixel_to_robot_xy(h_p2w, cx, cy)
        mid_vec = np.array([x_mid, y_mid, 1.0], dtype=np.float64)

        f = img_w * 0.65
        r_mat: np.ndarray | None = None
        c_est: np.ndarray | None = None
        for _ in range(4):
            k_inv = np.array(
                [[1.0 / f, 0.0, -cx / f], [0.0, 1.0 / f, -cy / f], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            b_mat = k_inv @ h_w2p
            n1 = float(np.linalg.norm(b_mat[:, 0]))
            n2 = float(np.linalg.norm(b_mat[:, 1]))
            if n1 < 1e-12 or n2 < 1e-12:
                return None
            ratio = n1 / n2
            if not (0.78 <= ratio <= 1.28):
                return None
            s = 0.5 * (n1 + n2)
            # 确保图像中心对应的桌面点落在相机正前方 (z_cam > 0)
            if float((b_mat @ mid_vec)[2]) < 0.0:
                s = -s
            r1 = b_mat[:, 0] / s
            r2 = b_mat[:, 1] / s
            t_vec = b_mat[:, 2] / s
            cos_orth = abs(float(np.dot(r1, r2)) / max(1e-12, float(np.linalg.norm(r1) * np.linalg.norm(r2))))
            if cos_orth > 0.22:
                return None
            r3 = np.cross(r1, r2)
            u_m, _, vt_m = np.linalg.svd(np.column_stack([r1, r2, r3]))
            r_cur = u_m @ vt_m
            if float(np.linalg.det(r_cur)) < 0.0:
                r_cur[:, 2] *= -1.0
            c_cur = -r_cur.T @ t_vec
            dz_cur = abs(float(c_cur[2]))
            if dz_cur < 25.0:
                return None
            r_mat = r_cur
            c_est = c_cur
            f_next = max(img_w * 0.35, min(img_w * 1.65, f * (dz_prior / dz_cur)))
            if abs(f_next - f) < 0.4:
                f = f_next
                break
            f = f_next

        if r_mat is None or c_est is None or not np.all(np.isfinite(c_est)):
            return None

        # 确保光心 Z 在桌面上方（c_est[2] > 0）；若法向翻转则调整基座 Z 轴方向
        r_c2b = r_mat.T.copy()
        c_base = np.array([float(c_est[0]), float(c_est[1]), z_table + float(c_est[2])], dtype=np.float64)
        if float(c_est[2]) < 0.0:
            r_c2b[2, :] *= -1.0
            c_base[2] = z_table + abs(float(c_est[2]))

        geom_out = ScanDepthGeometry(
            fx=float(f),
            fy=float(f),
            cx=float(cx),
            cy=float(cy),
            img_w=img_w,
            img_h=img_h,
            r_c2b=r_c2b,
            c_base=c_base,
            z_table=z_table,
            table_plane=table_plane,
        )
        with _CACHE_LOCK:
            _GEOM_CACHE[cache_key] = geom_out
            _GEOM_CACHE.move_to_end(cache_key)
            while len(_GEOM_CACHE) > _MAX_CACHE_ENTRIES:
                _GEOM_CACHE.popitem(last=False)
        return geom_out
    except Exception:
        return None


def verify_depth_scale_mm(
    depth_u16: np.ndarray,
    nominal_scale_mm: float,
    calib: dict[str, Any] | None = None,
    *,
    expected_dz_mm: float | None = None,
) -> float:
    """结合已知相机距桌高度对 Z16 深度单位做数量级自校验（防 0.1mm vs 1.0mm 误配，同时支持扫描位与悬停位）。"""
    scale = float(nominal_scale_mm) if nominal_scale_mm > 0 else 1.0
    if depth_u16.size == 0:
        return scale
    if expected_dz_mm is not None and math.isfinite(float(expected_dz_mm)):
        expected_dz = float(expected_dz_mm)
    else:
        if calib is None:
            return scale
        geom = build_scan_depth_geometry(calib)
        if geom is None:
            return scale
        expected_dz = float(geom.c_base[2] - geom.z_table)
    if expected_dz < 60.0 or expected_dz > 550.0:
        return scale
    h, w = depth_u16.shape
    patch = depth_u16[int(h * 0.25) : int(h * 0.75), int(w * 0.25) : int(w * 0.75)]
    ph, pw = patch.shape
    sample_sig = patch[:: max(1, ph // 5), :: max(1, pw // 5)].tobytes() if ph > 0 and pw > 0 else b""
    scale_key = (
        int(depth_u16.ctypes.data),
        (int(h), int(w)),
        round(scale, 6),
        round(expected_dz, 2),
        sample_sig,
    )
    with _CACHE_LOCK:
        cached_scale = _SCALE_CACHE.get(scale_key)
        if cached_scale is not None:
            _SCALE_CACHE.move_to_end(scale_key)
            return cached_scale

    valid = patch[patch > 0]
    if valid.size < 50:
        return scale
    med_raw = float(np.median(valid))
    med_mm = med_raw * scale
    out_scale = scale
    # 若与预期距离相差超过 4 倍，尝试 0.1 / 1.0 常见尺度并选最接近者
    if med_mm < expected_dz * 0.25 or med_mm > expected_dz * 4.0:
        cand_scales = (0.1, 1.0)
        best = min(cand_scales, key=lambda s: abs(math.log(max(1e-3, (med_raw * s) / expected_dz))))
        if expected_dz * 0.35 <= med_raw * best <= expected_dz * 3.0:
            out_scale = best
    with _CACHE_LOCK:
        _SCALE_CACHE[scale_key] = out_scale
        _SCALE_CACHE.move_to_end(scale_key)
        while len(_SCALE_CACHE) > _MAX_CACHE_ENTRIES:
            _SCALE_CACHE.popitem(last=False)
    return out_scale


def _project_roi_to_base(
    depth_frame: DepthFrame,
    geom: ScanDepthGeometry,
    u_px_min: int,
    u_px_max: int,
    v_px_min: int,
    v_px_max: int,
    *,
    scale_mm: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """将深度图局部矩形区域的有效像素反投影到机器人基坐标系 (N, 3)，返回 (xyz, u_arr, v_arr, valid_ratio)。"""
    dh, dw = depth_frame.depth_u16.shape
    x0 = max(0, min(dw - 1, int(u_px_min)))
    x1 = max(x0 + 1, min(dw, int(u_px_max)))
    y0 = max(0, min(dh - 1, int(v_px_min)))
    y1 = max(y0 + 1, min(dh, int(v_px_max)))

    patch_u16 = depth_frame.depth_u16[y0:y1, x0:x1]
    total_px = max(1, int(patch_u16.size))
    d_mm = patch_u16.astype(np.float64) * float(scale_mm)
    mask = (d_mm >= DEPTH_MIN_VALID_MM) & (d_mm <= DEPTH_MAX_VALID_MM)
    valid_cnt = int(np.count_nonzero(mask))
    valid_ratio = valid_cnt / float(total_px)
    if valid_cnt == 0:
        return np.empty((0, 3), dtype=np.float64), np.empty(0), np.empty(0), 0.0

    vs, us = np.nonzero(mask)
    # 若深度分辨率与标定图像分辨率不同，按比例映射回标定像素坐标系
    sx = geom.img_w / float(dw)
    sy = geom.img_h / float(dh)
    u_cal = (us.astype(np.float64) + x0) * sx
    v_cal = (vs.astype(np.float64) + y0) * sy
    z_c = d_mm[mask] + float(geom.depth_z_bias_mm or 0.0)
    if geom.dist_coeffs is not None and any(abs(c) > 1e-7 for c in geom.dist_coeffs):
        from so101.domain.handeye_6dof import get_undistorted_ray_lut

        iw = max(1, int(round(geom.img_w)))
        ih = max(1, int(round(geom.img_h)))
        k_mat = np.array(
            [[geom.fx, 0.0, geom.cx], [0.0, geom.fy, geom.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        xn_lut, yn_lut = get_undistorted_ray_lut(k_mat, geom.dist_coeffs, iw, ih)
        ui = np.clip(np.round(u_cal).astype(np.int32), 0, iw - 1)
        vi = np.clip(np.round(v_cal).astype(np.int32), 0, ih - 1)
        x_c = xn_lut[vi, ui] * z_c
        y_c = yn_lut[vi, ui] * z_c
    else:
        x_c = (u_cal - geom.cx) * z_c / geom.fx
        y_c = (v_cal - geom.cy) * z_c / geom.fy
    p_cam = np.column_stack([x_c, y_c, z_c])
    xyz_base = (p_cam @ geom.r_c2b.T) + geom.c_base
    return xyz_base, u_cal, v_cal, valid_ratio


def _scan_ticks_from_calib(calib: dict[str, Any] | None) -> dict[int, int] | None:
    if not isinstance(calib, dict):
        return None
    raw_st = calib.get("scan_ticks")
    if not isinstance(raw_st, dict) or not raw_st:
        return None
    try:
        return {int(k): int(v) for k, v in raw_st.items()}
    except Exception:
        return None


def filter_robot_self_points(
    xyz_base: np.ndarray,
    ticks: dict[int, int] | None,
    *,
    is_hover: bool = False,
) -> np.ndarray:
    """基于机械臂正运动学 (FK) 剔除落入腕部与夹爪包络内的自身点云（返回保留布尔掩膜）。

    - 在腕部坐标系 (wrist_roll_follower) 中，夹爪定爪、动爪、6 号舵机与线缆始终位于
      x_w∈[-75, +135]mm、y_w∈[-65, +85]mm、z_w >= tip_z_mm - 14mm 范围内；
    - 悬停模式 (is_hover=True) 额外剔除基坐标系下高于指尖 (z_base >= tip_z - 6mm) 的点，
      杜绝张开的黑爪尖被误识别为前景物体、中空容器或空中障碍物。
    """
    n = int(xyz_base.shape[0])
    if n == 0 or not ticks:
        return np.ones(n, dtype=bool)
    try:
        from so101.kinematics.fk import estimate_jaw_opening_mm, fk_ticks
        from so101.kinematics.gripper import get_end_effector_calib

        t_b_w = _wrist_tf_mm(ticks)
        r_b_w = t_b_w[:3, :3]
        p_w_origin = t_b_w[:3, 3]
        # 转换到腕部局部坐标系: p_w = R_b_w^T @ (p_base - t_b_w)
        p_w = (xyz_base - p_w_origin) @ r_b_w

        ee_cal = get_end_effector_calib()
        tip_z_local = float(ee_cal.get("tip_z_mm", -98.0))
        # 按当前 6 号舵机实际张口动态计算动爪包络，且仅在指尖下方留 6mm 裕量，
        # 严禁向下多切 34mm 把悬停正下方高大物体（如网球/水杯）的上半部分误裁掉
        live_open_mm = estimate_jaw_opening_mm(ticks.get(6, ee_cal.get("open_tick", 2850)))
        jaw_x_max = max(55.0, min(140.0, live_open_mm + 26.0))
        z_below_margin = 6.0 if is_hover else 14.0
        # 水平包络完整覆盖腕部支架、6 号舵机及走线（防悬停深度图把黑腕部/线缆漏检成 80+mm 假高物体），
        # 垂直下界仅低于指尖 6mm，绝不裁切正下方高大物体顶面
        in_gripper_box = (
            (p_w[:, 0] >= -85.0)
            & (p_w[:, 0] <= jaw_x_max)
            & (p_w[:, 1] >= -75.0)
            & (p_w[:, 1] <= 90.0)
            & (p_w[:, 2] >= tip_z_local - z_below_margin)
            & (p_w[:, 2] <= 125.0)
        )
        keep = ~in_gripper_box
        if is_hover:
            tip_z_base = float(fk_ticks(ticks)["z_mm"])
            keep &= xyz_base[:, 2] <= (tip_z_base - 6.0)
        return keep
    except Exception:
        return np.ones(n, dtype=bool)


def _relative_heights_mm(xyz_base: np.ndarray, geom: ScanDepthGeometry) -> np.ndarray:
    """计算基坐标系点云相对真实物理桌面平面的高度 h_mm（6-DoF 下排除机械臂重力下垂干扰）。"""
    if xyz_base.shape[0] == 0:
        return np.empty(0, dtype=np.float64)
    plane = geom.physical_table_plane if (geom.physical_table_plane is not None and len(geom.physical_table_plane) == 3) else geom.table_plane
    if plane is not None and len(plane) == 3:
        a, b, c = float(plane[0]), float(plane[1]), float(plane[2])
        table_z = a * xyz_base[:, 0] + b * xyz_base[:, 1] + c
    else:
        table_z = np.full(xyz_base.shape[0], geom.z_table, dtype=np.float64)
    return xyz_base[:, 2] - table_z


def _estimate_table_bias_from_h(
    h_raw: np.ndarray,
    *,
    band_low_mm: float = -28.0,
    band_high_mm: float = 22.0,
    max_abs_bias_mm: float = 24.0,
) -> float:
    """用标定桌面带内中位数估计 Z 漂移：天然抗 D405 远端 15% 负拖尾噪点，也避免被高物体拉高基准。"""
    if h_raw.size < 30:
        return 0.0
    band = h_raw[(h_raw >= band_low_mm) & (h_raw <= band_high_mm)]
    if band.size >= 40:
        med = float(np.median(band))
        return float(max(-max_abs_bias_mm, min(max_abs_bias_mm, med)))
    q30 = float(np.percentile(h_raw, 30))
    if -max_abs_bias_mm <= q30 <= max_abs_bias_mm:
        return q30
    return 0.0


def _estimate_global_table_bias(
    depth_frame: DepthFrame,
    geom: ScanDepthGeometry,
    *,
    scale_mm: float,
    calib: dict[str, Any] | None = None,
) -> float:
    """用全帧稀疏采样桌面带估计全局 Z 偏置（与 2.5D 高度图同口径），杜绝宽容器底面被局部窗口误判为桌面而扣矮口沿 20+mm。"""
    dh, dw = depth_frame.depth_u16.shape
    step = 4 if dw >= 480 else 2
    sub_u16 = depth_frame.depth_u16[::step, ::step]
    d_mm = sub_u16.astype(np.float64) * float(scale_mm)
    mask = (d_mm >= DEPTH_MIN_VALID_MM) & (d_mm <= DEPTH_MAX_VALID_MM)
    if int(np.count_nonzero(mask)) < 80:
        return 0.0
    vs, us = np.nonzero(mask)
    sx = geom.img_w / float(dw)
    sy = geom.img_h / float(dh)
    u_cal = (us.astype(np.float64) * step) * sx
    v_cal = (vs.astype(np.float64) * step) * sy
    z_c = d_mm[mask] + float(geom.depth_z_bias_mm or 0.0)
    x_c = (u_cal - geom.cx) * z_c / geom.fx
    y_c = (v_cal - geom.cy) * z_c / geom.fy
    p_cam = np.column_stack([x_c, y_c, z_c])
    xyz = (p_cam @ geom.r_c2b.T) + geom.c_base
    if xyz.shape[0] > 0 and calib is not None:
        scan_ticks = _scan_ticks_from_calib(calib)
        if scan_ticks is not None:
            xyz = xyz[filter_robot_self_points(xyz, scan_ticks, is_hover=False)]
    if xyz.shape[0] < 60:
        return 0.0
    h_raw = _relative_heights_mm(xyz, geom)
    return _estimate_table_bias_from_h(h_raw)


def _estimate_local_table_bias(
    depth_frame: DepthFrame,
    geom: ScanDepthGeometry,
    u_px: float,
    v_px: float,
    outer_radius_px: int,
    *,
    scale_mm: float,
    calib: dict[str, Any] | None = None,
) -> float:
    """用桌面带中位数消除扫描位深度与 URDF 相机高度先验之间的常数 Z 漂移（自动剔除夹爪自身点）。"""
    xyz, _, _, valid_ratio = _project_roi_to_base(
        depth_frame,
        geom,
        int(u_px - outer_radius_px),
        int(u_px + outer_radius_px),
        int(v_px - outer_radius_px),
        int(v_px + outer_radius_px),
        scale_mm=scale_mm,
    )
    if xyz.shape[0] > 0 and calib is not None:
        scan_ticks = _scan_ticks_from_calib(calib)
        if scan_ticks is not None:
            xyz = xyz[filter_robot_self_points(xyz, scan_ticks, is_hover=False)]
    if valid_ratio < 0.16 or xyz.shape[0] < 60:
        return 0.0
    h_raw = _relative_heights_mm(xyz, geom)
    return _estimate_table_bias_from_h(h_raw)


def probe_pixel_3d(
    depth_frame: DepthFrame,
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    *,
    patch_radius_px: int = 5,
) -> dict[str, Any]:
    """探测单个归一化像素 (u, v) 处的真实深度距离（mm）与基坐标系 3D 坐标。"""
    dh, dw = depth_frame.depth_u16.shape
    u_c = max(0.0, min(1000.0, float(u_norm)))
    v_c = max(0.0, min(1000.0, float(v_norm)))
    u_px = u_c / 1000.0 * dw
    v_px = v_c / 1000.0 * dh
    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)

    x0 = max(0, int(round(u_px)) - patch_radius_px)
    x1 = min(dw, int(round(u_px)) + patch_radius_px + 1)
    y0 = max(0, int(round(v_px)) - patch_radius_px)
    y1 = min(dh, int(round(v_px)) + patch_radius_px + 1)
    patch = depth_frame.depth_u16[y0:y1, x0:x1].astype(np.float64) * scale
    valid = patch[(patch >= DEPTH_MIN_VALID_MM) & (patch <= DEPTH_MAX_VALID_MM)]
    valid_ratio = float(valid.size) / float(max(1, patch.size))

    out: dict[str, Any] = {
        "ok": valid.size >= 3 and valid_ratio >= 0.25,
        "u": round(u_c, 1),
        "v": round(v_c, 1),
        "depth_scale_mm": scale,
        "valid_ratio": round(valid_ratio, 3),
        "distance_mm": round(float(np.median(valid)), 1) if valid.size > 0 else None,
        "x_mm": None,
        "y_mm": None,
        "z_mm": None,
        "height_above_table_mm": None,
    }
    if not out["ok"]:
        return out

    geom = build_scan_depth_geometry(calib)
    if geom is None:
        return out

    xyz, _, _, _ = _project_roi_to_base(depth_frame, geom, x0, x1, y0, y1, scale_mm=scale)
    if xyz.shape[0] >= 3:
        med_xyz = np.median(xyz, axis=0)
        bias = _estimate_local_table_bias(depth_frame, geom, u_px, v_px, outer_radius_px=90, scale_mm=scale)
        tz = eval_table_z(geom.table_plane, float(med_xyz[0]), float(med_xyz[1]), geom.z_table)
        h_mm = float(med_xyz[2]) - tz - bias
        out["x_mm"] = round(float(med_xyz[0]), 1)
        out["y_mm"] = round(float(med_xyz[1]), 1)
        out["z_mm"] = round(float(med_xyz[2]) - bias, 1)
        out["height_above_table_mm"] = round(max(0.0, h_mm), 1)
    return out


_CALIPER_ANGLES_RAD = np.deg2rad(np.arange(0.0, 180.0, 3.0, dtype=np.float64))
_CALIPER_DIRS = np.column_stack([np.cos(_CALIPER_ANGLES_RAD), np.sin(_CALIPER_ANGLES_RAD)])


def compute_oriented_footprint_2d(xy_pts: np.ndarray) -> dict[str, Any]:
    """用旋转卡壳（3°步长 60 向平行卡尺）直接求解 2D 点云的最小外接矩形（OBB）与最优短边抓取轴。

    相比传统 2D PCA，旋转卡壳与平行两指夹爪物理几何严格同构：
    - 细长物（笔/胡萝卜/香蕉）：精确锁定最短夹持宽与垂直长轴；
    - 略偏长/不规则软物（玩偶/鼠标）与斜放方盒：自动避开对角线，选择最小张口短边；
    - 圆形/球形物体：max_span_mm ≈ width_mm，不触发无谓转腕。
    """
    pts = np.asarray(xy_pts, dtype=np.float64).reshape(-1, 2)
    n_pts = int(pts.shape[0])
    if n_pts < 6:
        med = np.median(pts, axis=0) if n_pts > 0 else np.zeros(2, dtype=np.float64)
        return {
            "width_mm": 12.0,
            "length_mm": 12.0,
            "max_span_mm": 12.0,
            "span_saving_mm": 0.0,
            "elongation": 1.0,
            "major_vec": np.array([1.0, 0.0], dtype=np.float64),
            "minor_vec": np.array([0.0, 1.0], dtype=np.float64),
            "box_center_xy": med,
        }
    if n_pts > 2400:
        stride = max(1, n_pts // 2400)
        sample = pts[::stride]
    else:
        sample = pts
    xy_mean = np.mean(sample, axis=0)
    centered = sample - xy_mean
    proj = centered @ _CALIPER_DIRS.T  # shape (M, 60)
    lo = np.percentile(proj, 3, axis=0)
    hi = np.percentile(proj, 97, axis=0)
    spans = np.maximum(1.0, hi - lo)
    orth_idx = (np.arange(60) + 30) % 60
    orth_spans = spans[orth_idx]
    areas = spans * orth_spans

    min_w = float(np.min(spans))
    max_w = float(np.max(spans))
    # 在最小短边 +1.0mm 容差内按最小外接矩形面积择优，使旋转框紧贴物体轮廓
    cand_mask = spans <= (min_w + 1.0)
    cand_indices = np.nonzero(cand_mask)[0]
    best_i = int(cand_indices[int(np.argmin(areas[cand_indices]))]) if cand_indices.size > 0 else int(np.argmin(spans))
    orth_i = int((best_i + 30) % 60)

    minor_vec = _CALIPER_DIRS[best_i].copy()  # 最优短边（两爪张合方向）
    major_vec = _CALIPER_DIRS[orth_i].copy()  # 最优长边（垂直于两爪张合方向）
    raw_w = float(spans[best_i])
    raw_l = float(orth_spans[best_i])
    if raw_w > raw_l:
        raw_w, raw_l = raw_l, raw_w
        major_vec, minor_vec = minor_vec, major_vec
        best_i, orth_i = orth_i, best_i

    width_mm = float(max(6.0, min(110.0, raw_w)))
    length_mm = float(max(width_mm, min(220.0, raw_l)))
    max_span_mm = float(max(length_mm, min(220.0, max_w)))
    mid_short = 0.5 * (float(lo[best_i]) + float(hi[best_i]))
    mid_long = 0.5 * (float(lo[orth_i]) + float(hi[orth_i]))
    box_center = xy_mean + mid_short * minor_vec + mid_long * major_vec
    return {
        "width_mm": width_mm,
        "length_mm": length_mm,
        "max_span_mm": max_span_mm,
        "span_saving_mm": round(max(0.0, max_span_mm - width_mm), 1),
        "elongation": round(length_mm / max(1.0, width_mm), 2),
        "major_vec": major_vec,
        "minor_vec": minor_vec,
        "box_center_xy": box_center,
    }


def measure_scan_target_3d(
    depth_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    *,
    span_u_norm: float | None = None,
    span_v_norm: float | None = None,
) -> dict[str, Any]:
    """在扫描位对 (u, v) 处任意未知物体做通用 3D 尺寸与高度实测。

    - 自动扣除局部桌面基准，提取前景聚类计算真实顶高 height_mm、PCA 短边 width_mm、长边 length_mm；
    - 遇到深度空洞/透明表面或有效率不足时返回 reliable=False，调用方无缝回退既有 2D 单应管线。
    """
    if depth_frame is None or calib is None:
        return {"reliable": False, "reason": "no_depth_or_calib"}
    geom = build_scan_depth_geometry(calib)
    if geom is None:
        return {"reliable": False, "reason": "invalid_geometry"}

    dh, dw = depth_frame.depth_u16.shape
    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)
    u_c = max(0.0, min(1000.0, float(u_norm)))
    v_c = max(0.0, min(1000.0, float(v_norm)))
    u_px = u_c / 1000.0 * dw
    v_px = v_c / 1000.0 * dh

    su = float(span_u_norm) if (span_u_norm is not None and float(span_u_norm) > 10.0) else 110.0
    sv = float(span_v_norm) if (span_v_norm is not None and float(span_v_norm) > 10.0) else 110.0
    rx = int(max(36, min(115, round((su * 0.72) / 1000.0 * dw))))
    ry = int(max(36, min(115, round((sv * 0.72) / 1000.0 * dh))))

    xyz, u_cal, v_cal, valid_ratio = _project_roi_to_base(
        depth_frame, geom, int(u_px - rx), int(u_px + rx), int(v_px - ry), int(v_px + ry), scale_mm=scale
    )
    scan_ticks = _scan_ticks_from_calib(calib)
    if xyz.shape[0] > 0 and scan_ticks is not None:
        self_keep = filter_robot_self_points(xyz, scan_ticks, is_hover=False)
        xyz = xyz[self_keep]
        u_cal = u_cal[self_keep]
        v_cal = v_cal[self_keep]
    if (valid_ratio < 0.15) or (valid_ratio < MIN_RELIABLE_VALID_RATIO and xyz.shape[0] < 300) or xyz.shape[0] < 40:
        return {
            "reliable": False,
            "reason": "low_valid_ratio",
            "valid_ratio": round(valid_ratio, 3),
            "depth_scale_mm": scale,
        }

    # 用更宽的外环桌面带中位数求局部桌面真实 Z 偏置，消除系统高度偏移与远端拖尾噪声
    outer_r = int(max(rx, ry) + 55)
    table_bias = _estimate_local_table_bias(depth_frame, geom, u_px, v_px, outer_r, scale_mm=scale, calib=calib)
    h_rel = _relative_heights_mm(xyz, geom) - table_bias

    # 先在目标中心紧邻窗口内确认中心高度，再按自适应前景高度门限提取同一目标点云（彻底防桌面噪点膨胀）；
    # 若 VLM 点在弯曲物体（如香蕉/弯柄）的凹侧空心桌面上，自动吸附到同一 ROI 内最近的有效前景实体截面，
    # 避免拿空桌面坐标做单爪退让导致定爪落空或顶偏。
    u_target_cal = u_c / 1000.0 * geom.img_w
    v_target_cal = v_c / 1000.0 * geom.img_h
    dist_px = np.hypot(u_cal - u_target_cal, v_cal - v_target_cal)
    core_r_px = max(18.0, min(rx, ry) * 0.45)
    core_mask = (dist_px <= core_r_px) & (h_rel >= 4.0) & (h_rel <= 190.0)
    snapped_uv_norm: list[float] | None = None
    if int(np.count_nonzero(core_mask)) < 12:
        roi_fg = (h_rel >= 6.0) & (h_rel <= 190.0) & (dist_px <= max(rx, ry) * 0.92)
        if int(np.count_nonzero(roi_fg)) >= 35:
            fg_dists = dist_px[roi_fg]
            nearest_d = float(np.percentile(fg_dists, 5))
            near_body = roi_fg & (dist_px <= nearest_d + 22.0)
            if int(np.count_nonzero(near_body)) >= 12:
                snap_u_cal = float(np.median(u_cal[near_body]))
                snap_v_cal = float(np.median(v_cal[near_body]))
                dist_px = np.hypot(u_cal - snap_u_cal, v_cal - snap_v_cal)
                core_mask = (dist_px <= core_r_px) & (h_rel >= 4.0) & (h_rel <= 190.0)
                if int(np.count_nonzero(core_mask)) >= 12:
                    snapped_uv_norm = [
                        round(max(0.0, min(1000.0, snap_u_cal / max(1.0, float(geom.img_w)) * 1000.0)), 1),
                        round(max(0.0, min(1000.0, snap_v_cal / max(1.0, float(geom.img_h)) * 1000.0)), 1),
                    ]
    if int(np.count_nonzero(core_mask)) < 12:
        return {
            "reliable": False,
            "reason": "no_foreground_at_target",
            "valid_ratio": round(valid_ratio, 3),
            "depth_scale_mm": scale,
        }

    core_h = float(np.percentile(h_rel[core_mask], 88))
    fg_h_floor = 4.0 if core_h < 14.0 else max(7.0, min(16.0, core_h * 0.26))
    high_core = core_mask & (h_rel >= max(fg_h_floor, core_h * 0.45))
    core_xy = np.median(xyz[high_core if int(np.count_nonzero(high_core)) >= 10 else core_mask, :2], axis=0)
    # 聚类半径上限：按估算跨度自适应，防止把旁边另一个物体合并进来
    cluster_radius_mm = max(28.0, min(68.0, max(core_h * 1.05, 36.0)))
    xy_dist_mm = np.hypot(xyz[:, 0] - core_xy[0], xyz[:, 1] - core_xy[1])
    fg_mask = (h_rel >= fg_h_floor) & (h_rel <= 190.0) & (xy_dist_mm <= cluster_radius_mm)
    fg_cnt = int(np.count_nonzero(fg_mask))
    if fg_cnt < 25:
        return {
            "reliable": False,
            "reason": "too_few_fg_points",
            "valid_ratio": round(valid_ratio, 3),
            "fg_points": fg_cnt,
            "depth_scale_mm": scale,
        }

    fg_xyz = xyz[fg_mask]
    fg_h = h_rel[fg_mask]
    height_mm = float(max(4.0, min(160.0, np.percentile(fg_h, 95))))

    # 旋转卡壳计算旋转无关的最小外接矩形：精确获得最短夹持边 (width_mm)、长边 (length_mm)、主轴与旋转框中心
    xy_pts = fg_xyz[:, :2]
    obb = compute_oriented_footprint_2d(xy_pts)
    width_mm = float(obb["width_mm"])
    length_mm = float(obb["length_mm"])
    max_span_mm = float(obb["max_span_mm"])
    major_vec = obb["major_vec"]
    minor_vec = obb["minor_vec"]
    box_center = obb["box_center_xy"]
    center_x = float(box_center[0])
    center_y = float(box_center[1])
    out_scan: dict[str, Any] = {
        "reliable": True,
        "height_mm": round(height_mm, 1),
        "width_mm": round(width_mm, 1),
        "length_mm": round(length_mm, 1),
        "max_span_mm": round(max_span_mm, 1),
        "span_saving_mm": float(obb["span_saving_mm"]),
        "elongation": float(obb["elongation"]),
        "center_xy_mm": [round(center_x, 1), round(center_y, 1)],
        "major_axis_xy": [round(float(major_vec[0]), 4), round(float(major_vec[1]), 4)],
        "short_axis_xy": [round(float(minor_vec[0]), 4), round(float(minor_vec[1]), 4)],
        "valid_ratio": round(valid_ratio, 3),
        "fg_points": fg_cnt,
        "depth_scale_mm": scale,
    }
    if snapped_uv_norm is not None:
        out_scan["snapped_uv_norm"] = snapped_uv_norm
        out_scan["snapped_from_empty_hollow"] = True
    return out_scan


def measure_jaw_axis_edges_mm(
    fg_xyz: np.ndarray,
    ref_xy_mm: tuple[float, float],
    jaw_open_dir_xy: tuple[float, float],
    *,
    cross_band_mm: float | None = None,
) -> dict[str, Any] | None:
    """将目标 3D 前景点云直接投影到实际张合轴 e_x（定爪→动爪），实测固定爪侧与动爪侧真实外缘位置。"""
    if fg_xyz is None or fg_xyz.shape[0] < 20:
        return None
    ex_raw, ey_raw = float(jaw_open_dir_xy[0]), float(jaw_open_dir_xy[1])
    norm = math.hypot(ex_raw, ey_raw)
    if norm < 1e-6:
        return None
    ex, ey = ex_raw / norm, ey_raw / norm
    tx_p, ty_p = -ey, ex
    dx = fg_xyz[:, 0] - float(ref_xy_mm[0])
    dy = fg_xyz[:, 1] - float(ref_xy_mm[1])
    along = dx * ex + dy * ey
    if cross_band_mm is not None and float(cross_band_mm) > 0.0:
        across = np.abs(dx * tx_p + dy * ty_p)
        band = along[across <= float(cross_band_mm)]
        use_along = band if band.size >= 20 else along
    else:
        use_along = along
    s_fixed = float(np.percentile(use_along, 0.5))
    s_moving = float(np.percentile(use_along, 99.5))
    span = max(4.0, s_moving - s_fixed)
    rx, ry = float(ref_xy_mm[0]), float(ref_xy_mm[1])
    return {
        "s_fixed_mm": round(s_fixed, 1),
        "s_moving_mm": round(s_moving, 1),
        "span_mm": round(span, 1),
        "fixed_edge_xy_mm": [round(rx + s_fixed * ex, 1), round(ry + s_fixed * ey, 1)],
        "moving_edge_xy_mm": [round(rx + s_moving * ex, 1), round(ry + s_moving * ey, 1)],
        "jaw_dir_xy": [round(ex, 4), round(ey, 4)],
        "band_points": int(use_along.size),
    }


def compute_graze_margin_mm(jaw_span_mm: float, open_span_mm: float) -> float:
    """按沿张合轴实测跨度与夹爪物理有效全张口动态均衡分配固定爪外侧安全贴边净距（mm）。"""
    span = max(4.0, float(jaw_span_mm))
    # 桌面抓取高度处动爪指腹有效水平净跨度保守封顶 102mm，避免高估大张角弦长导致定爪过度外退
    eff_open = min(float(open_span_mm), 102.0)
    free_gap = max(0.0, eff_open - span)
    # 适配 6-DoF 高精度标定 + 短边转腕：细物 9.0mm -> 宽物 6.0mm，紧贴物体外缘下落并给动爪留足包夹余量
    desired = max(6.0, min(9.0, 9.6 - span * 0.06))
    max_safe = max(4.5, (free_gap - 8.0) * 0.48)
    return round(min(desired, max_safe), 1)


def measure_hover_rgb_jaw_edges_mm(
    rgb_jpeg: bytes | None,
    curr_ticks: dict[int, int],
    calib: dict[str, Any] | None,
    expected_obj_xy_mm: tuple[float, float],
    *,
    expected_width_mm: float = 20.0,
    object_height_mm: float = 12.0,
    cross_band_mm: float | None = None,
) -> dict[str, Any] | None:
    """在悬停 RGB 图像中沿实际张合轴 e_x 实测扁平/细矮物体的固定爪侧与动爪侧真实外缘（零深度依赖、零颜色硬编码）。

    算法原理（<4ms 纯 NumPy）：
    1. 利用 6-DoF 悬停外参将上 74% 画面（自动裁除底部夹爪本体）射线投影到物体腰线平面 z_plane；
    2. 采样目标外环桌面像素计算自适应中位背景色与 MAD 纹理离散度（兼容木纹/纯色/深浅任意桌面）；
    3. 按自适应色差门限提取目标前景点云，沿真实张合轴 e_x 投影相对定爪尖 tip_live 的 (s_fixed_mm, s_moving_mm)。
    """
    if not rgb_jpeg or calib is None or not curr_ticks:
        return None
    has_scan_ticks = isinstance(calib.get("scan_ticks"), dict) and len(calib["scan_ticks"]) >= 5
    geom = camera_pose_at_ticks(calib, curr_ticks, require_wrist=has_scan_ticks)
    if geom is None:
        return None
    try:
        from so101.kinematics.fk import fk_ticks, jaw_opening_dir_world

        img = Image.open(io.BytesIO(rgb_jpeg)).convert("RGB")
        orig_w, orig_h = img.size
        if orig_w < 64 or orig_h < 48:
            return None
        step = 2 if orig_w >= 480 else 1
        arr = np.asarray(img, dtype=np.float32)[::step, ::step, :]
        sh, sw, _ = arr.shape
        # 裁除画面底部 26% 夹爪机身与线缆区域，仅分析视野内无遮挡桌面区
        v_max_idx = max(16, int(round(sh * 0.74)))
        sub_rgb = arr[:v_max_idx, :, :]
        ys_grid, xs_grid = np.mgrid[0:v_max_idx, 0:sw]
        sx = geom.img_w / float(orig_w)
        sy = geom.img_h / float(orig_h)
        u_cal = (xs_grid.astype(np.float64) * step) * sx
        v_cal = (ys_grid.astype(np.float64) * step) * sy

        # 相机射线转换到基坐标系并与物体腰线平面求交
        dx_c = (u_cal - geom.cx) / geom.fx
        dy_c = (v_cal - geom.cy) / geom.fy
        dz_c = np.ones_like(dx_c)
        dirs_cam = np.stack([dx_c, dy_c, dz_c], axis=-1).reshape(-1, 3)
        dirs_base = dirs_cam @ geom.r_c2b.T

        exp_x, exp_y = float(expected_obj_xy_mm[0]), float(expected_obj_xy_mm[1])
        if geom.table_plane is not None and len(geom.table_plane) == 3:
            local_z = float(geom.table_plane[0]) * exp_x + float(geom.table_plane[1]) * exp_y + float(geom.table_plane[2])
        else:
            local_z = float(geom.z_table)
        z_plane = local_z + max(2.0, min(14.0, float(object_height_mm) * 0.5))
        dz_b = dirs_base[:, 2]
        valid_ray = dz_b < -0.18
        if int(np.count_nonzero(valid_ray)) < 120:
            return None
        t_ray = np.zeros_like(dz_b)
        t_ray[valid_ray] = (z_plane - float(geom.c_base[2])) / dz_b[valid_ray]
        valid_ray &= (t_ray >= 35.0) & (t_ray <= 360.0)
        if int(np.count_nonzero(valid_ray)) < 120:
            return None

        xy = geom.c_base[:2] + t_ray[valid_ray, None] * dirs_base[valid_ray, :2]
        rgb_flat = sub_rgb.reshape(-1, 3)[valid_ray]
        # 计算轻量局部亮度梯度（<0.5ms），使透明/浅色细物（如透明笔杆）在高光与轮廓边也能触发前景响应
        gray = 0.299 * sub_rgb[:, :, 0] + 0.587 * sub_rgb[:, :, 1] + 0.114 * sub_rgb[:, :, 2]
        gx = np.zeros_like(gray)
        gy = np.zeros_like(gray)
        if sw >= 3:
            gx[:, 1:-1] = np.abs(gray[:, 2:] - gray[:, :-2])
        if v_max_idx >= 3:
            gy[1:-1, :] = np.abs(gray[2:, :] - gray[:-2, :])
        grad_flat = (gx + gy).reshape(-1)[valid_ray]

        r_obj = np.hypot(xy[:, 0] - exp_x, xy[:, 1] - exp_y)
        exp_w = max(6.0, min(90.0, float(expected_width_mm)))
        ring_in = max(32.0, exp_w * 0.85 + 18.0)
        ring_out = min(105.0, ring_in + 42.0)
        bg_mask = (r_obj >= ring_in) & (r_obj <= ring_out)
        if int(np.count_nonzero(bg_mask)) < 60:
            return None
        bg_pts = rgb_flat[bg_mask]
        bg_med = np.median(bg_pts, axis=0)
        bg_dist = np.linalg.norm(bg_pts - bg_med, axis=1)
        bg_mad = float(np.median(bg_dist))
        # 自适应色差门限：随桌面自身纹理/光照噪声平滑放大，避免花纹桌面误检
        color_thresh = max(24.0, min(72.0, bg_mad * 4.2 + 14.0))
        bg_grad = grad_flat[bg_mask]
        bg_grad_med = float(np.median(bg_grad))
        bg_grad_mad = float(np.median(np.abs(bg_grad - bg_grad_med)))
        grad_thresh = max(26.0, min(90.0, bg_grad_med + bg_grad_mad * 5.0 + 16.0))

        tip_now = fk_ticks(curr_ticks)
        jex, jey, _ = jaw_opening_dir_world(curr_ticks)
        norm_j = math.hypot(jex, jey)
        if norm_j < 1e-6:
            return None
        ex, ey = jex / norm_j, jey / norm_j
        tx_p, ty_p = -ey, ex

        search_r = max(28.0, min(75.0, exp_w * 0.85 + 22.0))
        in_disk = r_obj <= search_r
        disk_cnt = int(np.count_nonzero(in_disk))
        if disk_cnt < 50:
            return None

        band_half = float(cross_band_mm) if (cross_band_mm is not None and float(cross_band_mm) > 0.0) else max(18.0, min(34.0, exp_w * 0.85 + 8.0))
        dx_o = xy[:, 0] - exp_x
        dy_o = xy[:, 1] - exp_y
        across_o = np.abs(dx_o * tx_p + dy_o * ty_p)
        all_cdist = np.linalg.norm(rgb_flat - bg_med, axis=1)
        fg_mask = in_disk & (across_o <= band_half) & ((all_cdist >= color_thresh) | (grad_flat >= grad_thresh))
        fg_cnt = int(np.count_nonzero(fg_mask))
        fg_ratio = fg_cnt / float(max(1, int(np.count_nonzero(in_disk & (across_o <= band_half)))))
        # 杂乱背景/过曝反光护栏：前景点数太少或占满整块区域则拒收，绝不瞎偏移
        if fg_cnt < 20 or fg_ratio > 0.72:
            return None

        fg_xy = xy[fg_mask]
        dx_t = fg_xy[:, 0] - float(tip_now["x_mm"])
        dy_t = fg_xy[:, 1] - float(tip_now["y_mm"])
        along_t = dx_t * ex + dy_t * ey
        s_fixed = float(np.percentile(along_t, 1.5))
        s_moving = float(np.percentile(along_t, 98.5))
        span = max(4.0, s_moving - s_fixed)
        exp_center_along = (exp_x - float(tip_now["x_mm"])) * ex + (exp_y - float(tip_now["y_mm"])) * ey
        meas_center_along = 0.5 * (s_fixed + s_moving)
        if span > max(exp_w * 2.4 + 16.0, 92.0) or abs(meas_center_along - exp_center_along) > 22.0:
            return None

        rx, ry = float(tip_now["x_mm"]), float(tip_now["y_mm"])
        return {
            "reliable": True,
            "source": "hover_rgb_edge",
            "s_fixed_mm": round(s_fixed, 1),
            "s_moving_mm": round(s_moving, 1),
            "span_mm": round(span, 1),
            "fixed_edge_xy_mm": [round(rx + s_fixed * ex, 1), round(ry + s_fixed * ey, 1)],
            "moving_edge_xy_mm": [round(rx + s_moving * ex, 1), round(ry + s_moving * ey, 1)],
            "jaw_dir_xy": [round(ex, 4), round(ey, 4)],
            "fg_pixels": fg_cnt,
            "bg_mad": round(bg_mad, 1),
        }
    except Exception:
        return None


def measure_scan_jaw_edges_3d(
    depth_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    ref_xy_mm: tuple[float, float],
    jaw_open_dir_xy: tuple[float, float],
    *,
    span_u_norm: float | None = None,
    span_v_norm: float | None = None,
    cross_band_mm: float | None = None,
) -> dict[str, Any] | None:
    """在标定扫描位直接沿规划张合轴 e_x 实测目标固定爪侧/动爪侧 3D 外缘（零悬停外参漂移）。"""
    if depth_frame is None or calib is None:
        return None
    geom = build_scan_depth_geometry(calib)
    if geom is None:
        return None
    dh, dw = depth_frame.depth_u16.shape
    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)
    u_c = max(0.0, min(1000.0, float(u_norm)))
    v_c = max(0.0, min(1000.0, float(v_norm)))
    u_px = u_c / 1000.0 * dw
    v_px = v_c / 1000.0 * dh
    su = float(span_u_norm) if (span_u_norm is not None and float(span_u_norm) > 10.0) else 110.0
    sv = float(span_v_norm) if (span_v_norm is not None and float(span_v_norm) > 10.0) else 110.0
    rx = int(max(36, min(115, round((su * 0.72) / 1000.0 * dw))))
    ry = int(max(36, min(115, round((sv * 0.72) / 1000.0 * dh))))

    xyz, u_cal, v_cal, valid_ratio = _project_roi_to_base(
        depth_frame, geom, int(u_px - rx), int(u_px + rx), int(v_px - ry), int(v_px + ry), scale_mm=scale
    )
    scan_ticks = _scan_ticks_from_calib(calib)
    if xyz.shape[0] > 0 and scan_ticks is not None:
        self_keep = filter_robot_self_points(xyz, scan_ticks, is_hover=False)
        xyz = xyz[self_keep]
        u_cal = u_cal[self_keep]
        v_cal = v_cal[self_keep]
    if valid_ratio < 0.15 or xyz.shape[0] < 40:
        return None
    outer_r = int(max(rx, ry) + 55)
    table_bias = _estimate_local_table_bias(depth_frame, geom, u_px, v_px, outer_r, scale_mm=scale, calib=calib)
    h_rel = _relative_heights_mm(xyz, geom) - table_bias
    u_target_cal = u_c / 1000.0 * geom.img_w
    v_target_cal = v_c / 1000.0 * geom.img_h
    dist_px = np.hypot(u_cal - u_target_cal, v_cal - v_target_cal)
    core_r_px = max(18.0, min(rx, ry) * 0.45)
    core_mask = (dist_px <= core_r_px) & (h_rel >= 4.0) & (h_rel <= 190.0)
    if int(np.count_nonzero(core_mask)) < 12:
        return None
    core_h = float(np.percentile(h_rel[core_mask], 88))
    fg_h_floor = 4.0 if core_h < 14.0 else max(7.0, min(16.0, core_h * 0.26))
    high_core = core_mask & (h_rel >= max(fg_h_floor, core_h * 0.45))
    core_xy = np.median(xyz[high_core if int(np.count_nonzero(high_core)) >= 10 else core_mask, :2], axis=0)
    cluster_radius_mm = max(28.0, min(68.0, max(core_h * 1.05, 36.0)))
    xy_dist_mm = np.hypot(xyz[:, 0] - core_xy[0], xyz[:, 1] - core_xy[1])
    fg_mask = (h_rel >= fg_h_floor) & (h_rel <= 190.0) & (xy_dist_mm <= cluster_radius_mm)
    if int(np.count_nonzero(fg_mask)) < 25:
        return None
    return measure_jaw_axis_edges_mm(
        xyz[fg_mask],
        ref_xy_mm,
        jaw_open_dir_xy,
        cross_band_mm=cross_band_mm,
    )


def measure_container_rim_3d(
    depth_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
) -> dict[str, Any]:
    """在扫描位对目标放置点 (u, v) 邻域做通用 3D 口沿高度分析（高容器自动测口沿，桌面平放自动返回 0）。"""
    if depth_frame is None or calib is None:
        return {"reliable": False, "reason": "no_depth_or_calib"}
    geom = build_scan_depth_geometry(calib)
    if geom is None:
        return {"reliable": False, "reason": "invalid_geometry"}

    dh, dw = depth_frame.depth_u16.shape
    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)
    u_c = max(0.0, min(1000.0, float(u_norm)))
    v_c = max(0.0, min(1000.0, float(v_norm)))
    u_px = u_c / 1000.0 * dw
    v_px = v_c / 1000.0 * dh

    rad_x = int(round(0.17 * dw))
    rad_y = int(round(0.17 * dh))
    x0_roi = int(u_px - rad_x)
    x1_roi = int(u_px + rad_x)
    y0_roi = int(v_px - rad_y)
    y1_roi = int(v_px + rad_y)
    clipped_edges: list[str] = []
    if x0_roi <= 2:
        clipped_edges.append("left")
    if x1_roi >= dw - 2:
        clipped_edges.append("right")
    if y0_roi <= 2:
        clipped_edges.append("top")
    if y1_roi >= dh - 2:
        clipped_edges.append("bottom")
    xyz, u_cal, v_cal, valid_ratio = _project_roi_to_base(
        depth_frame, geom, x0_roi, x1_roi, y0_roi, y1_roi, scale_mm=scale
    )
    scan_ticks_rim = _scan_ticks_from_calib(calib)
    if xyz.shape[0] > 0 and scan_ticks_rim is not None:
        keep_rim = filter_robot_self_points(xyz, scan_ticks_rim, is_hover=False)
        xyz = xyz[keep_rim]
        u_cal = u_cal[keep_rim]
        v_cal = v_cal[keep_rim]
    if valid_ratio < MIN_RELIABLE_VALID_RATIO or xyz.shape[0] < 60:
        return {
            "reliable": False,
            "reason": "low_valid_ratio",
            "valid_ratio": round(valid_ratio, 3),
            "depth_scale_mm": scale,
        }

    # 容器口沿测高必须采用全帧桌面基准（与 2.5D 高度图一致），绝不能用容器中心局部窗口估计 table_bias，
    # 否则宽容器凸起/反光内底（+15~22mm）会被当成“桌面偏移”整体扣除，把 48mm 浅框腰斩成 24mm 导致撞壁。
    table_bias = _estimate_global_table_bias(
        depth_frame, geom, scale_mm=scale, calib=calib
    )
    h_rel = _relative_heights_mm(xyz, geom) - table_bias
    u_seed_cal = u_c / 1000.0 * geom.img_w
    v_seed_cal = v_c / 1000.0 * geom.img_h

    def _rim_encloses_seed_px(u_pts: np.ndarray, v_pts: np.ndarray) -> bool:
        if u_pts.size < 20:
            return False
        u_lo, u_hi = float(np.percentile(u_pts, 5)), float(np.percentile(u_pts, 95))
        v_lo, v_hi = float(np.percentile(v_pts, 5)), float(np.percentile(v_pts, 95))
        span_u = u_hi - u_lo
        span_v = v_hi - v_lo
        if span_u < 0.06 * geom.img_w or span_v < 0.06 * geom.img_h:
            return False
        inset_u = 0.12 * span_u
        inset_v = 0.12 * span_v
        return bool(
            (u_lo + inset_u) <= u_seed_cal <= (u_hi - inset_u)
            and (v_lo + inset_v) <= v_seed_cal <= (v_hi - inset_v)
        )

    def _extract_rim_from_roi(
        xyz_arr: np.ndarray,
        u_arr: np.ndarray,
        v_arr: np.ndarray,
        h_arr: np.ndarray,
        *,
        thin_wide_mode: bool = False,
    ) -> dict[str, Any] | None:
        if xyz_arr.shape[0] < 60:
            return None
        p90_loc = float(np.percentile(h_arr, 90))
        if p90_loc < 12.0:
            if not thin_wide_mode:
                return None
            elev_mask = h_arr >= 14.0
            if int(np.count_nonzero(elev_mask)) < 40:
                return None
            p_ref = float(np.percentile(h_arr[elev_mask], 90))
            if p_ref < 15.0:
                return None
            rim_thresh_loc = max(14.0, p_ref * 0.62)
        else:
            p98_loc = float(np.percentile(h_arr, 98))
            if p98_loc > p90_loc * 1.35 + 10.0:
                hi_thresh = max(14.0, p98_loc * 0.62)
                hi_mask = h_arr >= hi_thresh
                if int(np.count_nonzero(hi_mask)) >= 30 and _rim_encloses_seed_px(
                    u_arr[hi_mask], v_arr[hi_mask]
                ):
                    rim_thresh_loc = hi_thresh
                else:
                    rim_thresh_loc = max(12.0, p90_loc * 0.62)
            else:
                rim_thresh_loc = max(12.0, p90_loc * 0.62)

        rim_mask_loc = h_arr >= rim_thresh_loc
        if int(np.count_nonzero(rim_mask_loc)) < 20:
            return None

        encloses_loc = _rim_encloses_seed_px(u_arr[rim_mask_loc], v_arr[rim_mask_loc])
        # 相邻不等高容器隔离 & 凸起盒底分离：
        # 1) 若最高层点云（如紧邻高筐一侧隔墙）在像素空间并未包围查询中心，
        #    检查较低高度层是否存在完整包围查询中心的本容器口沿（如紧挨高筐的矮浅盒），避免跨筐污染高度与中心；
        # 2) 若 rim_mask 内出现双峰高度：
        #    - 若更高峰自身完整包围查询中心，说明低峰是凸起/厚盒底，切至更高峰提取真实口沿；
        #    - 若更高峰未包围查询中心而低峰包围，说明更高峰是邻近高筐壁，切至低峰剔除邻筐干扰。
        if not encloses_loc:
            low_mask = (h_arr >= 12.0) & (h_arr < rim_thresh_loc)
            if int(np.count_nonzero(low_mask)) >= 25:
                p90_low = float(np.percentile(h_arr[low_mask], 90))
                sub_thresh = max(12.0, p90_low * 0.62)
                sub_mask = (h_arr >= sub_thresh) & (h_arr < rim_thresh_loc)
                if int(np.count_nonzero(sub_mask)) >= 20 and _rim_encloses_seed_px(
                    u_arr[sub_mask], v_arr[sub_mask]
                ):
                    rim_mask_loc = sub_mask
                    encloses_loc = True
        else:
            h_rim_cur = h_arr[rim_mask_loc]
            p50_rim = float(np.median(h_rim_cur))
            p95_rim = float(np.percentile(h_rim_cur, 95))
            if p95_rim > p50_rim * 1.35 + 10.0:
                hi_cut = p50_rim * 1.25 + 8.0
                upper_band = rim_mask_loc & (h_arr >= hi_cut)
                main_band = rim_mask_loc & (h_arr < hi_cut)
                upper_encloses = int(np.count_nonzero(upper_band)) >= 30 and _rim_encloses_seed_px(
                    u_arr[upper_band], v_arr[upper_band]
                )
                if upper_encloses:
                    rim_mask_loc = upper_band
                elif (
                    int(np.count_nonzero(main_band)) >= 20
                    and not _rim_encloses_seed_px(u_arr[upper_band], v_arr[upper_band])
                    and _rim_encloses_seed_px(u_arr[main_band], v_arr[main_band])
                ):
                    rim_mask_loc = main_band

        rim_xyz_loc = xyz_arr[rim_mask_loc]
        rim_h_loc = float(max(12.0, min(180.0, np.percentile(h_arr[rim_mask_loc], 92))))
        x_lo, x_hi = float(np.percentile(rim_xyz_loc[:, 0], 5)), float(np.percentile(rim_xyz_loc[:, 0], 95))
        y_lo, y_hi = float(np.percentile(rim_xyz_loc[:, 1], 5)), float(np.percentile(rim_xyz_loc[:, 1], 95))
        sx_loc, sy_loc = max(0.0, x_hi - x_lo), max(0.0, y_hi - y_lo)

        if thin_wide_mode:
            # 宽口薄壁浅盒兜底必须同时满足：像素包围查询中心 + 开口跨度 >=55mm + 中心确实中空低陷，
            # 严防空桌面旁邻近容器或实心小物体误触发。
            if not encloses_loc or max(sx_loc, sy_loc) < 55.0 or rim_h_loc < 15.0:
                return None
            center_mask = (
                (np.abs(u_arr - u_seed_cal) <= 0.05 * geom.img_w)
                & (np.abs(v_arr - v_seed_cal) <= 0.05 * geom.img_h)
            )
            if int(np.count_nonzero(center_mask)) >= 15:
                if float(np.median(h_arr[center_mask])) >= rim_h_loc * 0.55:
                    return None

        return {
            "rim_height_mm": round(rim_h_loc, 1),
            "rim_center_xy_mm": [round(0.5 * (x_lo + x_hi), 1), round(0.5 * (y_lo + y_hi), 1)],
            "rim_bounds_xy_mm": [round(x_lo, 1), round(x_hi, 1), round(y_lo, 1), round(y_hi, 1)],
            "rim_span_xy_mm": [round(sx_loc, 1), round(sy_loc, 1)],
            "rim_encloses_seed": encloses_loc,
        }

    p90 = float(np.percentile(h_rel, 90))
    rim_info: dict[str, Any] | None = None
    if p90 >= 12.0:
        rim_info = _extract_rim_from_roi(xyz, u_cal, v_cal, h_rel, thin_wide_mode=False)
        if rim_info is None:
            return {
                "reliable": False,
                "reason": "too_few_rim_points",
                "valid_ratio": round(valid_ratio, 3),
                "depth_scale_mm": scale,
            }
    else:
        # 宽口薄壁浅盒回退：先在主 ROI 检查 <10% 面积薄壁，再扩窗至 ±24% 搜索完整包围查询中心的浅盒四壁
        rim_info = _extract_rim_from_roi(xyz, u_cal, v_cal, h_rel, thin_wide_mode=True)
        if rim_info is None:
            rad_x2 = int(round(0.24 * dw))
            rad_y2 = int(round(0.24 * dh))
            xyz2, u2, v2, vr2 = _project_roi_to_base(
                depth_frame,
                geom,
                int(u_px - rad_x2),
                int(u_px + rad_x2),
                int(v_px - rad_y2),
                int(v_px + rad_y2),
                scale_mm=scale,
            )
            if xyz2.shape[0] > 0 and scan_ticks_rim is not None:
                keep2 = filter_robot_self_points(xyz2, scan_ticks_rim, is_hover=False)
                xyz2, u2, v2 = xyz2[keep2], u2[keep2], v2[keep2]
            if vr2 >= MIN_RELIABLE_VALID_RATIO and xyz2.shape[0] >= 80:
                h_rel2 = _relative_heights_mm(xyz2, geom) - table_bias
                rim_info = _extract_rim_from_roi(xyz2, u2, v2, h_rel2, thin_wide_mode=True)
                if rim_info is not None:
                    clipped_edges = []
                    if int(u_px - rad_x2) <= 2:
                        clipped_edges.append("left")
                    if int(u_px + rad_x2) >= dw - 2:
                        clipped_edges.append("right")
                    if int(v_px - rad_y2) <= 2:
                        clipped_edges.append("top")
                    if int(v_px + rad_y2) >= dh - 2:
                        clipped_edges.append("bottom")
                    valid_ratio = vr2
        if rim_info is None:
            return {
                "reliable": True,
                "is_elevated": False,
                "rim_height_mm": 0.0,
                "valid_ratio": round(valid_ratio, 3),
                "depth_scale_mm": scale,
            }

    return {
        "reliable": True,
        "is_elevated": True,
        **rim_info,
        "clipped_edges": clipped_edges,
        "valid_ratio": round(valid_ratio, 3),
        "depth_scale_mm": scale,
    }


def render_depth_colormap_jpeg(
    depth_frame: DepthFrame,
    *,
    min_mm: float = 70.0,
    max_mm: float = 420.0,
    quality: int = 78,
) -> bytes:
    """用纯 NumPy + Pillow 将 16-bit 深度帧渲染为直观伪彩预览 JPEG（近暖红黄、中绿青、远深蓝、空洞深灰）。"""
    d_mm = depth_frame.depth_mm()
    valid = (d_mm >= DEPTH_MIN_VALID_MM) & (d_mm <= DEPTH_MAX_VALID_MM)
    span = max(10.0, float(max_mm) - float(min_mm))
    # 归一化到 [0, 1]：0 = 最近（暖红），1 = 最远（深蓝）
    t = np.clip((d_mm - float(min_mm)) / span, 0.0, 1.0)

    r = np.clip(1.5 - np.abs(4.0 * t - 1.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * t - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * t - 3.0), 0.0, 1.0)
    # t 接近 0 时保持偏红亮色
    r = np.where(t < 0.25, 0.85 + 0.6 * t, r)

    rgb = np.zeros((d_mm.shape[0], d_mm.shape[1], 3), dtype=np.uint8)
    rgb[:, :, 0] = np.where(valid, (r * 255.0).astype(np.uint8), 26)
    rgb[:, :, 1] = np.where(valid, (g * 255.0).astype(np.uint8), 30)
    rgb[:, :, 2] = np.where(valid, (b * 255.0).astype(np.uint8), 38)

    img = Image.fromarray(rgb, mode="RGB")
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=max(40, min(95, int(quality))))
    return buf.getvalue()


# ==============================================================================
# 阶段 2 / 3 / 4：6-DoF 外参、悬停近距 3D 自动精对准、2.5D 高度图避障与点云导出
# ==============================================================================


def _wrist_tf_mm(ticks: dict[int, int]) -> np.ndarray:
    """获取指定关节刻度下的 J5 腕部 4x4 齐次变换矩阵（平移单位换算为 mm）。"""
    from so101.kinematics.fk import fk_wrist_tf_ticks

    raw = np.asarray(fk_wrist_tf_ticks(ticks), dtype=np.float64).reshape(4, 4)
    out = raw.copy()
    out[:3, 3] *= 1000.0
    return out


def compute_cam_in_wrist_tf(calib: dict[str, Any] | None) -> np.ndarray | None:
    """推导或读取 6-DoF 眼在手上外参 T_wrist_cam（4x4，平移单位 mm）。

    - 若标定数据已存储显式 cam_in_ee_tf 则直接复用；
    - 否则自动由扫描位单应反解的 T_base_cam(scan) 与 FK T_base_wrist(scan) 刚体求逆推导，
      零额外标定步骤即可支持任意机械臂位姿（如正上方 7-15cm 悬停位）的实时 3D 反投影。
    """
    if not isinstance(calib, dict):
        return None
    explicit = calib.get("cam_in_ee_tf")
    if explicit is not None:
        try:
            mat = np.asarray(explicit, dtype=np.float64).reshape(4, 4)
            if np.all(np.isfinite(mat)) and abs(float(np.linalg.det(mat[:3, :3])) - 1.0) < 0.08:
                return mat
        except Exception:
            pass

    geom = build_scan_depth_geometry(calib)
    raw_st = calib.get("scan_ticks")
    if geom is None or not isinstance(raw_st, dict) or not raw_st:
        return None
    try:
        scan_ticks = {int(k): int(v) for k, v in raw_st.items()}
        t_b_w = _wrist_tf_mm(scan_ticks)
        t_b_c = np.eye(4, dtype=np.float64)
        t_b_c[:3, :3] = geom.r_c2b
        t_b_c[:3, 3] = geom.c_base
        t_w_c = np.linalg.inv(t_b_w) @ t_b_c
        if not np.all(np.isfinite(t_w_c)):
            return None
        return t_w_c
    except Exception:
        return None


def camera_pose_at_ticks(
    calib: dict[str, Any] | None,
    curr_ticks: dict[int, int] | None,
    *,
    require_wrist: bool = False,
) -> ScanDepthGeometry | None:
    """将扫描位内参与 6-DoF 外参 T_wrist_cam 推广到机械臂任意关节刻度 curr_ticks。

    当 require_wrist=True 时（如非扫描位悬停 3D 精对准），若无法计算当前真实腕部外参则直接返回 None，
    严禁静默回退到扫描位外参导致三维坐标错位。
    """
    base_geom = build_scan_depth_geometry(calib)
    if base_geom is None:
        return None
    if not curr_ticks:
        return None if require_wrist else base_geom
    t_w_c = compute_cam_in_wrist_tf(calib)
    if t_w_c is None:
        return None if require_wrist else base_geom
    try:
        t_b_w = _wrist_tf_mm(curr_ticks)
        t_b_c = t_b_w @ t_w_c
        return ScanDepthGeometry(
            fx=base_geom.fx,
            fy=base_geom.fy,
            cx=base_geom.cx,
            cy=base_geom.cy,
            img_w=base_geom.img_w,
            img_h=base_geom.img_h,
            r_c2b=t_b_c[:3, :3].copy(),
            c_base=t_b_c[:3, 3].copy(),
            z_table=base_geom.z_table,
            table_plane=base_geom.table_plane,
            dist_coeffs=base_geom.dist_coeffs,
            depth_z_bias_mm=base_geom.depth_z_bias_mm,
            physical_table_plane=base_geom.physical_table_plane,
        )
    except Exception:
        return None if require_wrist else base_geom


def analyze_hover_target_3d(
    depth_frame: DepthFrame | None,
    curr_ticks: dict[int, int],
    calib: dict[str, Any] | None,
    expected_obj_xy_mm: tuple[float, float],
    *,
    preferred_roll_deg: float = 0.0,
    expected_obj_height_mm: float | None = None,
    off_center_grasp: bool = False,
) -> dict[str, Any]:
    """在正上方 7-15cm 悬停黄金区对目标做亚毫米级 3D 质心纠偏、真实尺寸复核与自动主轴 roll_deg 求解。

    - 自动过滤近距盲区与高于指尖的夹爪自身遮挡点；
    - 对细长/非对称物体做 2D PCA 主轴提取并自动解算垂直短边抓取角，无需 VLM 手动标注首尾端点；
    - 识别中空开口容器（杯/碗/盒）特征；深度不可靠时返回 reliable=False 零影响回退。
    """
    if depth_frame is None or calib is None:
        return {"reliable": False, "reason": "no_depth_or_calib"}
    # 真机手眼标定均包含 scan_ticks，强制要求解析当前真实腕部外参，严禁静默回退扫描位；
    # 仅无 scan_ticks 的纯仿真/单测构造保持兼容回退。
    has_scan_ticks = isinstance(calib.get("scan_ticks"), dict) and len(calib["scan_ticks"]) >= 5
    geom = camera_pose_at_ticks(calib, curr_ticks, require_wrist=has_scan_ticks)
    if geom is None:
        return {"reliable": False, "reason": "invalid_pose_geometry"}

    dh, dw = depth_frame.depth_u16.shape
    hover_expected_dz = max(65.0, float(geom.c_base[2] - geom.z_table))
    scale = verify_depth_scale_mm(
        depth_frame.depth_u16,
        float(depth_frame.depth_scale_mm) if depth_frame.depth_scale_mm > 0 else 0.1,
        calib,
        expected_dz_mm=hover_expected_dz,
    )
    # 悬停视角聚焦画面中核 76%，规避边缘畸变
    xyz, _, _, valid_ratio = _project_roi_to_base(
        depth_frame,
        geom,
        int(dw * 0.12),
        int(dw * 0.88),
        int(dh * 0.12),
        int(dh * 0.88),
        scale_mm=scale,
    )
    if valid_ratio < 0.28 or xyz.shape[0] < 80:
        return {"reliable": False, "reason": "low_valid_ratio", "valid_ratio": round(valid_ratio, 3)}

    # 若预期物体顶面进入 D405 70mm 立体盲区，顶高不可信（防止把 66mm 球截成 24mm 压低抓深），
    # 但物体中下部/赤道外缘仍在 72mm+ 清晰区内，仍可提取高精度 XY 贴边外缘 jaw_edge_3d！
    top_in_blind_zone = False
    est_cam_to_top: float | None = None
    if expected_obj_height_mm is not None and float(expected_obj_height_mm) > 0.0:
        est_cam_to_top = float(geom.c_base[2]) - (float(geom.z_table) + float(expected_obj_height_mm))
        if est_cam_to_top < 40.0:
            return {
                "reliable": False,
                "reason": "inside_min_stereo_range",
                "est_cam_to_top_mm": round(est_cam_to_top, 1),
                "valid_ratio": round(valid_ratio, 3),
            }
        if est_cam_to_top < 72.0:
            top_in_blind_zone = True

    # 剔除距离相机光心过近（<72mm）、高度超出相机下方安全区以及机械臂自身夹爪包络内的点
    cam_dists = np.linalg.norm(xyz - geom.c_base, axis=1)
    max_obj_z = float(geom.c_base[2]) - 55.0
    keep_mask = (cam_dists >= 72.0) & (cam_dists <= 360.0) & (xyz[:, 2] <= max_obj_z)
    keep_mask &= filter_robot_self_points(xyz, curr_ticks, is_hover=True)
    xyz = xyz[keep_mask]
    if xyz.shape[0] < 60:
        return {
            "reliable": False,
            "reason": "inside_min_stereo_range" if top_in_blind_zone else "too_few_valid_points",
            "valid_ratio": round(valid_ratio, 3),
        }

    h_raw = _relative_heights_mm(xyz, geom)
    # 用标定桌面带内中位数消除残余 Z 偏置（杜绝 q12 负拖尾把整张桌面抬成前景噪点）
    table_bias = _estimate_table_bias_from_h(h_raw)
    h_rel = h_raw - table_bias

    exp_x, exp_y = float(expected_obj_xy_mm[0]), float(expected_obj_xy_mm[1])
    exp_h_val = float(expected_obj_height_mm) if (expected_obj_height_mm is not None and float(expected_obj_height_mm) > 0.0) else None
    h_seed_ceil = (
        min(185.0, max(exp_h_val * 1.65 + 16.0, exp_h_val + 28.0))
        if exp_h_val is not None
        else 185.0
    )

    def _extract_cluster(pts_xyz: np.ndarray, pts_h: np.ndarray) -> tuple[dict[str, Any] | None, np.ndarray | None, np.ndarray | None, float, float, float, float, np.ndarray, np.ndarray]:
        xy_d = np.hypot(pts_xyz[:, 0] - exp_x, pts_xyz[:, 1] - exp_y)
        # 近核优先逐级扩圈选种：先在预期目标紧邻小核（36mm）内确定局部顶高与中心，
        # 彻底杜绝 50~78mm 外的更高物体或容器框壁拉高 r_top 后反手过滤掉正下方真实目标
        core_radii = (36.0, 48.0, 78.0) if off_center_grasp else (36.0, 56.0, 78.0)
        n_fg = None
        seed_used_h_ceil = False
        for h_cap in ((h_seed_ceil, 185.0) if h_seed_ceil < 184.5 else (185.0,)):
            for rad in core_radii:
                cand_fg = (pts_h >= 5.0) & (pts_h <= h_cap) & (xy_d <= rad)
                min_pts = 25 if (off_center_grasp and rad <= 48.0) else 35
                if int(np.count_nonzero(cand_fg)) >= min_pts:
                    n_fg = cand_fg
                    seed_used_h_ceil = h_cap < 184.5
                    break
            if n_fg is not None:
                break
        if n_fg is None:
            return (
                {
                    "reliable": False,
                    "reason": "inside_min_stereo_range" if top_in_blind_zone else "no_hover_foreground",
                    "valid_ratio": round(valid_ratio, 3),
                },
                None, None, 0.0, 0.0, 0.0, 0.0, np.zeros(2), np.zeros(2),
            )
        r_top = float(np.percentile(pts_h[n_fg], 92))
        h_fl = 4.5 if r_top < 14.0 else max(8.0, min(18.0, r_top * 0.30))
        if off_center_grasp:
            ax, ay = exp_x, exp_y
            c_r = 36.0
        else:
            c_mask = n_fg & (pts_h >= max(h_fl, r_top * 0.48))
            r_xy = np.median(pts_xyz[c_mask if int(np.count_nonzero(c_mask)) >= 20 else n_fg, :2], axis=0)
            ax, ay = float(r_xy[0]), float(r_xy[1])
            c_r = max(26.0, min(52.0, r_top * 0.95 + 14.0))
        f_h_cap = h_seed_ceil if seed_used_h_ceil else 185.0
        f_mask = (pts_h >= h_fl) & (pts_h <= f_h_cap) & (np.hypot(pts_xyz[:, 0] - ax, pts_xyz[:, 1] - ay) <= c_r)
        if int(np.count_nonzero(f_mask)) < 30 and f_h_cap < 184.5:
            f_mask = (pts_h >= h_fl) & (pts_h <= 185.0) & (np.hypot(pts_xyz[:, 0] - ax, pts_xyz[:, 1] - ay) <= c_r)
        if int(np.count_nonzero(f_mask)) < 30:
            return {"reliable": False, "reason": "too_few_cluster_points", "fg_points": int(np.count_nonzero(f_mask))}, None, None, 0.0, 0.0, 0.0, 0.0, np.zeros(2), np.zeros(2)
        f_xyz = pts_xyz[f_mask]
        f_h = pts_h[f_mask]
        h_mm = float(max(4.0, min(160.0, np.percentile(f_h, 93))))
        obb_h = compute_oriented_footprint_2d(f_xyz[:, :2])
        w_mm = float(obb_h["width_mm"])
        l_mm = float(obb_h["length_mm"])
        maj_v = obb_h["major_vec"]
        min_v = obb_h["minor_vec"]
        return None, f_xyz, f_h, h_mm, w_mm, l_mm, float(obb_h["elongation"]), maj_v, min_v

    err_c, fg_xyz, fg_h, height_mm, width_mm, length_mm, elongation, major_vec, minor_vec = _extract_cluster(xyz, h_rel)
    if err_c is not None or fg_xyz is None or fg_h is None:
        return err_c or {"reliable": False, "reason": "no_hover_foreground"}

    # 若顶部混入孤立立体尖刺/近距爪影（如 6x14mm 却高 70~100mm），先裁掉尖刺高度带并尝试恢复下方真实物体点云
    if length_mm < 16.0 and height_mm > length_mm * 2.6 + 10.0:
        spike_ceil = max(12.0, min(height_mm - 14.0, height_mm * 0.62))
        below_mask = h_rel <= spike_ceil
        if int(np.count_nonzero(below_mask)) >= 60:
            err_b, b_xyz, b_h, b_hmm, b_wmm, b_lmm, b_el, b_maj, b_min = _extract_cluster(xyz[below_mask], h_rel[below_mask])
            if err_b is None and b_xyz is not None and b_h is not None and not (b_lmm < 16.0 and b_hmm > b_lmm * 2.6 + 10.0):
                fg_xyz, fg_h = b_xyz, b_h
                height_mm, width_mm, length_mm, elongation = b_hmm, b_wmm, b_lmm, b_el
                major_vec, minor_vec = b_maj, b_min

    fg_cnt = int(fg_xyz.shape[0])
    # 物理高度一致性护栏：悬停时物体顶部绝不可能高于当前指尖高度；
    # 若混入指尖以上爪影/近距噪点，先裁掉指尖以上高度带并尝试重新聚类恢复下方真实物体。
    try:
        from so101.kinematics.fk import fk_ticks

        tip_h_above_table = float(fk_ticks(curr_ticks)["z_mm"]) - float(geom.z_table)
        if tip_h_above_table > 15.0 and height_mm > tip_h_above_table - 4.0:
            tip_ceil = max(8.0, tip_h_above_table - 6.0)
            below_tip_mask = h_rel <= tip_ceil
            recovered = False
            if int(np.count_nonzero(below_tip_mask)) >= 60:
                err_t, t_xyz, t_h, t_hmm, t_wmm, t_lmm, t_el, t_maj, t_min = _extract_cluster(
                    xyz[below_tip_mask], h_rel[below_tip_mask]
                )
                if (
                    err_t is None
                    and t_xyz is not None
                    and t_h is not None
                    and t_hmm <= tip_h_above_table - 4.0
                ):
                    fg_xyz, fg_h = t_xyz, t_h
                    height_mm, width_mm, length_mm, elongation = t_hmm, t_wmm, t_lmm, t_el
                    major_vec, minor_vec = t_maj, t_min
                    fg_cnt = int(fg_xyz.shape[0])
                    recovered = True
            if not recovered:
                return {
                    "reliable": False,
                    "reason": "height_exceeds_tip_z",
                    "height_mm": round(height_mm, 1),
                    "tip_h_above_table_mm": round(tip_h_above_table, 1),
                }
    except Exception:
        pass

    xy_pts = fg_xyz[:, :2]
    # 物理纵横比护栏：拦截悬停深度图中的孤立悬浮尖刺/爪影噪点（如仅 6x7.8mm 水平小点却报出 51.5mm 高）
    if length_mm < 16.0 and height_mm > length_mm * 2.6 + 10.0:
        return {
            "reliable": False,
            "reason": "spurious_depth_spike",
            "height_mm": round(height_mm, 1),
            "width_mm": round(width_mm, 1),
            "length_mm": round(length_mm, 1),
            "fg_points": fg_cnt,
            "valid_ratio": round(valid_ratio, 3),
        }

    obb_final = compute_oriented_footprint_2d(xy_pts)
    box_c = obb_final["box_center_xy"]
    max_span_mm = float(obb_final["max_span_mm"])
    cx = float(box_c[0])
    cy = float(box_c[1])
    dx = cx - exp_x
    dy = cy - exp_y
    delta_norm = float(math.hypot(dx, dy))

    # 中空容器识别：真杯/碗须同时满足宽 >=28mm、高 >=48mm、近圆形（elongation<=1.38）且外环高壁覆盖中心四周 >=3 个象限，
    # 杜绝带孔/凹槽的矮 3D 打印零件（如 29×41mm）被误判成水杯导致自动垂降断链停顿 7s+
    is_hollow = False
    if width_mm >= 28.0 and height_mm >= 48.0 and elongation <= 1.38:
        dx_c = xyz[:, 0] - cx
        dy_c = xyz[:, 1] - cy
        r_from_c = np.hypot(dx_c, dy_c)
        inner_pts = h_rel[r_from_c <= max(7.0, width_mm * 0.22)]
        outer_mask = (r_from_c >= max(10.0, width_mm * 0.32)) & (r_from_c <= max(18.0, width_mm * 0.56))
        outer_pts = h_rel[outer_mask]
        if inner_pts.size >= 15 and outer_pts.size >= 25:
            inner_med = float(np.median(inner_pts))
            outer_p85 = float(np.percentile(outer_pts, 85))
            if outer_p85 - inner_med >= 18.0 and inner_med <= height_mm * 0.65:
                high_outer = outer_mask & (h_rel >= inner_med + 12.0)
                if int(np.count_nonzero(high_outer)) >= 20:
                    q_dx = dx_c[high_outer]
                    q_dy = dy_c[high_outer]
                    quads = sum(
                        int(np.count_nonzero(cond)) >= 4
                        for cond in (
                            (q_dx >= 0.0) & (q_dy >= 0.0),
                            (q_dx < 0.0) & (q_dy >= 0.0),
                            (q_dx < 0.0) & (q_dy < 0.0),
                            (q_dx >= 0.0) & (q_dy < 0.0),
                        )
                    )
                    if quads >= 3:
                        is_hollow = True

    jaw_edge_3d: dict[str, Any] | None = None
    try:
        from so101.kinematics.fk import fk_ticks, jaw_opening_dir_world

        tip_now = fk_ticks(curr_ticks)
        jex, jey, _ = jaw_opening_dir_world(curr_ticks)
        jaw_edge_3d = measure_jaw_axis_edges_mm(
            fg_xyz,
            (float(tip_now["x_mm"]), float(tip_now["y_mm"])),
            (jex, jey),
            cross_band_mm=max(24.0, min(42.0, width_mm * 0.65)),
        )
    except Exception:
        jaw_edge_3d = None

    # 通用短边最优抓取角求解：只要物体存在显著短边（细长/偏长），或当前腕角跨过对角线比最优短边宽 >=6.5mm 且 >=14%
    # （如斜放玩偶、方盒等），即自动解算使两爪沿最短边张合的 roll_deg；圆球因各向跨度一致不触发转腕
    live_jaw_span = float(jaw_edge_3d["span_mm"]) if isinstance(jaw_edge_3d, dict) else 0.0
    short_side_clear = elongation >= 1.28 and (length_mm - width_mm) >= 7.0
    diagonal_saving = live_jaw_span > 0.0 and (live_jaw_span - width_mm) >= 6.5 and width_mm <= live_jaw_span * 0.86
    rec_roll: float | None = None
    if (short_side_clear or diagonal_saving) and length_mm >= 24.0 and width_mm <= 68.0 and not is_hollow:
        try:
            from so101 import kinematics

            solved_r, rotated, _ = kinematics.solve_perpendicular_roll_deg(
                cx,
                cy,
                float(geom.z_table) + max(35.0, height_mm + 20.0),
                float(major_vec[0]) * length_mm,
                float(major_vec[1]) * length_mm,
                pitch_deg=90.0,
                preferred_roll_deg=float(preferred_roll_deg),
                seed_ticks=curr_ticks,
                deadband_deg=8.0,
            )
            if rotated:
                rec_roll = float(solved_r)
        except Exception:
            rec_roll = None

    return {
        "reliable": not top_in_blind_zone,
        "reason": "inside_min_stereo_range" if top_in_blind_zone else None,
        "height_reliable": not top_in_blind_zone,
        "est_cam_to_top_mm": round(est_cam_to_top, 1) if est_cam_to_top is not None else None,
        "center_xy_mm": [round(cx, 1), round(cy, 1)],
        "delta_xy_mm": [round(dx, 1), round(dy, 1)],
        "delta_norm_mm": round(delta_norm, 1),
        "height_mm": round(height_mm, 1),
        "width_mm": round(width_mm, 1),
        "length_mm": round(length_mm, 1),
        "max_span_mm": round(max_span_mm, 1),
        "span_saving_mm": float(obb_final["span_saving_mm"]),
        "elongation": elongation,
        "major_axis_xy": [round(float(major_vec[0]), 4), round(float(major_vec[1]), 4)],
        "short_axis_xy": [round(float(minor_vec[0]), 4), round(float(minor_vec[1]), 4)],
        "recommended_roll_deg": rec_roll,
        "off_center_grasp": bool(off_center_grasp),
        "is_hollow_container": is_hollow,
        "table_bias_mm": round(float(table_bias), 1),
        "jaw_edge_3d": jaw_edge_3d,
        "valid_ratio": round(valid_ratio, 3),
        "fg_points": fg_cnt,
    }


@dataclass(frozen=True)
class WorkspaceElevationMap:
    """工作区 2.5D 高度栅格图（5mm 分辨率），用于任意路径动态避障与复杂规划器 3D 场景摘要。"""

    grid_h_mm: np.ndarray  # shape (nx, ny), 相对桌面高度 (mm)，无观测格为 0.0
    x_min_mm: float
    y_min_mm: float
    cell_mm: float
    z_table_mm: float
    valid_cells: int

    def query_corridor_max_z(
        self,
        xy_start: tuple[float, float],
        xy_end: tuple[float, float],
        *,
        half_width_mm: float = 36.0,
        end_exclusion_mm: float = 26.0,
    ) -> float:
        """查询从 xy_start 到 xy_end 直线飞行走廊内的最高障碍物高度（相对桌面 mm）。"""
        nx, ny = self.grid_h_mm.shape
        x0, y0 = float(xy_start[0]), float(xy_start[1])
        x1, y1 = float(xy_end[0]), float(xy_end[1])
        seg_dx, seg_dy = x1 - x0, y1 - y0
        seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy
        if seg_len2 < 25.0:
            return 0.0

        ix_arr, iy_arr = np.nonzero(self.grid_h_mm >= 10.0)
        if ix_arr.size == 0:
            return 0.0
        cx = self.x_min_mm + (ix_arr.astype(np.float64) + 0.5) * self.cell_mm
        cy = self.y_min_mm + (iy_arr.astype(np.float64) + 0.5) * self.cell_mm

        # 排除起终点自身紧邻区域，仅关注途经走廊中的障碍物
        d_start = np.hypot(cx - x0, cy - y0)
        d_end = np.hypot(cx - x1, cy - y1)
        t = np.clip(((cx - x0) * seg_dx + (cy - y0) * seg_dy) / seg_len2, 0.0, 1.0)
        px = x0 + t * seg_dx
        py = y0 + t * seg_dy
        d_seg = np.hypot(cx - px, cy - py)

        in_corridor = (d_seg <= float(half_width_mm)) & (d_start >= float(end_exclusion_mm)) & (d_end >= float(end_exclusion_mm))
        if not np.any(in_corridor):
            return 0.0
        hs = self.grid_h_mm[ix_arr[in_corridor], iy_arr[in_corridor]]
        # 取 95% 分位防单个毛刺像素引发无效过高抬升
        return round(float(np.percentile(hs, 95)), 1)

    def extract_scene_height_summary(
        self,
        *,
        min_height_mm: float = 14.0,
        max_items: int = 6,
    ) -> list[dict[str, float]]:
        """提取桌面显著凸起物体/容器的通用 3D 位置与真实顶高摘要（供复杂任务 Planner 使用）。"""
        nx, ny = self.grid_h_mm.shape
        mask = self.grid_h_mm >= float(min_height_mm)
        visited = np.zeros((nx, ny), dtype=bool)
        blobs: list[dict[str, float]] = []
        for ix in range(nx):
            for iy in range(ny):
                if not mask[ix, iy] or visited[ix, iy]:
                    continue
                stack = [(ix, iy)]
                visited[ix, iy] = True
                cells: list[tuple[int, int]] = []
                while stack:
                    cx_i, cy_i = stack.pop()
                    cells.append((cx_i, cy_i))
                    for dx_i, dy_i in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                        nx_i, ny_i = cx_i + dx_i, cy_i + dy_i
                        if 0 <= nx_i < nx and 0 <= ny_i < ny and mask[nx_i, ny_i] and not visited[nx_i, ny_i]:
                            visited[nx_i, ny_i] = True
                            stack.append((nx_i, ny_i))
                # 至少 4 个 5mm 网格（约 >=100mm²）才视为真实物体，过滤孤立噪点
                if len(cells) < 4:
                    continue
                xs = np.array([self.x_min_mm + (c[0] + 0.5) * self.cell_mm for c in cells])
                ys = np.array([self.y_min_mm + (c[1] + 0.5) * self.cell_mm for c in cells])
                hs = np.array([float(self.grid_h_mm[c[0], c[1]]) for c in cells])
                span = float(max(np.ptp(xs) + self.cell_mm, np.ptp(ys) + self.cell_mm))
                blobs.append(
                    {
                        "x_mm": round(float(np.mean(xs)), 1),
                        "y_mm": round(float(np.mean(ys)), 1),
                        "height_mm": round(float(np.percentile(hs, 92)), 1),
                        "span_mm": round(span, 1),
                    }
                )
        blobs.sort(key=lambda b: b["height_mm"], reverse=True)
        return blobs[:max_items]


def build_elevation_map(
    depth_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    *,
    cell_mm: float = 5.0,
    x_bounds_mm: tuple[float, float] = (90.0, 415.0),
    y_bounds_mm: tuple[float, float] = (-245.0, 245.0),
) -> WorkspaceElevationMap | None:
    """将扫描位深度帧快速投影为工作区 2.5D 高度栅格图（约 3~5ms）。"""
    if depth_frame is None or calib is None:
        return None
    geom = build_scan_depth_geometry(calib)
    if geom is None:
        return None

    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)
    dh, dw = depth_frame.depth_u16.shape
    step = 2 if dw >= 480 else 1
    sub_u16 = depth_frame.depth_u16[::step, ::step]
    d_mm = sub_u16.astype(np.float64) * scale
    mask = (d_mm >= DEPTH_MIN_VALID_MM) & (d_mm <= DEPTH_MAX_VALID_MM)
    if int(np.count_nonzero(mask)) < 200:
        return None

    vs, us = np.nonzero(mask)
    sx = geom.img_w / float(dw)
    sy = geom.img_h / float(dh)
    u_cal = (us.astype(np.float64) * step) * sx
    v_cal = (vs.astype(np.float64) * step) * sy
    z_c = d_mm[mask]
    x_c = (u_cal - geom.cx) * z_c / geom.fx
    y_c = (v_cal - geom.cy) * z_c / geom.fy
    p_cam = np.column_stack([x_c, y_c, z_c])
    xyz = (p_cam @ geom.r_c2b.T) + geom.c_base

    x_lo, x_hi = float(x_bounds_mm[0]), float(x_bounds_mm[1])
    y_lo, y_hi = float(y_bounds_mm[0]), float(y_bounds_mm[1])
    in_ws = (xyz[:, 0] >= x_lo) & (xyz[:, 0] < x_hi) & (xyz[:, 1] >= y_lo) & (xyz[:, 1] < y_hi)
    scan_ticks_em = _scan_ticks_from_calib(calib)
    if scan_ticks_em is not None:
        in_ws &= filter_robot_self_points(xyz, scan_ticks_em, is_hover=False)
    xyz = xyz[in_ws]
    if xyz.shape[0] < 150:
        return None

    h_raw = _relative_heights_mm(xyz, geom)
    bias = _estimate_table_bias_from_h(h_raw)
    h_rel = np.clip(h_raw - bias, 0.0, 200.0)

    nx = max(1, int(math.ceil((x_hi - x_lo) / cell_mm)))
    ny = max(1, int(math.ceil((y_hi - y_lo) / cell_mm)))
    ix = np.clip(((xyz[:, 0] - x_lo) / cell_mm).astype(np.int32), 0, nx - 1)
    iy = np.clip(((xyz[:, 1] - y_lo) / cell_mm).astype(np.int32), 0, ny - 1)

    # 向量化统计每格计数与最大高度，剔除仅 1 个孤立点构成的飞点噪点
    flat_idx = ix * ny + iy
    counts = np.bincount(flat_idx, minlength=nx * ny)
    grid_max = np.zeros(nx * ny, dtype=np.float32)
    np.maximum.at(grid_max, flat_idx, h_rel.astype(np.float32))
    grid_max[counts < 2] = 0.0
    grid_2d = grid_max.reshape((nx, ny))
    return WorkspaceElevationMap(
        grid_h_mm=grid_2d,
        x_min_mm=x_lo,
        y_min_mm=y_lo,
        cell_mm=float(cell_mm),
        z_table_mm=float(geom.z_table),
        valid_cells=int(np.count_nonzero(counts >= 2)),
    )


def verify_depth_region_delta(
    before_frame: DepthFrame | None,
    after_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    center_xy_mm: tuple[float, float],
    *,
    radius_mm: float = 34.0,
    ticks: dict[int, int] | None = None,
) -> dict[str, Any]:
    """对比抓放前后同一工作区局部的深度高度差分，实现毫秒级物理离桌/入容器校验。"""
    if before_frame is None or after_frame is None or calib is None:
        return {"reliable": False, "reason": "missing_frame_or_calib"}
    geom = camera_pose_at_ticks(calib, ticks) if ticks else build_scan_depth_geometry(calib)
    if geom is None:
        return {"reliable": False, "reason": "invalid_geometry"}

    cx, cy = float(center_xy_mm[0]), float(center_xy_mm[1])
    self_ticks = ticks or _scan_ticks_from_calib(calib)
    res_h: list[float] = []
    for frame in (before_frame, after_frame):
        scale = verify_depth_scale_mm(frame.depth_u16, frame.depth_scale_mm, calib)
        dh, dw = frame.depth_u16.shape
        xyz, _, _, vr = _project_roi_to_base(frame, geom, 0, dw, 0, dh, scale_mm=scale)
        if xyz.shape[0] > 0 and self_ticks is not None:
            xyz = xyz[filter_robot_self_points(xyz, self_ticks, is_hover=bool(ticks))]
        if vr < 0.20 or xyz.shape[0] < 100:
            return {"reliable": False, "reason": "low_valid_ratio"}
        h_raw = _relative_heights_mm(xyz, geom)
        bias = _estimate_table_bias_from_h(h_raw)
        h_rel = h_raw - bias
        in_r = np.hypot(xyz[:, 0] - cx, xyz[:, 1] - cy) <= float(radius_mm)
        if int(np.count_nonzero(in_r)) < 18:
            return {"reliable": False, "reason": "too_few_region_points"}
        res_h.append(float(np.percentile(h_rel[in_r], 90)))

    h_before, h_after = res_h[0], res_h[1]
    delta = h_after - h_before
    confirmed_removed = h_before >= 10.0 and delta <= -max(6.0, h_before * 0.40)
    confirmed_added = delta >= 8.0
    return {
        "reliable": True,
        "before_h90_mm": round(h_before, 1),
        "after_h90_mm": round(h_after, 1),
        "delta_mm": round(delta, 1),
        "confirmed_removed": confirmed_removed,
        "confirmed_added": confirmed_added,
    }


def extract_pointcloud_for_viewer(
    depth_frame: DepthFrame | None,
    calib: dict[str, Any] | None,
    curr_ticks: dict[int, int] | None = None,
    *,
    max_points: int = 2400,
) -> dict[str, Any]:
    """将当前深度帧投影到机械臂基坐标系并降采样，供前端 3D 控制台 Three.js 轻量渲染。

    坐标单位输出为米（与 RobotViewer.vue 中 URDF 机械臂世界系完全一致）。
    """
    if depth_frame is None or calib is None:
        return {"ok": False, "reason": "no_depth_or_calib", "count": 0, "positions": [], "colors": []}
    geom = camera_pose_at_ticks(calib, curr_ticks) if curr_ticks else build_scan_depth_geometry(calib)
    if geom is None:
        return {"ok": False, "reason": "invalid_geometry", "count": 0, "positions": [], "colors": []}

    scale = verify_depth_scale_mm(depth_frame.depth_u16, depth_frame.depth_scale_mm, calib)
    dh, dw = depth_frame.depth_u16.shape
    step = max(2, int(round(math.sqrt((dh * dw) / max(400.0, float(max_points) * 1.6)))))
    sub_u16 = depth_frame.depth_u16[::step, ::step]
    d_mm = sub_u16.astype(np.float64) * scale
    mask = (d_mm >= DEPTH_MIN_VALID_MM) & (d_mm <= 560.0)
    if int(np.count_nonzero(mask)) < 20:
        return {"ok": False, "reason": "no_valid_points", "count": 0, "positions": [], "colors": []}

    vs, us = np.nonzero(mask)
    sx = geom.img_w / float(dw)
    sy = geom.img_h / float(dh)
    u_cal = (us.astype(np.float64) * step) * sx
    v_cal = (vs.astype(np.float64) * step) * sy
    z_c = d_mm[mask]
    x_c = (u_cal - geom.cx) * z_c / geom.fx
    y_c = (v_cal - geom.cy) * z_c / geom.fy
    p_cam = np.column_stack([x_c, y_c, z_c])
    xyz = (p_cam @ geom.r_c2b.T) + geom.c_base

    # 仅保留机械臂前方合理桌面区域内的点，剔除远处背景杂点
    in_box = (
        (xyz[:, 0] >= 40.0)
        & (xyz[:, 0] <= 420.0)
        & (xyz[:, 1] >= -260.0)
        & (xyz[:, 1] <= 260.0)
        & (xyz[:, 2] >= geom.z_table - 40.0)
        & (xyz[:, 2] <= geom.z_table + 240.0)
    )
    self_ticks_pc = curr_ticks or _scan_ticks_from_calib(calib)
    if self_ticks_pc is not None:
        in_box &= filter_robot_self_points(xyz, self_ticks_pc, is_hover=False)
    xyz = xyz[in_box]
    if xyz.shape[0] == 0:
        return {"ok": False, "reason": "empty_workspace_points", "count": 0, "positions": [], "colors": []}

    if xyz.shape[0] > max_points:
        stride = max(1, xyz.shape[0] // max_points)
        xyz = xyz[::stride][:max_points]

    h_rel = np.clip(_relative_heights_mm(xyz, geom), 0.0, 140.0)
    t = h_rel / 140.0
    # 高度着色：桌面浅蓝灰 -> 中低物体青绿 -> 高物体暖橙红，清晰突出桌面凸起目标
    r = np.clip(0.32 + 0.68 * np.clip((t - 0.12) * 1.8, 0.0, 1.0), 0.0, 1.0)
    g = np.clip(0.58 + 0.35 * (1.0 - np.abs(t - 0.45) * 2.0), 0.0, 1.0)
    b = np.clip(0.85 - 0.72 * t, 0.0, 1.0)

    pos_m = np.round(xyz / 1000.0, 4)
    col_rgb = np.round(np.column_stack([r, g, b]), 3)
    return {
        "ok": True,
        "count": int(pos_m.shape[0]),
        "positions": pos_m.reshape(-1).tolist(),
        "colors": col_rgb.reshape(-1).tolist(),
        "z_table_m": round(float(geom.z_table) / 1000.0, 4),
    }
