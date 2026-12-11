"""单腕部相机桌面手眼标定数学模块（归一化 DLT 单应性矩阵 + 精度评估）。"""
from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import numpy as np


def _normalize_points(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Hartley 点集归一化：平移质心至原点，缩放平均距离至 sqrt(2)。"""
    mean = pts.mean(axis=0)
    shifted = pts - mean
    dist = float(np.mean(np.linalg.norm(shifted, axis=1)))
    scale = (np.sqrt(2.0) / dist) if dist > 1e-9 else 1.0
    t = np.array(
        [
            [scale, 0.0, -scale * mean[0]],
            [0.0, scale, -scale * mean[1]],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    pts_h = np.hstack([pts, np.ones((pts.shape[0], 1), dtype=np.float64)])
    norm_pts = (t @ pts_h.T).T[:, :2]
    return norm_pts, t


def compute_homography(
    uv_points: Sequence[Sequence[float]],
    xy_points: Sequence[Sequence[float]],
) -> np.ndarray:
    """由至少 4 组对应点 (u, v) -> (x_mm, y_mm) 求解 3x3 单应性矩阵 H。"""
    src = np.asarray(uv_points, dtype=np.float64)
    dst = np.asarray(xy_points, dtype=np.float64)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 2 or src.shape[0] < 4:
        raise ValueError("至少需要 4 组二维对应点才能计算单应性矩阵")

    src_n, t_src = _normalize_points(src)
    dst_n, t_dst = _normalize_points(dst)

    rows: list[list[float]] = []
    for (u, v), (x, y) in zip(src_n, dst_n):
        rows.append([-u, -v, -1.0, 0.0, 0.0, 0.0, x * u, x * v, x])
        rows.append([0.0, 0.0, 0.0, -u, -v, -1.0, y * u, y * v, y])
    a = np.asarray(rows, dtype=np.float64)
    _, _, vt = np.linalg.svd(a)
    h_norm = vt[-1].reshape(3, 3)
    h = np.linalg.inv(t_dst) @ h_norm @ t_src
    if abs(float(h[2, 2])) > 1e-12:
        h = h / float(h[2, 2])
    return h


def _raw_pixel_to_robot_xy(homography: Sequence[Sequence[float]] | np.ndarray, u: float, v: float) -> tuple[float, float]:
    """仅用 3x3 平面单应性矩阵将图像像素 (u, v) 映射到机械臂基座桌面坐标 (x_mm, y_mm)。"""
    h = np.asarray(homography, dtype=np.float64).reshape(3, 3)
    vec = h @ np.array([float(u), float(v), 1.0], dtype=np.float64)
    if abs(float(vec[2])) < 1e-12:
        raise ValueError("单应性投影分母接近 0，请重新标定")
    return float(vec[0] / vec[2]), float(vec[1] / vec[2])


def fit_residual_field(
    homography: Sequence[Sequence[float]] | np.ndarray,
    uv_points: Sequence[Sequence[float]],
    xy_points: Sequence[Sequence[float]],
    *,
    max_correction_mm: float = 18.0,
) -> dict[str, Any] | None:
    """在平面单应基础上拟合局部化高斯 RBF 非线性残差补偿场（吸收镜头径向畸变与机械臂近远端形变）。

    相比无衰减薄板样条，高斯核在标定板内部可精准插值消残差，而在标定板外推区平滑衰减回 0，杜绝外推发散。
    """
    if len(uv_points) < 5 or len(uv_points) != len(xy_points):
        return None
    centers: list[list[float]] = []
    residuals: list[list[float]] = []
    max_res = 0.0
    for (u, v), (x_true, y_true) in zip(uv_points, xy_points):
        xb, yb = _raw_pixel_to_robot_xy(homography, float(u), float(v))
        rx = float(x_true) - xb
        ry = float(y_true) - yb
        centers.append([xb, yb])
        residuals.append([rx, ry])
        max_res = max(max_res, float(np.hypot(rx, ry)))

    if max_res < 0.25:
        return None

    c_arr = np.asarray(centers, dtype=np.float64)
    r_arr = np.asarray(residuals, dtype=np.float64)
    n = c_arr.shape[0]
    diff = c_arr[:, None, :] - c_arr[None, :, :]
    dist_sq = np.sum(diff * diff, axis=2)

    # 核宽 sigma 取控制点对间距中位数的 0.65 倍（典型 A4 标定板约 75~95mm），保证内部平滑、外部安全衰减
    upper = dist_sq[np.triu_indices(n, k=1)]
    pos_d = np.sqrt(upper[upper > 1e-6])
    median_d = float(np.median(pos_d)) if pos_d.size else 100.0
    sigma = max(45.0, min(125.0, median_d * 0.65))

    K = np.exp(-dist_sq / (2.0 * sigma * sigma))
    K_reg = K + 0.015 * np.eye(n, dtype=np.float64)
    try:
        weights = np.linalg.solve(K_reg, r_arr)
    except np.linalg.LinAlgError:
        return None
    if not np.all(np.isfinite(weights)):
        return None

    return {
        "kind": "gaussian_rbf_xy",
        "sigma_mm": round(sigma, 2),
        "max_correction_mm": round(float(max_correction_mm), 2),
        "centers_xy": [[round(float(x), 3), round(float(y), 3)] for x, y in c_arr],
        "weights_xy": [[round(float(wx), 4), round(float(wy), 4)] for wx, wy in weights],
    }


def eval_residual_field(
    residual_field: dict[str, Any] | None,
    x_base: float,
    y_base: float,
) -> tuple[float, float]:
    """在单应预测坐标 (x_base, y_base) 处评估平滑非线性残差补偿 (dx_mm, dy_mm)。"""
    if not isinstance(residual_field, dict) or residual_field.get("kind") != "gaussian_rbf_xy":
        return 0.0, 0.0
    centers = residual_field.get("centers_xy")
    weights = residual_field.get("weights_xy")
    sigma = float(residual_field.get("sigma_mm") or 0.0)
    if (
        not isinstance(centers, list)
        or not isinstance(weights, list)
        or len(centers) == 0
        or len(centers) != len(weights)
        or sigma <= 1e-3
    ):
        return 0.0, 0.0

    inv_2s2 = 1.0 / (2.0 * sigma * sigma)
    dx = 0.0
    dy = 0.0
    for c, w in zip(centers, weights):
        if len(c) < 2 or len(w) < 2:
            continue
        ddx = float(x_base) - float(c[0])
        ddy = float(y_base) - float(c[1])
        k = float(np.exp(-(ddx * ddx + ddy * ddy) * inv_2s2))
        dx += k * float(w[0])
        dy += k * float(w[1])

    max_corr = float(residual_field.get("max_correction_mm") or 18.0)
    mag = float(np.hypot(dx, dy))
    if mag > max_corr and mag > 1e-9:
        scale = max_corr / mag
        dx *= scale
        dy *= scale
    return dx, dy


def shift_residual_field_xy(
    residual_field: dict[str, Any] | None,
    dx_mm: float,
    dy_mm: float,
) -> dict[str, Any] | None:
    """平移单应矩阵 (dx_mm, dy_mm) 时同步平移残差场中心，保持坐标一致性。"""
    if not isinstance(residual_field, dict) or residual_field.get("kind") != "gaussian_rbf_xy":
        return None
    centers = residual_field.get("centers_xy")
    if not isinstance(centers, list):
        return None
    out = dict(residual_field)
    out["centers_xy"] = [
        [round(float(c[0]) + float(dx_mm), 3), round(float(c[1]) + float(dy_mm), 3)]
        for c in centers
        if isinstance(c, list) and len(c) >= 2
    ]
    return out


def pixel_to_robot_xy(
    homography: Sequence[Sequence[float]] | np.ndarray,
    u: float,
    v: float,
    residual_field: dict[str, Any] | None = None,
) -> tuple[float, float]:
    """将图像像素 (u, v) 映射到机械臂基坐标系桌面坐标 (x_mm, y_mm)（可选叠加非线性残差补偿场）。"""
    xb, yb = _raw_pixel_to_robot_xy(homography, u, v)
    if residual_field is not None:
        dx, dy = eval_residual_field(residual_field, xb, yb)
        return xb + dx, yb + dy
    return xb, yb


def evaluate_reprojection(
    homography: Sequence[Sequence[float]] | np.ndarray,
    uv_points: Sequence[Sequence[float]],
    xy_points: Sequence[Sequence[float]],
    residual_field: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """评估每组标定点的重投影误差（mm）。"""
    errors: list[float] = []
    for (u, v), (x_true, y_true) in zip(uv_points, xy_points):
        x_pred, y_pred = pixel_to_robot_xy(homography, u, v, residual_field=residual_field)
        err = float(np.hypot(x_pred - x_true, y_pred - y_true))
        errors.append(round(err, 2))
    return {
        "errors_mm": errors,
        "mean_error_mm": round(float(np.mean(errors)), 2) if errors else 0.0,
        "max_error_mm": round(float(np.max(errors)), 2) if errors else 0.0,
    }


def fit_table_plane(xyz_points: Sequence[Sequence[float]]) -> list[float] | None:
    """最小二乘拟合桌面倾斜平面 z(x, y) = a*x + b*y + c（解决近远端高度倾斜与重力下垂）。"""
    pts = np.asarray(xyz_points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 3:
        return None
    A = np.column_stack([pts[:, 0], pts[:, 1], np.ones(pts.shape[0], dtype=np.float64)])
    coef, _, _, _ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    if not np.all(np.isfinite(coef)):
        return None
    return [float(coef[0]), float(coef[1]), float(coef[2])]


def eval_table_z(
    plane: Sequence[float] | None,
    x_mm: float,
    y_mm: float,
    fallback_z: float = 0.0,
) -> float:
    """根据拟合平面估算指定 (x, y) 处的真实桌面高度 Z。"""
    if plane is not None and len(plane) == 3:
        a, b, c = float(plane[0]), float(plane[1]), float(plane[2])
        if all(np.isfinite([a, b, c])):
            return a * float(x_mm) + b * float(y_mm) + c
    return float(fallback_z)


def shift_homography_xy(
    homography: Sequence[Sequence[float]] | np.ndarray,
    dx_mm: float,
    dy_mm: float,
) -> np.ndarray:
    """将固定残差偏置 (dx_mm, dy_mm) 直接叠加进单应性矩阵：H_new = T(dx, dy) @ H。"""
    h = np.asarray(homography, dtype=np.float64).reshape(3, 3)
    t = np.array(
        [
            [1.0, 0.0, float(dx_mm)],
            [0.0, 1.0, float(dy_mm)],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    h_new = t @ h
    if abs(float(h_new[2, 2])) > 1e-12:
        h_new = h_new / float(h_new[2, 2])
    return h_new
