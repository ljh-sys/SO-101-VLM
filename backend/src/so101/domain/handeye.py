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


def pixel_to_robot_xy(homography: Sequence[Sequence[float]] | np.ndarray, u: float, v: float) -> tuple[float, float]:
    """将图像像素 (u, v) 映射到机械臂基坐标系桌面坐标 (x_mm, y_mm)。"""
    h = np.asarray(homography, dtype=np.float64).reshape(3, 3)
    vec = h @ np.array([float(u), float(v), 1.0], dtype=np.float64)
    if abs(float(vec[2])) < 1e-12:
        raise ValueError("单应性投影分母接近 0，请重新标定")
    return float(vec[0] / vec[2]), float(vec[1] / vec[2])


def evaluate_reprojection(
    homography: Sequence[Sequence[float]] | np.ndarray,
    uv_points: Sequence[Sequence[float]],
    xy_points: Sequence[Sequence[float]],
) -> dict[str, Any]:
    """评估每组标定点的重投影误差（mm）。"""
    errors: list[float] = []
    for (u, v), (x_true, y_true) in zip(uv_points, xy_points):
        x_pred, y_pred = pixel_to_robot_xy(homography, u, v)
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
