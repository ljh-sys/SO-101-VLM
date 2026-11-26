"""轻量纯 NumPy+PIL 桌面视觉检测（网球与酒红纸杯）+ 手眼单应性 3D 坐标反算。"""
from __future__ import annotations

import io
import json
from typing import Any

import numpy as np
from PIL import Image

from so101.domain.handeye import pixel_to_robot_xy
from so101.repositories import settings_repo

CALIB_SETTING_KEY = "handeye_calibration_json"


def load_handeye_calibration() -> dict[str, Any] | None:
    """从 SQLite 读取已生效的手眼标定数据。"""
    raw = settings_repo.get(CALIB_SETTING_KEY)
    if not raw:
        return None
    try:
        data = json.loads(raw)
    except Exception:
        return None
    if not isinstance(data, dict) or not data.get("calibrated") or not data.get("homography"):
        return None
    return data


def _rgb_to_hsv_np(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """将 uint8 RGB (H,W,3) 转为 H(0..360), S(0..1), V(0..1)。"""
    f = rgb.astype(np.float32) / 255.0
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nz = delta > 1e-6
    rm = nz & (cmax == r)
    gm = nz & (cmax == g) & (~rm)
    bm = nz & (~rm) & (~gm)
    h[rm] = (60.0 * (((g[rm] - b[rm]) / delta[rm]) % 6.0))
    h[gm] = (60.0 * (((b[gm] - r[gm]) / delta[gm]) + 2.0))
    h[bm] = (60.0 * (((r[bm] - g[bm]) / delta[bm]) + 4.0))

    s = np.zeros_like(cmax)
    v_nz = cmax > 1e-6
    s[v_nz] = delta[v_nz] / cmax[v_nz]
    return h, s, cmax


def _largest_blob_centroid(mask: np.ndarray, min_pixels: int = 120) -> dict[str, Any] | None:
    """在二值掩码中用网格聚类找到最大主色块，返回质心与外接框。"""
    ys, xs = np.nonzero(mask)
    total = int(xs.size)
    if total < min_pixels:
        return None
    # 使用 16x16 粗网格找最密集主区域，排除边缘噪点
    h_img, w_img = mask.shape
    cell = 16
    gy = ys // cell
    gx = xs // cell
    grid_h = (h_img + cell - 1) // cell
    grid_w = (w_img + cell - 1) // cell
    counts = np.zeros((grid_h, grid_w), dtype=np.int32)
    np.add.at(counts, (gy, gx), 1)
    # 找最密集网格单元及其 5x5 邻域作为主目标窗口
    peak_idx = int(np.argmax(counts))
    py, px = divmod(peak_idx, grid_w)
    win = (np.abs(gy - py) <= 4) & (np.abs(gx - px) <= 4)
    wx = xs[win]
    wy = ys[win]
    area = int(wx.size)
    if area < min_pixels:
        return None
    cx = float(np.mean(wx))
    cy = float(np.mean(wy))
    return {
        "u": round(cx, 1),
        "v": round(cy, 1),
        "area_px": area,
        "bbox": [int(wx.min()), int(wy.min()), int(wx.max()), int(wy.max())],
    }


def detect_tabletop_objects(jpeg_bytes: bytes, calib: dict[str, Any] | None = None) -> dict[str, Any]:
    """在单腕部相机图像中检测荧光黄绿网球与酒红波纹纸杯，并结合手眼标定换算机械臂坐标。"""
    if calib is None:
        calib = load_handeye_calibration()

    with Image.open(io.BytesIO(jpeg_bytes)) as im:
        rgb = np.asarray(im.convert("RGB"))
    h_img, w_img = rgb.shape[:2]
    h, s, v = _rgb_to_hsv_np(rgb)

    # 排除画面最底部被机械臂黑色夹爪占据的边缘区域（底部 12% 留作夹爪区）
    roi = np.ones((h_img, w_img), dtype=bool)
    roi[int(h_img * 0.90) :, :] = False

    # 1. 荧光黄绿网球 (H: 42°~95°, 高饱和度, 中高亮度)
    ball_mask = roi & (h >= 42.0) & (h <= 95.0) & (s >= 0.28) & (v >= 0.25)
    ball_blob = _largest_blob_centroid(ball_mask, min_pixels=180)

    # 2. 酒红色纸杯套 (H: 330°~360° 或 0°~18°, 中高饱和度, 中低亮度)
    cup_mask = roi & ((h >= 330.0) | (h <= 18.0)) & (s >= 0.24) & (v >= 0.12) & (v <= 0.72)
    cup_blob = _largest_blob_centroid(cup_mask, min_pixels=260)

    homography = calib.get("homography") if calib else None
    surface_z = float(calib.get("surface_z_mm")) if (calib and calib.get("surface_z_mm") is not None) else None

    def enrich(blob: dict[str, Any] | None) -> dict[str, Any]:
        if blob is None:
            return {"found": False}
        out = {"found": True, **blob}
        if homography is not None:
            try:
                x_mm, y_mm = pixel_to_robot_xy(homography, blob["u"], blob["v"])
                out["x_mm"] = round(x_mm, 1)
                out["y_mm"] = round(y_mm, 1)
            except Exception:
                pass
        return out

    return {
        "image_width": w_img,
        "image_height": h_img,
        "calibrated": bool(calib is not None),
        "surface_z_mm": surface_z,
        "ball": enrich(ball_blob),
        "cup": enrich(cup_blob),
    }
