"""纯 VLM 视觉辅助：手眼标定读取、归一化像素→机械臂 3D 坐标反算与 0..1000 参考网格绘制。"""
from __future__ import annotations

import io
import json
from typing import Any

from PIL import Image, ImageDraw

from so101.domain.handeye import eval_table_z, pixel_to_robot_xy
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


def norm_pixel_to_robot_xyz(
    calib: dict[str, Any],
    u_norm: float,
    v_norm: float,
) -> tuple[float, float, float]:
    """将 VLM 输出的 0..1000 归一化图像坐标 (u, v) 经手眼单应矩阵与桌面平面方程转换为机械臂基座 (x, y, z) mm。"""
    homography = calib.get("homography")
    if not homography:
        raise ValueError("尚未完成手眼标定（缺少单应性矩阵）")
    img_w = float(calib.get("image_width") or 640)
    img_h = float(calib.get("image_height") or 480)
    u_px = max(0.0, min(img_w, (float(u_norm) / 1000.0) * img_w))
    v_px = max(0.0, min(img_h, (float(v_norm) / 1000.0) * img_h))
    x_mm, y_mm = pixel_to_robot_xy(homography, u_px, v_px)
    surface_z = float(calib.get("surface_z_mm") or 0.0)
    z_mm = eval_table_z(calib.get("table_plane"), x_mm, y_mm, surface_z)
    return round(float(x_mm), 1), round(float(y_mm), 1), round(float(z_mm), 1)


def draw_vlm_coordinate_grid(
    jpeg_bytes: bytes,
    *,
    show_center_cross: bool = False,
    show_horizontal_guide: bool = False,
) -> bytes:
    """在发给 VLM 的图像上叠加半透明 0..1000 坐标参考网格，便于纯 VLM 精准读取任意物体像素位置。"""
    try:
        with Image.open(io.BytesIO(jpeg_bytes)) as im:
            base = im.convert("RGBA")
    except Exception:
        return jpeg_bytes

    w, h = base.size
    if w < 160 or h < 120:
        return jpeg_bytes

    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    # 每 100 归一化单位画一条细线 (u, v = 100..900)
    line_color = (56, 189, 248, 105)
    major_color = (250, 204, 21, 145)
    label_bg = (15, 23, 42, 175)
    label_fg = (255, 255, 255, 245)

    for step in range(100, 1000, 100):
        x = int(round(w * step / 1000.0))
        y = int(round(h * step / 1000.0))
        col = major_color if step == 500 else line_color
        draw.line([(x, 0), (x, h)], fill=col, width=1)
        draw.line([(0, y), (w, y)], fill=col, width=1)

        # 顶部标注 u (水平)
        tx = max(2, min(w - 28, x - 11))
        draw.rectangle([tx - 2, 2, tx + 24, 14], fill=label_bg)
        draw.text((tx, 3), str(step), fill=label_fg)

        # 左侧标注 v (垂直)
        ty = max(16, min(h - 14, y - 6))
        draw.rectangle([2, ty - 1, 26, ty + 11], fill=label_bg)
        draw.text((4, ty), str(step), fill=label_fg)

    # 悬停微调阶段：优先绘制绿色水平参考线 v=500 辅助判断前后（forward/backward）视差对齐，
    # 不画竖线以免误导 VLM 把已做单动爪退让补偿的物体强行拉回左右正中 u=500
    if show_center_cross:
        cx, cy = w // 2, h // 2
        cross_col = (34, 197, 94, 220)
        draw.ellipse([cx - 14, cy - 14, cx + 14, cy + 14], outline=cross_col, width=2)
        draw.line([(cx - 22, cy), (cx + 22, cy)], fill=cross_col, width=2)
        draw.line([(cx, cy - 22), (cx, cy + 22)], fill=cross_col, width=2)
    elif show_horizontal_guide:
        cy = h // 2
        guide_col = (34, 197, 94, 215)
        draw.line([(int(w * 0.12), cy), (int(w * 0.88), cy)], fill=guide_col, width=2)

    composed = Image.alpha_composite(base, overlay).convert("RGB")
    buf = io.BytesIO()
    composed.save(buf, format="JPEG", quality=88)
    return buf.getvalue()
