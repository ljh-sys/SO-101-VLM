"""纯 VLM 视觉辅助：手眼标定读取、归一化像素→机械臂 3D 坐标反算与 0..1000 参考网格绘制。"""
from __future__ import annotations

import io
import json
from typing import Any

from PIL import Image, ImageDraw

from so101.domain.handeye import eval_table_z, evaluate_reprojection, pixel_to_robot_xy
from so101.repositories import settings_repo

CALIB_SETTING_KEY = "handeye_calibration_json"
HANDEYE_MAX_ERR_MM = 12.0
HANDEYE_MEAN_ERR_MM = 8.0
VLM_DEFAULT_MAX_SHORT_SIDE = 640
VLM_DEFAULT_JPEG_QUALITY = 80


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


def check_handeye_reprojection(
    calib: dict[str, Any] | None,
    *,
    max_err_mm: float = HANDEYE_MAX_ERR_MM,
    mean_err_mm: float = HANDEYE_MEAN_ERR_MM,
) -> dict[str, Any]:
    """手眼标定回投自检：用已知标定点计算单应矩阵回投误差，超阈值时触发降级告警。"""
    if not isinstance(calib, dict) or not calib.get("homography"):
        return {
            "ok": False,
            "checked": False,
            "mean_error_mm": None,
            "max_error_mm": None,
            "warning": "未找到有效手眼标定矩阵",
        }
    points = calib.get("points")
    if not isinstance(points, dict) or len(points) < 4:
        return {
            "ok": True,
            "checked": False,
            "mean_error_mm": None,
            "max_error_mm": None,
            "warning": "",
        }
    uvs: list[list[float]] = []
    xys: list[list[float]] = []
    for p in points.values():
        if isinstance(p, dict) and all(k in p for k in ("u", "v", "x_mm", "y_mm")):
            uvs.append([float(p["u"]), float(p["v"])])
            xys.append([float(p["x_mm"]), float(p["y_mm"])])
    if len(uvs) < 4:
        return {
            "ok": True,
            "checked": False,
            "mean_error_mm": None,
            "max_error_mm": None,
            "warning": "",
        }
    try:
        metrics = evaluate_reprojection(calib["homography"], uvs, xys)
    except Exception as exc:
        return {
            "ok": False,
            "checked": True,
            "mean_error_mm": None,
            "max_error_mm": None,
            "warning": f"手眼标定矩阵回投自检失败（{exc}），已自动降级为 move_relative，请重新标定",
        }
    mean_e = float(metrics["mean_error_mm"])
    max_e = float(metrics["max_error_mm"])
    ok = mean_e <= mean_err_mm and max_e <= max_err_mm
    warning = (
        ""
        if ok
        else (
            f"手眼标定回投误差过大（均值 {mean_e:.1f}mm / 最大 {max_e:.1f}mm，"
            f"阈值 {mean_err_mm:.0f}/{max_err_mm:.0f}mm），已自动禁用标定像素工具并降级为 move_relative，请前往标定中心重标"
        )
    )
    return {
        "ok": ok,
        "checked": True,
        "mean_error_mm": mean_e,
        "max_error_mm": max_e,
        "errors_mm": metrics["errors_mm"],
        "warning": warning,
    }


def _resize_for_vlm(im: Image.Image, max_short_side: int) -> Image.Image:
    w, h = im.size
    short_side = min(w, h)
    if max_short_side > 0 and short_side > max_short_side:
        scale = float(max_short_side) / float(short_side)
        new_w = max(160, int(round(w * scale)))
        new_h = max(120, int(round(h * scale)))
        return im.resize((new_w, new_h), Image.Resampling.LANCZOS)
    return im


def compress_vlm_image(
    jpeg_bytes: bytes,
    *,
    max_short_side: int = VLM_DEFAULT_MAX_SHORT_SIDE,
    jpeg_quality: int = VLM_DEFAULT_JPEG_QUALITY,
) -> bytes:
    """发给 VLM 前统一缩放短边到 512~640px 并按 JPEG 80% 压缩，降低网络与编码延迟（本地标定仍用原图）。"""
    try:
        with Image.open(io.BytesIO(jpeg_bytes)) as im:
            rgb = _resize_for_vlm(im.convert("RGB"), max_short_side)
    except Exception:
        return jpeg_bytes
    buf = io.BytesIO()
    rgb.save(buf, format="JPEG", quality=max(50, min(95, int(jpeg_quality))), optimize=True)
    return buf.getvalue()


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
    max_short_side: int = VLM_DEFAULT_MAX_SHORT_SIDE,
    jpeg_quality: int = VLM_DEFAULT_JPEG_QUALITY,
) -> bytes:
    """在发给 VLM 的图像上缩放压缩并叠加半透明 0..1000 坐标参考网格，便于纯 VLM 精准读取任意物体像素位置。"""
    try:
        with Image.open(io.BytesIO(jpeg_bytes)) as im:
            base = _resize_for_vlm(im.convert("RGBA"), max_short_side)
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
    composed.save(buf, format="JPEG", quality=max(50, min(95, int(jpeg_quality))), optimize=True)
    return buf.getvalue()
