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
    """从云端 PostgreSQL 读取已生效的手眼标定数据。"""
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
    """手眼标定回投自检：6-DoF 标定校验内参/外参/重投影门禁，旧 5 点标定校验单应回投误差。"""
    if not isinstance(calib, dict):
        return {
            "ok": False,
            "checked": False,
            "mean_error_mm": None,
            "max_error_mm": None,
            "warning": "未找到有效手眼标定数据",
        }
    if calib.get("version") == "v2_6dof":
        has_6dof = (
            isinstance(calib.get("camera_matrix"), list)
            and isinstance(calib.get("cam_in_ee_tf"), list)
            and bool(calib.get("homography"))
        )
        if not has_6dof:
            return {
                "ok": False,
                "checked": True,
                "mean_error_mm": None,
                "max_error_mm": None,
                "warning": "6-DoF 手眼标定参数不完整，已降级为 move_relative，请前往标定页重标",
            }
        metrics = calib.get("metrics") if isinstance(calib.get("metrics"), dict) else {}
        reproj_px = metrics.get("reproj_mean_px")
        if isinstance(reproj_px, (int, float)) and float(reproj_px) > 4.0:
            return {
                "ok": False,
                "checked": True,
                "mean_error_mm": None,
                "max_error_mm": None,
                "warning": f"6-DoF 标定重投影误差过大（{float(reproj_px):.2f} px > 4.0 px），请前往标定页重标",
            }
        return {
            "ok": True,
            "checked": True,
            "mean_error_mm": calib.get("mean_error_mm"),
            "max_error_mm": calib.get("check_error_mm"),
            "warning": "",
        }
    if not calib.get("homography"):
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
        metrics = evaluate_reprojection(
            calib["homography"],
            uvs,
            xys,
            residual_field=calib.get("residual_field"),
        )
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
    x_mm, y_mm = pixel_to_robot_xy(
        homography,
        u_px,
        v_px,
        residual_field=calib.get("residual_field"),
    )
    surface_z = float(calib.get("surface_z_mm") or 0.0)
    z_mm = eval_table_z(calib.get("table_plane"), x_mm, y_mm, surface_z)
    return round(float(x_mm), 1), round(float(y_mm), 1), round(float(z_mm), 1)


def estimate_object_footprint_mm(
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    span_u_norm: float | None = None,
    span_v_norm: float | None = None,
) -> dict[str, float] | None:
    """用标定单应矩阵把扫描图中的物体归一化网格跨度 (span_u, span_v) 直接换算为真实物理尺寸（mm）。

    - 扫描位相机斜视桌面时，横向跨度 span_u 对立体高度畸变最不敏感（仅受少量透视放大，乘 0.88 修正），
      可对桌面任意未知物体稳定给出 ±3mm 级别的真实物理宽度，消除大模型凭物体名称瞎猜尺寸的偏差。
    """
    if not isinstance(calib, dict) or not calib.get("homography"):
        return None
    su = float(span_u_norm) if (span_u_norm is not None and float(span_u_norm) > 2.0) else 0.0
    sv = float(span_v_norm) if (span_v_norm is not None and float(span_v_norm) > 2.0) else 0.0
    if su <= 0.0 and sv <= 0.0:
        return None

    import math

    u_c = max(0.0, min(1000.0, float(u_norm)))
    v_c = max(0.0, min(1000.0, float(v_norm)))
    out: dict[str, float] = {}
    if su > 0.0:
        u1 = max(0.0, u_c - su * 0.5)
        u2 = min(1000.0, u_c + su * 0.5)
        if u2 - u1 >= 2.0:
            x1, y1, _ = norm_pixel_to_robot_xyz(calib, u1, v_c)
            x2, y2, _ = norm_pixel_to_robot_xyz(calib, u2, v_c)
            out["span_u_mm"] = round(math.hypot(x2 - x1, y2 - y1) * 0.88, 1)
    if sv > 0.0:
        v1 = max(0.0, v_c - sv * 0.5)
        v2 = min(1000.0, v_c + sv * 0.5)
        if v2 - v1 >= 2.0:
            x1, y1, _ = norm_pixel_to_robot_xyz(calib, u_c, v1)
            x2, y2, _ = norm_pixel_to_robot_xyz(calib, u_c, v2)
            out["span_v_mm"] = round(math.hypot(x2 - x1, y2 - y1) * 0.88, 1)

    if not out:
        return None
    vals = list(out.values())
    out["short_mm"] = round(min(vals), 1)
    out["long_mm"] = round(max(vals), 1)
    return out


def estimate_scan_camera_pos_mm(
    calib: dict[str, Any],
    fallback_xyz: tuple[float, float, float],
) -> tuple[float, float, float]:
    """返回扫描位腕部相机真实光心 (xc, yc, zc)：6-DoF 标定直算精确 FK @ T_wc，旧版由单应反解。"""
    if (
        isinstance(calib, dict)
        and calib.get("version") == "v2_6dof"
        and isinstance(calib.get("cam_in_ee_tf"), list)
        and isinstance(calib.get("scan_ticks"), dict)
        and len(calib["scan_ticks"]) >= 5
    ):
        try:
            import numpy as np
            from so101.kinematics.fk import fk_wrist_tf_ticks

            scan_ticks = {int(k): int(v) for k, v in calib["scan_ticks"].items()}
            t_b_w = np.asarray(fk_wrist_tf_ticks(scan_ticks), dtype=np.float64).reshape(4, 4)
            t_b_w[:3, 3] *= 1000.0
            t_w_c = np.asarray(calib["cam_in_ee_tf"], dtype=np.float64).reshape(4, 4)
            t_b_c = t_b_w @ t_w_c
            if np.all(np.isfinite(t_b_c)):
                return (round(float(t_b_c[0, 3]), 1), round(float(t_b_c[1, 3]), 1), round(float(t_b_c[2, 3]), 1))
        except Exception:
            pass
    homography = calib.get("homography")
    if not homography:
        return fallback_xyz
    try:
        import numpy as np

        h_mat = np.asarray(homography, dtype=np.float64).reshape(3, 3)
        h_w2p = np.linalg.inv(h_mat)
        img_w = float(calib.get("image_width") or 640.0)
        img_h = float(calib.get("image_height") or 480.0)
        if img_w < 80.0 or img_h < 60.0:
            return fallback_xyz
        cx, cy = img_w * 0.5, img_h * 0.5
        z_table = float(calib.get("surface_z_mm") or 0.0)
        dz_prior = float(fallback_xyz[2]) - z_table
        if dz_prior <= 45.0:
            return fallback_xyz

        f = img_w * 0.65
        c_est: np.ndarray | None = None
        for _ in range(3):
            k_inv = np.array(
                [[1.0 / f, 0.0, -cx / f], [0.0, 1.0 / f, -cy / f], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            b_mat = k_inv @ h_w2p
            n1 = float(np.linalg.norm(b_mat[:, 0]))
            n2 = float(np.linalg.norm(b_mat[:, 1]))
            if n1 < 1e-12 or n2 < 1e-12:
                return fallback_xyz
            ratio = n1 / n2
            if not (0.80 <= ratio <= 1.25):
                return fallback_xyz
            s = 0.5 * (n1 + n2)
            if float(b_mat[2, 2]) < 0.0:
                s = -s
            r1 = b_mat[:, 0] / s
            r2 = b_mat[:, 1] / s
            t_vec = b_mat[:, 2] / s
            cos_orth = abs(float(np.dot(r1, r2)) / max(1e-12, float(np.linalg.norm(r1) * np.linalg.norm(r2))))
            if cos_orth > 0.18:
                return fallback_xyz
            r3 = np.cross(r1, r2)
            u_m, _, vt_m = np.linalg.svd(np.column_stack([r1, r2, r3]))
            r_mat = u_m @ vt_m
            if float(np.linalg.det(r_mat)) < 0.0:
                r_mat[:, 2] *= -1.0
            c_est = -r_mat.T @ t_vec
            dz_cur = abs(float(c_est[2]))
            if dz_cur < 20.0:
                return fallback_xyz
            f_next = max(img_w * 0.35, min(img_w * 1.60, f * (dz_prior / dz_cur)))
            if abs(f_next - f) < 0.5:
                f = f_next
                break
            f = f_next

        if c_est is None or not np.all(np.isfinite(c_est)):
            return fallback_xyz
        xc = float(c_est[0])
        yc = float(c_est[1])
        zc = z_table + abs(float(c_est[2]))
        if abs(xc - float(fallback_xyz[0])) > 80.0 or abs(yc - float(fallback_xyz[1])) > 80.0:
            return fallback_xyz
        return (round(xc, 1), round(yc, 1), round(zc, 1))
    except Exception:
        return fallback_xyz


def correct_ray_height_parallax(
    calib: dict[str, Any] | None,
    x_table_mm: float,
    y_table_mm: float,
    z_table_mm: float,
    *,
    object_center_height_mm: float,
) -> tuple[float, float, tuple[float, float]]:
    """沿扫描位腕部相机光心 3D 射线将桌面单应点反投回目标平面高度 Z = z_table + h，消除立体物体及高容器顶口视差。

    既解决物体位于机械臂两侧时 2D 桌面投影外漂导致定爪砸顶的问题，也解决敞口杯/盒等高容器在画面左右两侧时
    顶部开口相对桌面投影外漂 35~60mm 的透视偏差。
    """
    h = max(0.0, min(150.0, float(object_center_height_mm)))
    if not isinstance(calib, dict) or h <= 1.0:
        return round(float(x_table_mm), 1), round(float(y_table_mm), 1), (0.0, 0.0)
    raw_st = calib.get("scan_ticks")
    if not isinstance(raw_st, dict) or len(raw_st) < 5:
        return round(float(x_table_mm), 1), round(float(y_table_mm), 1), (0.0, 0.0)

    from so101.kinematics.fk import wrist_camera_pos_mm

    scan_ticks = {int(k): int(v) for k, v in raw_st.items()}
    urdf_cam = wrist_camera_pos_mm(scan_ticks)
    xc, yc, zc = estimate_scan_camera_pos_mm(calib, urdf_cam)
    dz = zc - float(z_table_mm)
    if dz <= 45.0:
        return round(float(x_table_mm), 1), round(float(y_table_mm), 1), (0.0, 0.0)

    t = max(0.0, min(0.68, h / dz))
    dx = -t * (float(x_table_mm) - xc)
    dy = -t * (float(y_table_mm) - yc)
    return (
        round(float(x_table_mm) + dx, 1),
        round(float(y_table_mm) + dy, 1),
        (round(dx, 1), round(dy, 1)),
    )


def draw_vlm_coordinate_grid(
    jpeg_bytes: bytes,
    *,
    show_center_cross: bool = False,
    show_horizontal_guide: bool = False,
    show_fixed_jaw_danger_line: bool = True,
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

    # 每 50 归一化单位画极细辅助网格，每 100 单位画主网格并在四边标注刻度
    minor_color = (56, 189, 248, 52)
    line_color = (56, 189, 248, 110)
    major_color = (250, 204, 21, 150)
    label_bg = (15, 23, 42, 175)
    label_fg = (255, 255, 255, 245)

    for step in range(50, 1000, 100):
        x = int(round(w * step / 1000.0))
        y = int(round(h * step / 1000.0))
        draw.line([(x, 0), (x, h)], fill=minor_color, width=1)
        draw.line([(0, y), (w, y)], fill=minor_color, width=1)

    for step in range(100, 1000, 100):
        x = int(round(w * step / 1000.0))
        y = int(round(h * step / 1000.0))
        col = major_color if step == 500 else line_color
        draw.line([(x, 0), (x, h)], fill=col, width=1)
        draw.line([(0, y), (w, y)], fill=col, width=1)

        # 顶部 & 底部标注 u (水平)
        tx = max(2, min(w - 28, x - 11))
        draw.rectangle([tx - 2, 2, tx + 24, 14], fill=label_bg)
        draw.text((tx, 3), str(step), fill=label_fg)
        draw.rectangle([tx - 2, h - 14, tx + 24, h - 2], fill=label_bg)
        draw.text((tx, h - 13), str(step), fill=label_fg)

        # 左侧 & 右侧标注 v (垂直)，边缘目标无需跨全图溯源读数
        ty = max(16, min(h - 28, y - 6))
        draw.rectangle([2, ty - 1, 26, ty + 11], fill=label_bg)
        draw.text((4, ty), str(step), fill=label_fg)
        draw.rectangle([w - 26, ty - 1, w - 2, ty + 11], fill=label_bg)
        draw.text((w - 24, ty), str(step), fill=label_fg)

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
        if show_fixed_jaw_danger_line:
            # 左侧固定爪下探撞击警戒红虚线（u=520）：仅在无 3D/RGB 外缘锁定时显示，避免误导大物体多余微调
            danger_x = int(round(w * 0.52))
            danger_col = (239, 68, 68, 225)
            y_top, y_bot = int(h * 0.12), int(h * 0.88)
            for seg_y in range(y_top, y_bot, 14):
                draw.line([(danger_x, seg_y), (danger_x, min(y_bot, seg_y + 8))], fill=danger_col, width=2)

    composed = Image.alpha_composite(base, overlay).convert("RGB")
    buf = io.BytesIO()
    composed.save(buf, format="JPEG", quality=max(50, min(95, int(jpeg_quality))), optimize=True)
    return buf.getvalue()


def draw_local_zoom_crop(
    jpeg_bytes: bytes,
    center_u: float,
    center_v: float,
    *,
    half_span_norm: float = 135.0,
    output_size: int = 512,
    jpeg_quality: int = 85,
) -> tuple[bytes, dict[str, float]]:
    """从原始扫描位图像围绕初估 (center_u, center_v) 裁切放大并绘制全局 0..1000 精读网格（细线 25 / 标注 50）。"""
    with Image.open(io.BytesIO(jpeg_bytes)) as im:
        src = im.convert("RGB")

    src_w, src_h = src.size
    if src_w < 80 or src_h < 80:
        raise ValueError("原始图像分辨率过小，无法进行局部放大精读")

    cu = max(0.0, min(1000.0, float(center_u)))
    cv = max(0.0, min(1000.0, float(center_v)))
    span = max(80.0, min(400.0, float(half_span_norm) * 2.0))

    u_min = max(0.0, min(1000.0 - span, cu - span * 0.5))
    u_max = min(1000.0, u_min + span)
    v_min = max(0.0, min(1000.0 - span, cv - span * 0.5))
    v_max = min(1000.0, v_min + span)

    left = int(round(src_w * u_min / 1000.0))
    right = max(left + 16, int(round(src_w * u_max / 1000.0)))
    top = int(round(src_h * v_min / 1000.0))
    bottom = max(top + 16, int(round(src_h * v_max / 1000.0)))

    # 实际裁剪后的精确归一化边界，保证网格线与真实原图像素严格零偏差
    u_min = (left / src_w) * 1000.0
    u_max = (right / src_w) * 1000.0
    v_min = (top / src_h) * 1000.0
    v_max = (bottom / src_h) * 1000.0

    crop_w = right - left
    crop_h = bottom - top
    scale = float(output_size) / float(max(crop_w, crop_h))
    out_w = max(160, int(round(crop_w * scale)))
    out_h = max(160, int(round(crop_h * scale)))

    cropped = src.crop((left, top, right, bottom)).resize((out_w, out_h), Image.Resampling.LANCZOS).convert("RGBA")
    overlay = Image.new("RGBA", (out_w, out_h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    minor_col = (56, 189, 248, 80)
    major_col = (250, 204, 21, 155)
    label_bg = (15, 23, 42, 195)
    label_fg = (255, 255, 255, 250)

    def _u_to_x(u_val: float) -> int:
        return int(round((u_val - u_min) / max(1e-6, u_max - u_min) * out_w))

    def _v_to_y(v_val: float) -> int:
        return int(round((v_val - v_min) / max(1e-6, v_max - v_min) * out_h))

    first_u = int((u_min // 25) * 25)
    for u_val in range(first_u, int(u_max) + 1, 25):
        if u_val <= u_min + 2 or u_val >= u_max - 2:
            continue
        x = _u_to_x(float(u_val))
        is_major = (u_val % 50) == 0
        draw.line([(x, 0), (x, out_h)], fill=major_col if is_major else minor_col, width=1)
        if is_major:
            tx = max(2, min(out_w - 28, x - 11))
            draw.rectangle([tx - 2, 2, tx + 24, 14], fill=label_bg)
            draw.text((tx, 3), str(u_val), fill=label_fg)
            draw.rectangle([tx - 2, out_h - 14, tx + 24, out_h - 2], fill=label_bg)
            draw.text((tx, out_h - 13), str(u_val), fill=label_fg)

    first_v = int((v_min // 25) * 25)
    for v_val in range(first_v, int(v_max) + 1, 25):
        if v_val <= v_min + 2 or v_val >= v_max - 2:
            continue
        y = _v_to_y(float(v_val))
        is_major = (v_val % 50) == 0
        draw.line([(0, y), (out_w, y)], fill=major_col if is_major else minor_col, width=1)
        if is_major:
            ty = max(16, min(out_h - 28, y - 6))
            draw.rectangle([2, ty - 1, 26, ty + 11], fill=label_bg)
            draw.text((4, ty), str(v_val), fill=label_fg)
            draw.rectangle([out_w - 26, ty - 1, out_w - 2, ty + 11], fill=label_bg)
            draw.text((out_w - 24, ty), str(v_val), fill=label_fg)

    # 红色细十字标记初估 (center_u, center_v)，便于 VLM 直观看出偏差方向与幅度
    rx = _u_to_x(cu)
    ry = _v_to_y(cv)
    red = (239, 68, 68, 235)
    draw.ellipse([rx - 6, ry - 6, rx + 6, ry + 6], outline=red, width=2)
    draw.line([(rx - 14, ry), (rx - 4, ry)], fill=red, width=2)
    draw.line([(rx + 4, ry), (rx + 14, ry)], fill=red, width=2)
    draw.line([(rx, ry - 14), (rx, ry - 4)], fill=red, width=2)
    draw.line([(rx, ry + 4), (rx, ry + 14)], fill=red, width=2)

    composed = Image.alpha_composite(cropped, overlay).convert("RGB")
    buf = io.BytesIO()
    composed.save(buf, format="JPEG", quality=max(60, min(95, int(jpeg_quality))), optimize=True)
    return buf.getvalue(), {
        "u_min": round(u_min, 1),
        "u_max": round(u_max, 1),
        "v_min": round(v_min, 1),
        "v_max": round(v_max, 1),
    }
