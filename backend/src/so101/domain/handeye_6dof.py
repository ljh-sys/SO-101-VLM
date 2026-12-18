"""SO-101 6-DoF 眼在手上 ChArUco 标定、机身下垂解耦、D405 实时桌面 RANSAC 与相机漂移自检内核。

设计要点：
- 默认适配 A4 横向 ChArUco 标定板（9x6 格、40 内角点、30.0mm 方格、22.0mm 标记、DICT_4X4_50）；
- 物理桌面平面（D405 实时 RANSAC 拟合）与机械臂固有径向重力下垂（2 点近/远触板拟合）彻底解耦，
  换桌面/倾斜桌面/修改扫描位均 0 重新标定且不会在远端顶桌；
- 多算法 cv2.calibrateHandEye 初值择优 + 纯 NumPy Huber-LM 2D 重投影 Bundle Adjustment 联合精修；
- 全程惰性导入 cv2，热点去畸变表采用有界 LRU 缓存。
"""
from __future__ import annotations

import base64
import io
import math
import threading
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any

import numpy as np

from so101.domain.handeye import compute_homography, fit_residual_field

# 默认 ChArUco 标定板物理规格（与 docs/calibration/so101_charuco_A4.pdf 严格一致）
CHARUCO_COLS = 9
CHARUCO_ROWS = 6
CHARUCO_SQUARE_MM = 30.0
CHARUCO_MARKER_MM = 22.0
CHARUCO_DICT_NAME = "DICT_4X4_50"
CHARUCO_TOTAL_CORNERS = (CHARUCO_COLS - 1) * (CHARUCO_ROWS - 1)  # 40

# 精度硬门禁默认值（面向 SO-101 桌面舵机臂：重投影 <=3.5px、3D 一致性 <=4.5mm）
DEFAULT_MAX_REPROJ_PX = 3.5
DEFAULT_MAX_BOARD_STD_MM = 4.5

# 下垂曲线参考半径（mm）
SAG_REF_RADIUS_MM = 220.0

_LUT_LOCK = threading.Lock()
_UNDISTORT_LUT_CACHE: OrderedDict[tuple[Any, ...], tuple[np.ndarray, np.ndarray]] = OrderedDict()
_MAX_LUT_ENTRIES = 8


def _cv2() -> Any:
    try:
        import cv2  # type: ignore[import-not-found]
    except Exception as exc:
        raise RuntimeError(
            "未安装 opencv-contrib-python-headless，无法执行 ChArUco 6-DoF 标定，请运行 ./shell/setup.sh 同步依赖"
        ) from exc
    return cv2


@dataclass(frozen=True)
class CharucoBoardSpec:
    cols: int = CHARUCO_COLS
    rows: int = CHARUCO_ROWS
    square_mm: float = CHARUCO_SQUARE_MM
    marker_mm: float = CHARUCO_MARKER_MM
    dict_name: str = CHARUCO_DICT_NAME

    def to_dict(self) -> dict[str, Any]:
        return {
            "cols": int(self.cols),
            "rows": int(self.rows),
            "square_mm": float(self.square_mm),
            "marker_mm": float(self.marker_mm),
            "dict_name": str(self.dict_name),
            "total_corners": int((self.cols - 1) * (self.rows - 1)),
            "board_width_mm": round(float(self.cols * self.square_mm), 1),
            "board_height_mm": round(float(self.rows * self.square_mm), 1),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any] | None) -> CharucoBoardSpec:
        if not isinstance(raw, dict):
            return cls()
        return cls(
            cols=int(raw.get("cols") or CHARUCO_COLS),
            rows=int(raw.get("rows") or CHARUCO_ROWS),
            square_mm=float(raw.get("square_mm") or CHARUCO_SQUARE_MM),
            marker_mm=float(raw.get("marker_mm") or CHARUCO_MARKER_MM),
            dict_name=str(raw.get("dict_name") or CHARUCO_DICT_NAME),
        )


def _build_cv_board(spec: CharucoBoardSpec) -> tuple[Any, Any, Any]:
    cv2 = _cv2()
    dict_id = getattr(cv2.aruco, spec.dict_name, cv2.aruco.DICT_4X4_50)
    dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
    board = cv2.aruco.CharucoBoard((int(spec.cols), int(spec.rows)), float(spec.square_mm), float(spec.marker_mm), dictionary)
    det_params = cv2.aruco.DetectorParameters()
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    charuco_params = cv2.aruco.CharucoParameters()
    charuco_params.tryRefineMarkers = True
    detector = cv2.aruco.CharucoDetector(board, charuco_params, det_params)
    return dictionary, board, detector


def decode_jpeg_bgr(jpeg_bytes: bytes) -> np.ndarray:
    cv2 = _cv2()
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None or img.ndim != 3:
        raise ValueError("无法解码相机 JPEG 帧")
    return img


def detect_charuco_corners(
    image: bytes | np.ndarray,
    *,
    spec: CharucoBoardSpec | None = None,
    min_corners: int = 6,
) -> dict[str, Any]:
    """检测图像中的 ChArUco 亚像素内角点与 ArUco 标记。"""
    cv2 = _cv2()
    board_spec = spec or CharucoBoardSpec()
    bgr = decode_jpeg_bgr(image) if isinstance(image, (bytes, bytearray)) else np.asarray(image)
    if bgr.ndim == 2:
        gray = bgr
    else:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    h, w = int(gray.shape[0]), int(gray.shape[1])

    _, board, detector = _build_cv_board(board_spec)
    ch_corners, ch_ids, marker_corners, marker_ids = detector.detectBoard(gray)

    marker_cnt = int(len(marker_ids)) if marker_ids is not None else 0
    if ch_corners is None or ch_ids is None or len(ch_ids) == 0:
        return {
            "found": False,
            "corner_count": 0,
            "marker_count": marker_cnt,
            "total_corners": int((board_spec.cols - 1) * (board_spec.rows - 1)),
            "image_width": w,
            "image_height": h,
            "corners": np.empty((0, 2), dtype=np.float64),
            "corner_ids": np.empty((0,), dtype=np.int32),
            "coverage": 0.0,
            "sharpness": round(float(cv2.Laplacian(gray, cv2.CV_64F).var()), 1),
        }

    # 亚像素精修
    corners_f32 = np.asarray(ch_corners, dtype=np.float32).reshape(-1, 1, 2)
    if corners_f32.shape[0] >= 4:
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        try:
            corners_f32 = cv2.cornerSubPix(gray, corners_f32, (5, 5), (-1, -1), criteria)
        except Exception:
            pass

    pts = corners_f32.reshape(-1, 2).astype(np.float64)
    ids = np.asarray(ch_ids, dtype=np.int32).reshape(-1)
    # 按 corner_id 排序保证确定性
    order = np.argsort(ids)
    pts = pts[order]
    ids = ids[order]

    # 计算角点覆盖画面比例
    if pts.shape[0] >= 3:
        x_span = float(np.max(pts[:, 0]) - np.min(pts[:, 0]))
        y_span = float(np.max(pts[:, 1]) - np.min(pts[:, 1]))
        coverage = max(0.0, min(1.0, (x_span * y_span) / max(1.0, float(w * h))))
    else:
        coverage = 0.0

    # 提取 3D 棋盘内角点坐标（单位 mm）
    all_obj = np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    valid_mask = (ids >= 0) & (ids < all_obj.shape[0])
    pts = pts[valid_mask]
    ids = ids[valid_mask]

    return {
        "found": bool(pts.shape[0] >= min_corners),
        "corner_count": int(pts.shape[0]),
        "marker_count": marker_cnt,
        "total_corners": int(all_obj.shape[0]),
        "image_width": w,
        "image_height": h,
        "corners": pts,
        "corner_ids": ids,
        "obj_points": all_obj[ids] if pts.shape[0] > 0 else np.empty((0, 3), dtype=np.float64),
        "marker_corners": marker_corners,
        "marker_ids": marker_ids,
        "coverage": round(coverage, 3),
        "sharpness": round(float(cv2.Laplacian(gray, cv2.CV_64F).var()), 1),
    }


def render_charuco_overlay_jpeg(
    image: bytes | np.ndarray,
    detection: dict[str, Any],
    *,
    caption: str = "",
    quality: int = 82,
) -> bytes:
    """将 ChArUco 检测结果叠加绘制到原图上并编码为 JPEG，供前端实时预览。"""
    cv2 = _cv2()
    bgr = decode_jpeg_bgr(image) if isinstance(image, (bytes, bytearray)) else np.asarray(image).copy()
    if bgr.ndim == 2:
        bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)

    marker_corners = detection.get("marker_corners")
    if marker_corners:
        for mc in marker_corners:
            poly = np.asarray(mc, dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(bgr, [poly], True, (80, 210, 120), 1, cv2.LINE_AA)

    pts = detection.get("corners")
    if isinstance(pts, np.ndarray) and pts.shape[0] > 0:
        for u, v in pts:
            ix, iy = int(round(float(u))), int(round(float(v)))
            cv2.circle(bgr, (ix, iy), 4, (255, 190, 40), 1, cv2.LINE_AA)
            cv2.line(bgr, (ix - 6, iy), (ix + 6, iy), (30, 144, 255), 1, cv2.LINE_AA)
            cv2.line(bgr, (ix, iy - 6), (ix, iy + 6), (30, 144, 255), 1, cv2.LINE_AA)

    cnt = int(detection.get("corner_count") or 0)
    tot = int(detection.get("total_corners") or CHARUCO_TOTAL_CORNERS)
    ok = bool(detection.get("found"))
    banner = f"ChArUco {cnt}/{tot}" + (f" | {caption}" if caption else "")
    bg_col = (24, 128, 56) if ok else (45, 55, 72)
    cv2.rectangle(bgr, (10, 10), (min(bgr.shape[1] - 10, 18 + len(banner) * 8), 34), bg_col, -1)
    cv2.putText(bgr, banner, (16, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)

    ok_enc, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(max(50, min(95, quality)))])
    if not ok_enc:
        raise RuntimeError("JPEG 编码失败")
    return bytes(buf.tobytes())


# ==============================================================================
# SO(3) / SE(3) 轻量数学原语（纯 NumPy）
# ==============================================================================


def _skew(w: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]],
        dtype=np.float64,
    )


def _so3_exp(w: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(w))
    if theta < 1e-10:
        return np.eye(3, dtype=np.float64) + _skew(w)
    k = _skew(w / theta)
    return np.eye(3, dtype=np.float64) + math.sin(theta) * k + (1.0 - math.cos(theta)) * (k @ k)


def _so3_log(r: np.ndarray) -> np.ndarray:
    cos_t = max(-1.0, min(1.0, 0.5 * (float(np.trace(r)) - 1.0)))
    theta = math.acos(cos_t)
    if theta < 1e-8:
        return 0.5 * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]], dtype=np.float64)
    scale = theta / (2.0 * math.sin(theta))
    return scale * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]], dtype=np.float64)


def _se3_inv(tf: np.ndarray) -> np.ndarray:
    r = tf[:3, :3]
    t = tf[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = r.T
    out[:3, 3] = -(r.T @ t)
    return out


def _average_se3(tfs: list[np.ndarray]) -> np.ndarray:
    """对一组 SE(3) 变换求测地旋转均值与中位/均值平移（Karcher 均值 3 步收敛）。"""
    if not tfs:
        return np.eye(4, dtype=np.float64)
    r_mean = tfs[0][:3, :3].copy()
    for _ in range(5):
        logs = np.array([_so3_log(r_mean.T @ tf[:3, :3]) for tf in tfs], dtype=np.float64)
        step = np.mean(logs, axis=0)
        r_mean = r_mean @ _so3_exp(step)
        if float(np.linalg.norm(step)) < 1e-8:
            break
    # SVD 重正交化
    u, _, vt = np.linalg.svd(r_mean)
    r_mean = u @ vt
    if float(np.linalg.det(r_mean)) < 0:
        r_mean[:, 2] *= -1.0
    ts = np.array([tf[:3, 3] for tf in tfs], dtype=np.float64)
    t_mean = np.median(ts, axis=0)
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = r_mean
    out[:3, 3] = t_mean
    return out


def _project_points_pinhole_dist(
    p_cam: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> np.ndarray:
    """向量化针孔+Brown-Conrady 5 参畸变投影 (N, 3) -> (N, 2)。"""
    z = np.where(np.abs(p_cam[:, 2]) < 1e-6, 1e-6, p_cam[:, 2])
    x = p_cam[:, 0] / z
    y = p_cam[:, 1] / z
    r2 = x * x + y * y
    d = np.asarray(dist, dtype=np.float64).reshape(-1)
    k1 = float(d[0]) if d.size > 0 else 0.0
    k2 = float(d[1]) if d.size > 1 else 0.0
    p1 = float(d[2]) if d.size > 2 else 0.0
    p2 = float(d[3]) if d.size > 3 else 0.0
    k3 = float(d[4]) if d.size > 4 else 0.0
    radial = 1.0 + k1 * r2 + k2 * (r2 * r2) + k3 * (r2 * r2 * r2)
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    u = float(K[0, 0]) * xd + float(K[0, 2])
    v = float(K[1, 1]) * yd + float(K[1, 2])
    return np.column_stack([u, v])


def _bundle_adjust_handeye_lm(
    views: list[dict[str, Any]],
    K: np.ndarray,
    dist: np.ndarray,
    t_wc_init: np.ndarray,
    t_bb_init: np.ndarray,
    *,
    s_board_init: float = 1.0,
    optimize_board_scale: bool = True,
    depth_weight_px_per_mm: float = 0.25,
    huber_delta_px: float = 2.0,
    max_iters: int = 40,
) -> tuple[np.ndarray, np.ndarray, float]:
    """纯 NumPy Huber-加权 Levenberg-Marquardt 联合精修 (T_wrist_cam, T_base_board[, s_board])。

    当观测包含 D405 角点深度时，同步加入深度 Z 残差项彻底消除沿光轴方向的 (s_board, t_wc_z) 退化漂移。
    """
    t_wc = t_wc_init.copy()
    t_bb = t_bb_init.copy()
    s_board = float(max(0.85, min(1.04, s_board_init)))
    n_params = 13 if optimize_board_scale else 12

    inv_t_bw_list = [_se3_inv(v["wrist_tf_mm"]) for v in views]
    obj_list = [v["obj_points"] for v in views]
    obs_list = [v["corners"] for v in views]
    depth_z_list = [v.get("corner_depths_mm") for v in views]
    has_depth_constraints = any(isinstance(dz, np.ndarray) and int(np.count_nonzero(dz > 0.0)) > 0 for dz in depth_z_list)

    def _apply_delta(
        cur_wc: np.ndarray, cur_bb: np.ndarray, cur_s: float, dx: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, float]:
        new_wc = cur_wc.copy()
        new_wc[:3, :3] = cur_wc[:3, :3] @ _so3_exp(dx[0:3])
        new_wc[:3, 3] = cur_wc[:3, 3] + dx[3:6]
        new_bb = cur_bb.copy()
        new_bb[:3, :3] = cur_bb[:3, :3] @ _so3_exp(dx[6:9])
        new_bb[:3, 3] = cur_bb[:3, 3] + dx[9:12]
        new_s = max(0.85, min(1.04, cur_s + (float(dx[12]) if n_params == 13 else 0.0)))
        return new_wc, new_bb, new_s

    def _residuals(cur_wc: np.ndarray, cur_bb: np.ndarray, cur_s: float) -> tuple[np.ndarray, int, int]:
        inv_wc = _se3_inv(cur_wc)
        px_chunks: list[np.ndarray] = []
        d_chunks: list[np.ndarray] = []
        for inv_bw, obj_pts, obs_pts, dz_arr in zip(inv_t_bw_list, obj_list, obs_list, depth_z_list):
            t_cb = inv_wc @ inv_bw @ cur_bb
            p_cam = ((obj_pts * cur_s) @ t_cb[:3, :3].T) + t_cb[:3, 3]
            pred_uv = _project_points_pinhole_dist(p_cam, K, dist)
            px_chunks.append((pred_uv - obs_pts).reshape(-1))
            if has_depth_constraints and isinstance(dz_arr, np.ndarray) and dz_arr.shape[0] == p_cam.shape[0]:
                valid_d = dz_arr > 0.0
                if np.any(valid_d):
                    d_chunks.append((p_cam[valid_d, 2] - dz_arr[valid_d]) * depth_weight_px_per_mm)
        px_res = np.concatenate(px_chunks) if px_chunks else np.empty(0, dtype=np.float64)
        n_px = int(px_res.size)
        d_vec = np.empty(0, dtype=np.float64)
        if d_chunks:
            d_raw = np.concatenate(d_chunks) / max(1e-6, depth_weight_px_per_mm)
            # Intel RealSense D405 RGB 与深度共光路（真实 Z 偏置 <2mm），收紧死区至 ±2.5mm 彻底杜绝 13mm 光轴漂移
            med_b = float(np.median(d_raw))
            excess_b = max(0.0, abs(med_b) - 2.5) * (1.0 if med_b >= 0.0 else -1.0)
            d_vec = (d_raw - med_b + excess_b) * depth_weight_px_per_mm
        n_depth = int(d_vec.size)
        # 物理桌面近水平先验（死区 3.5° 内零惩罚，不经 Huber 截断）：打破 5-DoF 臂窄俯仰下 R_wc 俯仰角弱可观漂移
        bn = cur_bb[:3, 2]
        bn_xy = float(math.hypot(float(bn[0]), float(bn[1])))
        tilt_deadband = math.sin(math.radians(3.5))
        if bn_xy > tilt_deadband and bn_xy > 1e-9:
            excess_ratio = (bn_xy - tilt_deadband) / bn_xy
            w_tilt = 220.0
            tilt_vec = np.array(
                [float(bn[0]) * excess_ratio * w_tilt, float(bn[1]) * excess_ratio * w_tilt],
                dtype=np.float64,
            )
        else:
            tilt_vec = np.zeros(2, dtype=np.float64)
        return np.concatenate([px_res, d_vec, tilt_vec]), n_px, n_depth

    def _huber_cost(r: np.ndarray, n_px: int, n_depth: int) -> tuple[float, np.ndarray]:
        r_px = r[:n_px].reshape(-1, 2)
        norms = np.linalg.norm(r_px, axis=1)
        w_pt = np.where(norms <= huber_delta_px, 1.0, huber_delta_px / np.maximum(norms, 1e-9))
        w_parts = [np.repeat(w_pt, 2)]
        if n_depth > 0:
            r_d = r[n_px : n_px + n_depth]
            abs_d = np.abs(r_d)
            d_cap = 3.0
            w_parts.append(np.where(abs_d <= d_cap, 1.0, d_cap / np.maximum(abs_d, 1e-9)))
        n_prior = int(r.size - n_px - n_depth)
        if n_prior > 0:
            w_parts.append(np.ones(n_prior, dtype=np.float64))
        w = np.concatenate(w_parts)
        cost = float(0.5 * np.sum(w * r * r))
        return cost, w

    r0, n_px, n_depth = _residuals(t_wc, t_bb, s_board)
    if n_px < 24:
        return t_wc, t_bb, s_board

    cost, w = _huber_cost(r0, n_px, n_depth)
    lam = 1e-3
    eps_full = np.array(
        [1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-4],
        dtype=np.float64,
    )
    eps_vec = eps_full[:n_params]

    for _ in range(max_iters):
        n_res = r0.size
        J = np.empty((n_res, n_params), dtype=np.float64)
        for j in range(n_params):
            dp = np.zeros(n_params, dtype=np.float64)
            dp[j] = eps_vec[j]
            wc_p, bb_p, s_p = _apply_delta(t_wc, t_bb, s_board, dp)
            rp, _, _ = _residuals(wc_p, bb_p, s_p)
            J[:, j] = (rp - r0) / eps_vec[j]

        Jw = J * w[:, None]
        H = Jw.T @ J
        g = Jw.T @ r0
        diag_h = np.maximum(np.diag(H), 1e-6)
        accepted = False
        for _ in range(8):
            A = H + lam * np.diag(diag_h)
            try:
                dx = -np.linalg.solve(A, g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.all(np.isfinite(dx)):
                lam *= 10.0
                continue
            cand_wc, cand_bb, cand_s = _apply_delta(t_wc, t_bb, s_board, dx)
            rc, _, _ = _residuals(cand_wc, cand_bb, cand_s)
            cand_cost, cand_w = _huber_cost(rc, n_px, n_depth)
            if cand_cost < cost:
                improvement = cost - cand_cost
                t_wc, t_bb, s_board = cand_wc, cand_bb, cand_s
                r0, cost, w = rc, cand_cost, cand_w
                lam = max(1e-7, lam * 0.35)
                accepted = True
                if improvement < 1e-6 or float(np.linalg.norm(dx)) < 1e-6:
                    return t_wc, t_bb, s_board
                break
            lam = min(1e6, lam * 5.0)
        if not accepted:
            break

    return t_wc, t_bb, s_board


def _bundle_adjust_handeye_with_joints_lm(
    views: list[dict[str, Any]],
    K: np.ndarray,
    dist: np.ndarray,
    t_wc_init: np.ndarray,
    t_bb_init: np.ndarray,
    *,
    s_board_init: float = 1.0,
    depth_weight_px_per_mm: float = 0.25,
    huber_delta_px: float = 2.0,
    max_dq_deg: float = 14.0,
    max_iters: int = 45,
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
    """16-DoF Huber-LM 联合自标定 (T_wrist_cam, T_base_board, s_board, ΔJ2, ΔJ3, ΔJ4)。

    消除手动目视姿态校准（arm_view_calibration）在 J2/J3/J4 上残留的 3°~8° 零位偏置，
    彻底打通腕部相机外参与物理夹爪正/逆运动学的一致性（在倾斜桌面上同样满秩可观）。
    """
    from so101.kinematics.fk import fk_wrist_tf_deg

    t_wc = t_wc_init.copy()
    t_bb = t_bb_init.copy()
    s_board = float(max(0.85, min(1.04, s_board_init)))
    dq = np.zeros(3, dtype=np.float64)  # [ΔJ2, ΔJ3, ΔJ4] deg

    q0_list = [np.asarray(v["q_deg"], dtype=np.float64).reshape(5) for v in views]
    obj_list = [v["obj_points"] for v in views]
    obs_list = [v["corners"] for v in views]
    depth_z_list = [v.get("corner_depths_mm") for v in views]
    has_depth = any(isinstance(dz, np.ndarray) and int(np.count_nonzero(dz > 0.0)) > 0 for dz in depth_z_list)

    def _wrist_tfs_for_dq(cur_dq: np.ndarray) -> list[np.ndarray]:
        out: list[np.ndarray] = []
        d2, d3, d4 = float(cur_dq[0]), float(cur_dq[1]), float(cur_dq[2])
        for q0 in q0_list:
            q = [float(q0[0]), float(q0[1]) + d2, float(q0[2]) + d3, float(q0[3]) + d4, float(q0[4])]
            w = np.asarray(fk_wrist_tf_deg(q), dtype=np.float64).reshape(4, 4)
            w[:3, 3] *= 1000.0
            out.append(_se3_inv(w))
        return out

    def _apply_delta(
        cur_wc: np.ndarray, cur_bb: np.ndarray, cur_s: float, cur_dq: np.ndarray, dx: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
        new_wc = cur_wc.copy()
        new_wc[:3, :3] = cur_wc[:3, :3] @ _so3_exp(dx[0:3])
        new_wc[:3, 3] = cur_wc[:3, 3] + dx[3:6]
        new_bb = cur_bb.copy()
        new_bb[:3, :3] = cur_bb[:3, :3] @ _so3_exp(dx[6:9])
        new_bb[:3, 3] = cur_bb[:3, 3] + dx[9:12]
        new_s = max(0.85, min(1.04, cur_s + float(dx[12])))
        new_dq = np.clip(cur_dq + dx[13:16], -max_dq_deg, max_dq_deg)
        return new_wc, new_bb, new_s, new_dq

    def _residuals(
        cur_wc: np.ndarray,
        cur_bb: np.ndarray,
        cur_s: float,
        cur_dq: np.ndarray,
        inv_bw_list: list[np.ndarray] | None = None,
    ) -> tuple[np.ndarray, int, int]:
        inv_wc = _se3_inv(cur_wc)
        inv_bws = inv_bw_list if inv_bw_list is not None else _wrist_tfs_for_dq(cur_dq)
        px_chunks: list[np.ndarray] = []
        d_chunks: list[np.ndarray] = []
        for inv_bw, obj_pts, obs_pts, dz_arr in zip(inv_bws, obj_list, obs_list, depth_z_list):
            t_cb = inv_wc @ inv_bw @ cur_bb
            p_cam = ((obj_pts * cur_s) @ t_cb[:3, :3].T) + t_cb[:3, 3]
            pred_uv = _project_points_pinhole_dist(p_cam, K, dist)
            px_chunks.append((pred_uv - obs_pts).reshape(-1))
            if has_depth and isinstance(dz_arr, np.ndarray) and dz_arr.shape[0] == p_cam.shape[0]:
                valid_d = dz_arr > 0.0
                if np.any(valid_d):
                    d_chunks.append((p_cam[valid_d, 2] - dz_arr[valid_d]) * depth_weight_px_per_mm)
        px_res = np.concatenate(px_chunks) if px_chunks else np.empty(0, dtype=np.float64)
        n_px = int(px_res.size)
        d_vec = np.empty(0, dtype=np.float64)
        if d_chunks:
            d_raw = np.concatenate(d_chunks) / max(1e-6, depth_weight_px_per_mm)
            med_b = float(np.median(d_raw))
            excess_b = max(0.0, abs(med_b) - 2.5) * (1.0 if med_b >= 0.0 else -1.0)
            d_vec = (d_raw - med_b + excess_b) * depth_weight_px_per_mm
        n_depth = int(d_vec.size)
        # 宽松 4.5° 水平桌面死区（允许真实斜桌零惩罚，仅防止极端退化）+ 轻度关节零偏正则（精确时不漂移）
        bn = cur_bb[:3, 2]
        bn_xy = float(math.hypot(float(bn[0]), float(bn[1])))
        tilt_deadband = math.sin(math.radians(4.5))
        if bn_xy > tilt_deadband and bn_xy > 1e-9:
            excess_ratio = (bn_xy - tilt_deadband) / bn_xy
            w_tilt = 120.0
            tilt_vec = np.array(
                [float(bn[0]) * excess_ratio * w_tilt, float(bn[1]) * excess_ratio * w_tilt],
                dtype=np.float64,
            )
        else:
            tilt_vec = np.zeros(2, dtype=np.float64)
        dq_reg = cur_dq * 0.20
        return np.concatenate([px_res, d_vec, tilt_vec, dq_reg]), n_px, n_depth

    def _huber_cost(r: np.ndarray, n_px: int, n_depth: int) -> tuple[float, np.ndarray]:
        r_px = r[:n_px].reshape(-1, 2)
        norms = np.linalg.norm(r_px, axis=1)
        w_pt = np.where(norms <= huber_delta_px, 1.0, huber_delta_px / np.maximum(norms, 1e-9))
        w_parts = [np.repeat(w_pt, 2)]
        if n_depth > 0:
            r_d = r[n_px : n_px + n_depth]
            abs_d = np.abs(r_d)
            d_cap = 3.0
            w_parts.append(np.where(abs_d <= d_cap, 1.0, d_cap / np.maximum(abs_d, 1e-9)))
        n_prior = int(r.size - n_px - n_depth)
        if n_prior > 0:
            w_parts.append(np.ones(n_prior, dtype=np.float64))
        w = np.concatenate(w_parts)
        cost = float(0.5 * np.sum(w * r * r))
        return cost, w

    inv_bw_cur = _wrist_tfs_for_dq(dq)
    r0, n_px, n_depth = _residuals(t_wc, t_bb, s_board, dq, inv_bw_cur)
    if n_px < 24:
        return t_wc, t_bb, s_board, dq

    cost, w = _huber_cost(r0, n_px, n_depth)
    lam = 1e-2
    eps_vec = np.array(
        [1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-4, 2e-3, 2e-3, 2e-3],
        dtype=np.float64,
    )

    for _ in range(max_iters):
        n_res = r0.size
        J = np.empty((n_res, 16), dtype=np.float64)
        for j in range(16):
            dp = np.zeros(16, dtype=np.float64)
            dp[j] = eps_vec[j]
            wc_p, bb_p, s_p, dq_p = _apply_delta(t_wc, t_bb, s_board, dq, dp)
            inv_bw_p = inv_bw_cur if j < 13 else None
            rp, _, _ = _residuals(wc_p, bb_p, s_p, dq_p, inv_bw_p)
            J[:, j] = (rp - r0) / eps_vec[j]

        Jw = J * w[:, None]
        H = Jw.T @ J
        g = Jw.T @ r0
        diag_h = np.maximum(np.diag(H), 1e-6)
        accepted = False
        for _ in range(8):
            A = H + lam * np.diag(diag_h)
            try:
                dx = -np.linalg.solve(A, g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.all(np.isfinite(dx)):
                lam *= 10.0
                continue
            cand_wc, cand_bb, cand_s, cand_dq = _apply_delta(t_wc, t_bb, s_board, dq, dx)
            cand_inv_bw = _wrist_tfs_for_dq(cand_dq)
            rc, _, _ = _residuals(cand_wc, cand_bb, cand_s, cand_dq, cand_inv_bw)
            cand_cost, cand_w = _huber_cost(rc, n_px, n_depth)
            if cand_cost < cost:
                improvement = cost - cand_cost
                t_wc, t_bb, s_board, dq = cand_wc, cand_bb, cand_s, cand_dq
                inv_bw_cur = cand_inv_bw
                r0, cost, w = rc, cand_cost, cand_w
                lam = max(1e-7, lam * 0.35)
                accepted = True
                if improvement < 1e-6 or float(np.linalg.norm(dx)) < 1e-6:
                    return t_wc, t_bb, s_board, dq
                break
            lam = min(1e6, lam * 5.0)
        if not accepted:
            break

    return t_wc, t_bb, s_board, dq


def _estimate_16dof_dq_uncertainty_deg(
    views: list[dict[str, Any]],
    K: np.ndarray,
    dist: np.ndarray,
    t_wc: np.ndarray,
    t_bb: np.ndarray,
    s_board: float,
    dq: np.ndarray,
) -> tuple[float, float]:
    """用像素雅可比 Schur 补计算边际化 (T_wc, T_bb, s_board) 后 [ΔJ2, ΔJ3, ΔJ4] 的后验 1-sigma 不确定度（度）。

    当俯拍视角集 J4 跨度较窄且存在真实舵机回差时，(ΔJ3, -ΔJ4) 零空间会被 t_wc_z 吸收导致
    最小 Schur 奇异值极小、后验不确定度骤增（数度乃至十余度）；该指标可在数学上严格拦截零空间漂移。
    """
    from so101.kinematics.fk import fk_wrist_tf_deg

    q0_list = [np.asarray(v["q_deg"], dtype=np.float64).reshape(5) for v in views]

    def _px_res(cur_wc: np.ndarray, cur_bb: np.ndarray, cur_s: float, cur_dq: np.ndarray) -> np.ndarray:
        inv_wc = _se3_inv(cur_wc)
        chunks: list[np.ndarray] = []
        d2, d3, d4 = float(cur_dq[0]), float(cur_dq[1]), float(cur_dq[2])
        for q0, v in zip(q0_list, views):
            q = [float(q0[0]), float(q0[1]) + d2, float(q0[2]) + d3, float(q0[3]) + d4, float(q0[4])]
            w = np.asarray(fk_wrist_tf_deg(q), dtype=np.float64).reshape(4, 4)
            w[:3, 3] *= 1000.0
            t_cb = inv_wc @ _se3_inv(w) @ cur_bb
            p_cam = ((v["obj_points"] * cur_s) @ t_cb[:3, :3].T) + t_cb[:3, 3]
            chunks.append((_project_points_pinhole_dist(p_cam, K, dist) - v["corners"]).reshape(-1))
        return np.concatenate(chunks) if chunks else np.empty(0, dtype=np.float64)

    r0 = _px_res(t_wc, t_bb, s_board, dq)
    if r0.size < 32 or not np.all(np.isfinite(r0)):
        return 999.0, 0.0

    eps_vec = np.array(
        [1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-4, 2e-3, 2e-3, 2e-3],
        dtype=np.float64,
    )
    J = np.empty((r0.size, 16), dtype=np.float64)
    for j in range(16):
        dp = np.zeros(16, dtype=np.float64)
        dp[j] = eps_vec[j]
        wc_p = t_wc.copy()
        wc_p[:3, :3] = wc_p[:3, :3] @ _so3_exp(dp[0:3])
        wc_p[:3, 3] = wc_p[:3, 3] + dp[3:6]
        bb_p = t_bb.copy()
        bb_p[:3, :3] = bb_p[:3, :3] @ _so3_exp(dp[6:9])
        bb_p[:3, 3] = bb_p[:3, 3] + dp[9:12]
        rp = _px_res(wc_p, bb_p, s_board + float(dp[12]), dq + dp[13:16])
        J[:, j] = (rp - r0) / eps_vec[j]

    if not np.all(np.isfinite(J)):
        return 999.0, 0.0

    sigma_px = float(np.sqrt(np.mean(r0 * r0)))
    H = J.T @ J
    H_ww = H[:13, :13] + np.eye(13, dtype=np.float64) * 1e-6
    H_wq = H[:13, 13:]
    H_qq = H[13:, 13:]
    try:
        S_qq = H_qq - H_wq.T @ np.linalg.solve(H_ww, H_wq)
        S_qq = 0.5 * (S_qq + S_qq.T)
        eigvals = np.linalg.eigvalsh(S_qq)
    except np.linalg.LinAlgError:
        return 999.0, 0.0
    min_eig = float(np.min(eigvals))
    if not math.isfinite(min_eig) or min_eig <= 1e-6:
        return 999.0, 0.0
    min_sv = math.sqrt(min_eig)
    return sigma_px / min_sv, min_sv


def _plane_from_tf(t_base_board: np.ndarray) -> tuple[list[float], np.ndarray]:
    """由标定板在基坐标系下的 4x4 位姿导出板面平面方程 z = a*x + b*y + c 与法向量。"""
    normal = t_base_board[:3, 2].copy()
    if float(normal[2]) < 0.0:
        normal = -normal
    origin = t_base_board[:3, 3]
    nz = float(normal[2])
    if abs(nz) < 1e-4:
        raise ValueError("标定板平面近似竖直，无法导出水平桌面方程")
    a = -float(normal[0]) / nz
    b = -float(normal[1]) / nz
    c = float(np.dot(normal, origin)) / nz
    return [round(a, 6), round(b, 6), round(c, 3)], normal


def solve_handeye_6dof(
    observations: list[dict[str, Any]],
    *,
    image_size: tuple[int, int],
    spec: CharucoBoardSpec | None = None,
    max_reproj_px: float = DEFAULT_MAX_REPROJ_PX,
    max_board_std_mm: float = DEFAULT_MAX_BOARD_STD_MM,
    return_views: bool = False,
) -> dict[str, Any]:
    """由多视角 ChArUco 检测 + 对应腕部 FK 位姿联合解算 6-DoF 眼在手上标定结果。

    observations 每项包含：
    - corners: (N, 2) float64 亚像素角点
    - corner_ids: (N,) int32 角点 ID
    - obj_points: (N, 3) float64 棋盘 3D 角点 (mm)
    - wrist_tf_mm: (4, 4) float64 T_base_wrist（平移单位 mm）
    - depth_u16: 可选 (H, W) uint16 深度图（用于深度偏置交叉校验）
    - depth_scale_mm: 可选 float（默认 0.1）
    """
    cv2 = _cv2()
    board_spec = spec or CharucoBoardSpec()
    img_w, img_h = int(image_size[0]), int(image_size[1])

    valid_views: list[dict[str, Any]] = []
    for obs in observations:
        pts = np.asarray(obs.get("corners"), dtype=np.float64).reshape(-1, 2)
        obj = np.asarray(obs.get("obj_points"), dtype=np.float64).reshape(-1, 3)
        ids = np.asarray(obs.get("corner_ids"), dtype=np.int32).reshape(-1)
        wtf = np.asarray(obs.get("wrist_tf_mm"), dtype=np.float64).reshape(4, 4)
        if pts.shape[0] < 8 or pts.shape[0] != obj.shape[0]:
            continue
        if not np.all(np.isfinite(wtf)) or abs(float(np.linalg.det(wtf[:3, :3])) - 1.0) > 0.05:
            continue
        valid_views.append(
            {
                "corners": pts,
                "corner_ids": ids,
                "obj_points": obj,
                "wrist_tf_mm": wtf,
                "q_deg": obs.get("q_deg"),
                "depth_u16": obs.get("depth_u16"),
                "depth_scale_mm": float(obs.get("depth_scale_mm") or 0.1),
            }
        )

    if len(valid_views) < 6:
        raise ValueError(f"有效 ChArUco 视角不足（当前 {len(valid_views)} 帧，至少需要 6 帧且每帧 >= 8 角点）")

    # 阶段 1：多视角内参标定（固定 k3 防狭角镜头过拟合）
    obj_pts_cv = [v["obj_points"].astype(np.float32) for v in valid_views]
    img_pts_cv = [v["corners"].astype(np.float32).reshape(-1, 1, 2) for v in valid_views]
    k_init = np.array(
        [[img_w * 0.85, 0.0, img_w * 0.5], [0.0, img_w * 0.85, img_h * 0.5], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    flags = int(cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST)
    calib_rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_pts_cv,
        img_pts_cv,
        (img_w, img_h),
        k_init,
        np.zeros((5, 1), dtype=np.float64),
        flags=flags,
    )
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    dist = np.asarray(dist, dtype=np.float64).reshape(-1)
    if dist.size < 5:
        dist = np.pad(dist, (0, 5 - dist.size))
    dist = dist[:5]

    fx, fy = float(K[0, 0]), float(K[1, 1])
    if not (img_w * 0.35 <= fx <= img_w * 2.4 and 0.90 <= fx / max(1e-6, fy) <= 1.11):
        raise ValueError(f"相机内参标定结果异常（fx={fx:.1f}, fy={fy:.1f}），请检查标定板平整度与视角多样性")

    # 阶段 2：逐帧 PnP 精修并剔除明显运动模糊/角点错配离群帧
    per_view_pnp_err: list[float] = []
    t_cb_list: list[np.ndarray] = []
    for v, rv, tv in zip(valid_views, rvecs, tvecs):
        rv_ref = np.asarray(rv, dtype=np.float64).reshape(3, 1)
        tv_ref = np.asarray(tv, dtype=np.float64).reshape(3, 1)
        try:
            rv_ref, tv_ref = cv2.solvePnPRefineLM(
                v["obj_points"].astype(np.float64),
                v["corners"].astype(np.float64).reshape(-1, 1, 2),
                K,
                dist,
                rv_ref,
                tv_ref,
            )
        except Exception:
            pass
        R_cb, _ = cv2.Rodrigues(rv_ref)
        t_cb = np.eye(4, dtype=np.float64)
        t_cb[:3, :3] = R_cb
        t_cb[:3, 3] = tv_ref.reshape(3)
        p_cam = (v["obj_points"] @ R_cb.T) + t_cb[:3, 3]
        pred = _project_points_pinhole_dist(p_cam, K, dist)
        err = float(np.sqrt(np.mean(np.sum((pred - v["corners"]) ** 2, axis=1))))
        per_view_pnp_err.append(err)
        t_cb_list.append(t_cb)

    med_pnp = float(np.median(per_view_pnp_err))
    err_cap = max(2.2, med_pnp * 2.6)
    inlier_indices = [i for i, e in enumerate(per_view_pnp_err) if e <= err_cap]
    if len(inlier_indices) < 6:
        inlier_indices = list(np.argsort(per_view_pnp_err)[: max(6, len(valid_views))])

    kept_views = [valid_views[i] for i in inlier_indices]
    kept_t_cb = [t_cb_list[i] for i in inlier_indices]

    # 阶段 2.5：提取各角点实测 D405 深度，直接锁定打印缩放初值并作为 BA 光轴物理锚点
    # （彻底消除低自由度机械臂沿相机光轴方向的 s_board <-> t_wc_z 退化漂移）
    depth_scale_ratios: list[float] = []
    for v, t_cb_i in zip(kept_views, kept_t_cb):
        d_u16 = v.get("depth_u16")
        if d_u16 is None or not isinstance(d_u16, np.ndarray) or d_u16.size == 0:
            v["corner_depths_mm"] = None
            continue
        dh, dw = int(d_u16.shape[0]), int(d_u16.shape[1])
        d_scale = float(v.get("depth_scale_mm") or 0.1)
        p_cam_pnp = (v["obj_points"] @ t_cb_i[:3, :3].T) + t_cb_i[:3, 3]
        sx = float(dw) / float(img_w)
        sy = float(dh) / float(img_h)
        c_depths = np.zeros(v["corners"].shape[0], dtype=np.float64)
        for ci, ((u_px, v_px), z_pnp) in enumerate(zip(v["corners"], p_cam_pnp[:, 2])):
            if z_pnp < 70.0 or z_pnp > 650.0:
                continue
            du = int(round(float(u_px) * sx))
            dv = int(round(float(v_px) * sy))
            if 2 <= du < dw - 2 and 2 <= dv < dh - 2:
                patch = d_u16[dv - 1 : dv + 2, du - 1 : du + 2]
                nz = patch[patch > 0]
                if nz.size >= 4:
                    z_d = float(np.median(nz)) * d_scale
                    if 68.0 <= z_d <= 680.0:
                        ratio = z_d / float(z_pnp)
                        if 0.80 <= ratio <= 1.12:
                            c_depths[ci] = z_d
                            depth_scale_ratios.append(ratio)
        v["corner_depths_mm"] = c_depths

    # 若 D405 实测角点深度充足：以物理深度估算打印缩放初值（A4 物理上不可能 > 103%），并用深度约束锚定光轴
    s_init = 1.0
    if len(depth_scale_ratios) >= 24:
        s_init = float(max(0.86, min(1.03, float(np.median(depth_scale_ratios)))))

    # 阶段 3：多解法 cv2.calibrateHandEye 初值择优（先按 s_init 缩放 t_t2c 对齐真实物理尺度）
    all_kept_views = list(kept_views)
    all_kept_t_cb = list(kept_t_cb)
    r_g2b = [v["wrist_tf_mm"][:3, :3] for v in kept_views]
    t_g2b = [v["wrist_tf_mm"][:3, 3].reshape(3, 1) for v in kept_views]
    r_t2c = [t[:3, :3] for t in kept_t_cb]
    t_t2c = [(t[:3, 3] * s_init).reshape(3, 1) for t in kept_t_cb]

    methods = [
        ("PARK", cv2.CALIB_HAND_EYE_PARK),
        ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
        ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
        ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
    ]

    seed_candidates: list[tuple[float, str, np.ndarray, np.ndarray]] = []
    for m_name, m_flag in methods:
        try:
            r_c2g, t_c2g = cv2.calibrateHandEye(r_g2b, t_g2b, r_t2c, t_t2c, method=m_flag)
            t_wc = np.eye(4, dtype=np.float64)
            t_wc[:3, :3] = np.asarray(r_c2g, dtype=np.float64).reshape(3, 3)
            t_wc[:3, 3] = np.asarray(t_c2g, dtype=np.float64).reshape(3)
            if not np.all(np.isfinite(t_wc)):
                continue
            if float(np.linalg.norm(t_wc[:3, 3])) > 220.0:
                continue
            implied_bb = []
            for v, t_cb in zip(kept_views, kept_t_cb):
                t_cb_s = t_cb.copy()
                t_cb_s[:3, 3] = t_cb[:3, 3] * s_init
                implied_bb.append(v["wrist_tf_mm"] @ t_wc @ t_cb_s)
            t_bb = _average_se3(implied_bb)
            inv_wc = _se3_inv(t_wc)
            sq_errs: list[float] = []
            for v in kept_views:
                t_cb_pred = inv_wc @ _se3_inv(v["wrist_tf_mm"]) @ t_bb
                p_cam = ((v["obj_points"] * s_init) @ t_cb_pred[:3, :3].T) + t_cb_pred[:3, 3]
                if np.any(p_cam[:, 2] <= 10.0):
                    sq_errs.append(1e6)
                    continue
                pred = _project_points_pinhole_dist(p_cam, K, dist)
                sq_errs.extend(np.sum((pred - v["corners"]) ** 2, axis=1).tolist())
            rmse = float(math.sqrt(float(np.mean(sq_errs)))) if sq_errs else 1e6
            seed_candidates.append((rmse, m_name, t_wc, t_bb))
        except Exception:
            continue

    if not seed_candidates:
        raise ValueError("所有手眼求解器均未收敛，请检查机械臂各采集位姿是否充分覆盖俯仰/翻滚角")

    # 阶段 4：对前 2 个差异显著的初值分别执行 Huber-LM 联合精修，择优防局部极小
    seed_candidates.sort(key=lambda item: item[0])
    chosen_seeds: list[tuple[float, str, np.ndarray, np.ndarray]] = [seed_candidates[0]]
    for cand in seed_candidates[1:]:
        if len(chosen_seeds) >= 2:
            break
        prev_wc = chosen_seeds[0][2]
        t_diff = float(np.linalg.norm(cand[2][:3, 3] - prev_wc[:3, 3]))
        r_diff = math.degrees(float(np.linalg.norm(_so3_log(prev_wc[:3, :3].T @ cand[2][:3, :3]))))
        if t_diff >= 4.0 or r_diff >= 2.0:
            chosen_seeds.append(cand)

    best_ba: tuple[float, str, np.ndarray, np.ndarray, float] | None = None
    for _, m_name, t_wc_s, t_bb_s in chosen_seeds:
        wc_c, bb_c, s_c = _bundle_adjust_handeye_lm(
            kept_views, K, dist, t_wc_s, t_bb_s, s_board_init=s_init, optimize_board_scale=True
        )
        inv_wc_c = _se3_inv(wc_c)
        mean_c_list: list[float] = []
        for v in kept_views:
            t_cb_p = inv_wc_c @ _se3_inv(v["wrist_tf_mm"]) @ bb_c
            p_c = ((v["obj_points"] * s_c) @ t_cb_p[:3, :3].T) + t_cb_p[:3, 3]
            pr = _project_points_pinhole_dist(p_c, K, dist)
            mean_c_list.append(float(np.mean(np.linalg.norm(pr - v["corners"], axis=1))))
        score_c = float(np.mean(mean_c_list)) if mean_c_list else 1e6
        if best_ba is None or score_c < best_ba[0]:
            best_ba = (score_c, m_name, wc_c, bb_c, s_c)

    assert best_ba is not None
    _, seed_method, t_wc_opt, t_bb_opt, s_board = best_ba

    # 两轮离群视角剔除（如底座微晃、J1 回差或边缘半遮挡导致的单帧跳变，始终保留 >= 8 个满秩视角）
    for _prune_round in range(2):
        if len(kept_views) < 9:
            break
        inv_wc_1 = _se3_inv(t_wc_opt)
        pass_errs: list[float] = []
        for v in kept_views:
            t_cb_pred = inv_wc_1 @ _se3_inv(v["wrist_tf_mm"]) @ t_bb_opt
            p_cam = ((v["obj_points"] * s_board) @ t_cb_pred[:3, :3].T) + t_cb_pred[:3, 3]
            pred = _project_points_pinhole_dist(p_cam, K, dist)
            pass_errs.append(float(np.mean(np.linalg.norm(pred - v["corners"], axis=1))))
        mean_v = float(np.mean(pass_errs))
        med_v = float(np.median(pass_errs))
        prune_cap = max(2.6, min(4.8, med_v * 1.55))
        order_v = list(np.argsort(pass_errs))
        pruned_idx = [i for i in order_v if pass_errs[i] <= prune_cap]
        min_keep = max(8, len(kept_views) - 2)
        if len(pruned_idx) < min_keep:
            pruned_idx = order_v[:min_keep]
        elif len(pruned_idx) >= len(kept_views) and mean_v > 2.8 and len(kept_views) >= 10:
            pruned_idx = order_v[: len(kept_views) - 2]
        if len(pruned_idx) >= len(kept_views):
            break
        pruned_idx.sort()
        kept_views = [kept_views[i] for i in pruned_idx]
        kept_t_cb = [kept_t_cb[i] for i in pruned_idx]
        t_wc_opt, t_bb_opt, s_board = _bundle_adjust_handeye_lm(
            kept_views, K, dist, t_wc_opt, t_bb_opt, s_board_init=s_board, optimize_board_scale=True
        )

    # 阶段 4B：当观测附带真实关节角 q_deg 时，尝试 16-DoF 联合自标定 (T_wrist_cam, T_base_board, s_board, ΔJ2, ΔJ3, ΔJ4)
    # 消除人工目视姿态校准残留的 3°~8° 关节零位偏置，显著提升跨姿态点图与悬停抓取 XY 一致性
    joint_offset_delta_deg: dict[str, float] = {"2": 0.0, "3": 0.0, "4": 0.0}
    has_q_deg = all(
        isinstance(v.get("q_deg"), (list, tuple, np.ndarray)) and len(v["q_deg"]) == 5
        for v in all_kept_views
    )
    if has_q_deg and len(all_kept_views) >= 8:
        try:
            from so101.kinematics.fk import fk_wrist_tf_deg

            # 先评估当前 13-DoF 基线重投影与 3D 标定板一致性
            inv_wc_13 = _se3_inv(t_wc_opt)
            errs_13: list[float] = []
            c_13: list[np.ndarray] = []
            bc_13 = np.array(
                [0.5 * (board_spec.cols - 2) * board_spec.square_mm * s_board, 0.5 * (board_spec.rows - 2) * board_spec.square_mm * s_board, 0.0],
                dtype=np.float64,
            )
            for v, t_cb_i in zip(kept_views, kept_t_cb):
                t_cb_p = inv_wc_13 @ _se3_inv(v["wrist_tf_mm"]) @ t_bb_opt
                p_c = ((v["obj_points"] * s_board) @ t_cb_p[:3, :3].T) + t_cb_p[:3, 3]
                errs_13.extend(np.linalg.norm(_project_points_pinhole_dist(p_c, K, dist) - v["corners"], axis=1).tolist())
                t_cb_s = t_cb_i.copy()
                t_cb_s[:3, 3] = t_cb_i[:3, 3] * s_board
                t_bb_i = v["wrist_tf_mm"] @ t_wc_opt @ t_cb_s
                c_13.append((t_bb_i[:3, :3] @ bc_13) + t_bb_i[:3, 3])
            reproj_13 = float(np.mean(errs_13)) if errs_13 else 1e6
            c13_arr = np.asarray(c_13, dtype=np.float64)
            std_13 = float(np.sqrt(np.mean(np.sum((c13_arr - np.median(c13_arr, axis=0)) ** 2, axis=1))))

            # 在完整视角集上从干净的 calibrateHandEye 初值与 13-DoF 解双路择优做 16-DoF 联合优化 + 1 轮离群剔除 + 精修
            j_views = [dict(v) for v in all_kept_views]
            j_t_cbs = list(all_kept_t_cb)
            j_inits: list[tuple[np.ndarray, np.ndarray, float]] = [
                (chosen_seeds[0][2], chosen_seeds[0][3], s_init),
                (t_wc_opt, t_bb_opt, s_init),
            ]
            best_j16: tuple[float, np.ndarray, np.ndarray, float, np.ndarray] | None = None
            for wc_0, bb_0, s_0 in j_inits:
                wc_c, bb_c, s_c, dq_c = _bundle_adjust_handeye_with_joints_lm(
                    j_views, K, dist, wc_0, bb_0, s_board_init=s_0, max_iters=65
                )
                inv_c = _se3_inv(wc_c)
                c_errs: list[float] = []
                for v in j_views:
                    q0 = v["q_deg"]
                    q_cor = [float(q0[0]), float(q0[1]) + float(dq_c[0]), float(q0[2]) + float(dq_c[1]), float(q0[3]) + float(dq_c[2]), float(q0[4])]
                    w_cor = np.asarray(fk_wrist_tf_deg(q_cor), dtype=np.float64).reshape(4, 4)
                    w_cor[:3, 3] *= 1000.0
                    p_c = ((v["obj_points"] * s_c) @ (inv_c @ _se3_inv(w_cor) @ bb_c)[:3, :3].T) + (inv_c @ _se3_inv(w_cor) @ bb_c)[:3, 3]
                    c_errs.append(float(np.mean(np.linalg.norm(_project_points_pinhole_dist(p_c, K, dist) - v["corners"], axis=1))))
                sc = float(np.mean(c_errs)) if c_errs else 1e6
                if best_j16 is None or sc < best_j16[0]:
                    best_j16 = (sc, wc_c, bb_c, s_c, dq_c)
            assert best_j16 is not None
            _, wc_j, bb_j, s_j, dq_j = best_j16
            if len(j_views) >= 10:
                inv_wc_j = _se3_inv(wc_j)
                j_errs: list[float] = []
                for v in j_views:
                    q0 = v["q_deg"]
                    q_cor = [float(q0[0]), float(q0[1]) + float(dq_j[0]), float(q0[2]) + float(dq_j[1]), float(q0[3]) + float(dq_j[2]), float(q0[4])]
                    w_cor = np.asarray(fk_wrist_tf_deg(q_cor), dtype=np.float64).reshape(4, 4)
                    w_cor[:3, 3] *= 1000.0
                    p_c = ((v["obj_points"] * s_j) @ (inv_wc_j @ _se3_inv(w_cor) @ bb_j)[:3, :3].T) + (inv_wc_j @ _se3_inv(w_cor) @ bb_j)[:3, 3]
                    j_errs.append(float(np.mean(np.linalg.norm(_project_points_pinhole_dist(p_c, K, dist) - v["corners"], axis=1))))
                med_j = float(np.median(j_errs))
                cap_j = max(2.2, min(4.2, med_j * 1.55))
                ord_j = list(np.argsort(j_errs))
                keep_j = [i for i in ord_j if j_errs[i] <= cap_j]
                min_j = max(8, len(j_views) - 3)
                if len(keep_j) < min_j:
                    keep_j = ord_j[:min_j]
                if len(keep_j) < len(j_views):
                    keep_j.sort()
                    j_views = [j_views[i] for i in keep_j]
                    j_t_cbs = [j_t_cbs[i] for i in keep_j]
                    wc_j, bb_j, s_j, dq_j = _bundle_adjust_handeye_with_joints_lm(
                        j_views, K, dist, wc_j, bb_j, s_board_init=s_j
                    )

            # 校验 16-DoF 联合结果是否真正带来显著且物理合理的精度提升
            inv_wc_j = _se3_inv(wc_j)
            errs_16: list[float] = []
            c_16: list[np.ndarray] = []
            bc_16 = np.array(
                [0.5 * (board_spec.cols - 2) * board_spec.square_mm * s_j, 0.5 * (board_spec.rows - 2) * board_spec.square_mm * s_j, 0.0],
                dtype=np.float64,
            )
            for v, t_cb_i in zip(j_views, j_t_cbs):
                q0 = v["q_deg"]
                q_cor = [float(q0[0]), float(q0[1]) + float(dq_j[0]), float(q0[2]) + float(dq_j[1]), float(q0[3]) + float(dq_j[2]), float(q0[4])]
                w_cor = np.asarray(fk_wrist_tf_deg(q_cor), dtype=np.float64).reshape(4, 4)
                w_cor[:3, 3] *= 1000.0
                v["wrist_tf_mm"] = w_cor
                t_cb_p = inv_wc_j @ _se3_inv(w_cor) @ bb_j
                p_c = ((v["obj_points"] * s_j) @ t_cb_p[:3, :3].T) + t_cb_p[:3, 3]
                errs_16.extend(np.linalg.norm(_project_points_pinhole_dist(p_c, K, dist) - v["corners"], axis=1).tolist())
                t_cb_s = t_cb_i.copy()
                t_cb_s[:3, 3] = t_cb_i[:3, 3] * s_j
                t_bb_i = w_cor @ wc_j @ t_cb_s
                c_16.append((t_bb_i[:3, :3] @ bc_16) + t_bb_i[:3, 3])
            reproj_16 = float(np.mean(errs_16)) if errs_16 else 1e6
            c16_arr = np.asarray(c_16, dtype=np.float64)
            std_16 = float(np.sqrt(np.mean(np.sum((c16_arr - np.median(c16_arr, axis=0)) ** 2, axis=1))))
            max_abs_dq = float(np.max(np.abs(dq_j)))
            dq_std_deg, _ = _estimate_16dof_dq_uncertainty_deg(j_views, K, dist, wc_j, bb_j, s_j, dq_j)
            # 拦截 (ΔJ3, -ΔJ4) 反向零空间漂移：俯拍 J4 跨度窄时 ΔJ3=+α/ΔJ4=-α 可被 t_wc_z 几乎完全吸收，
            # 但在垂降抓取姿态（J4≈20°）会放大为 15~25mm 水平前冲与 -10~15mm 虚高偏置
            nullspace_spike = (float(dq_j[1]) * float(dq_j[2]) < -12.0) and (abs(float(dq_j[1]) - float(dq_j[2])) > 8.0)

            if (
                0.4 <= max_abs_dq <= 10.0
                and not nullspace_spike
                and dq_std_deg <= 0.95
                and reproj_16 <= 1.15
                and reproj_16 < reproj_13 - 0.25
                and std_16 <= max(std_13 + 0.35, 3.0)
                and float(np.linalg.norm(wc_j[:3, 3])) <= 185.0
            ):
                t_wc_opt, t_bb_opt, s_board = wc_j, bb_j, s_j
                kept_views, kept_t_cb = j_views, j_t_cbs
                joint_offset_delta_deg = {
                    "2": round(float(dq_j[0]), 2),
                    "3": round(float(dq_j[1]), 2),
                    "4": round(float(dq_j[2]), 2),
                }
        except Exception:
            pass

    # 阶段 5：统计最终 2D 重投影精度与 3D 棋盘一致性（同步应用打印缩放比 s_board）
    inv_wc_opt = _se3_inv(t_wc_opt)
    all_px_errs: list[float] = []
    per_view_errs: list[float] = []
    implied_board_centers: list[np.ndarray] = []
    implied_board_rots: list[np.ndarray] = []
    board_center_local = np.array(
        [
            0.5 * (board_spec.cols - 2) * board_spec.square_mm * s_board,
            0.5 * (board_spec.rows - 2) * board_spec.square_mm * s_board,
            0.0,
        ],
        dtype=np.float64,
    )

    for v, t_cb_i in zip(kept_views, kept_t_cb):
        t_cb_pred = inv_wc_opt @ _se3_inv(v["wrist_tf_mm"]) @ t_bb_opt
        p_cam = ((v["obj_points"] * s_board) @ t_cb_pred[:3, :3].T) + t_cb_pred[:3, 3]
        pred = _project_points_pinhole_dist(p_cam, K, dist)
        errs = np.linalg.norm(pred - v["corners"], axis=1)
        all_px_errs.extend(errs.tolist())
        per_view_errs.append(round(float(np.mean(errs)), 3))

        t_cb_scaled = t_cb_i.copy()
        t_cb_scaled[:3, 3] = t_cb_i[:3, 3] * s_board
        t_bb_i = v["wrist_tf_mm"] @ t_wc_opt @ t_cb_scaled
        center_i = (t_bb_i[:3, :3] @ board_center_local) + t_bb_i[:3, 3]
        implied_board_centers.append(center_i)
        implied_board_rots.append(t_bb_i[:3, :3])

    err_arr = np.asarray(all_px_errs, dtype=np.float64)
    reproj_mean_px = float(np.mean(err_arr))
    reproj_rmse_px = float(np.sqrt(np.mean(err_arr ** 2)))
    reproj_p95_px = float(np.percentile(err_arr, 95))

    centers_arr = np.asarray(implied_board_centers, dtype=np.float64)
    center_med = np.median(centers_arr, axis=0)
    board_pos_std_mm = float(np.sqrt(np.mean(np.sum((centers_arr - center_med) ** 2, axis=1))))

    rot_errs_deg = [
        math.degrees(float(np.linalg.norm(_so3_log(t_bb_opt[:3, :3].T @ r_i)))) for r_i in implied_board_rots
    ]
    board_rot_std_deg = float(np.sqrt(np.mean(np.square(rot_errs_deg)))) if rot_errs_deg else 0.0

    # 阶段 6：D405 深度尺度/Z 偏置交叉校验（若采集时附带深度帧）
    depth_diffs: list[float] = []
    for v in kept_views:
        d_u16 = v.get("depth_u16")
        if d_u16 is None or not isinstance(d_u16, np.ndarray) or d_u16.size == 0:
            continue
        dh, dw = int(d_u16.shape[0]), int(d_u16.shape[1])
        d_scale = float(v.get("depth_scale_mm") or 0.1)
        t_cb_pred = inv_wc_opt @ _se3_inv(v["wrist_tf_mm"]) @ t_bb_opt
        p_cam = ((v["obj_points"] * s_board) @ t_cb_pred[:3, :3].T) + t_cb_pred[:3, 3]
        sx = float(dw) / float(img_w)
        sy = float(dh) / float(img_h)
        for (u_px, v_px), z_true in zip(v["corners"], p_cam[:, 2]):
            if z_true < 70.0 or z_true > 650.0:
                continue
            du = int(round(float(u_px) * sx))
            dv = int(round(float(v_px) * sy))
            if 2 <= du < dw - 2 and 2 <= dv < dh - 2:
                patch = d_u16[dv - 1 : dv + 2, du - 1 : du + 2]
                nz = patch[patch > 0]
                if nz.size >= 4:
                    z_d = float(np.median(nz)) * d_scale
                    if 65.0 <= z_d <= 700.0 and abs(z_true - z_d) <= 45.0:
                        depth_diffs.append(float(z_true - z_d))

    depth_z_bias_mm = 0.0
    depth_consistency_mae_mm: float | None = None
    if len(depth_diffs) >= 16:
        dd = np.asarray(depth_diffs, dtype=np.float64)
        raw_bias = float(np.median(dd))
        # D405 RGB 与深度共光路，真实偏置仅在 ±6mm 内，超界则说明外参有残留偏差，限幅防污染 3D 测量
        depth_z_bias_mm = round(max(-6.0, min(6.0, raw_bias)), 2)
        depth_consistency_mae_mm = round(float(np.median(np.abs(dd - raw_bias))), 2)

    board_plane_base, _ = _plane_from_tf(t_bb_opt)
    board_center_base = (t_bb_opt[:3, :3] @ board_center_local) + t_bb_opt[:3, 3]

    # 精度门禁判定
    gate_reasons: list[str] = []
    if reproj_mean_px > float(max_reproj_px):
        gate_reasons.append(f"重投影均值误差 {reproj_mean_px:.2f} px 超过门禁 {max_reproj_px:.1f} px")
    if board_pos_std_mm > float(max_board_std_mm):
        gate_reasons.append(f"3D 标定板位置一致性 {board_pos_std_mm:.2f} mm 超过门禁 {max_board_std_mm:.1f} mm")

    return {
        "ok": len(gate_reasons) == 0,
        "gate_passed": len(gate_reasons) == 0,
        "gate_reasons": gate_reasons,
        "seed_method": seed_method,
        "views_total": len(observations),
        "views_used": len(kept_views),
        "image_width": img_w,
        "image_height": img_h,
        "board_spec": board_spec.to_dict(),
        "board_scale": round(s_board, 4),
        "effective_square_mm": round(board_spec.square_mm * s_board, 2),
        "camera_matrix": [[round(float(x), 4) for x in row] for row in K.tolist()],
        "dist_coeffs": [round(float(x), 6) for x in dist.tolist()],
        "cam_in_ee_tf": [[round(float(x), 6) for x in row] for row in t_wc_opt.tolist()],
        "board_in_base_tf": [[round(float(x), 6) for x in row] for row in t_bb_opt.tolist()],
        "board_plane_base": board_plane_base,
        "board_center_base_mm": [round(float(x), 2) for x in board_center_base.tolist()],
        "joint_offset_delta_deg": joint_offset_delta_deg,
        "depth_z_bias_mm": depth_z_bias_mm,
        "depth_consistency_mae_mm": depth_consistency_mae_mm,
        "depth_samples_checked": len(depth_diffs),
        "metrics": {
            "intrinsic_rms_px": round(float(calib_rms), 3),
            "reproj_mean_px": round(reproj_mean_px, 3),
            "reproj_rmse_px": round(reproj_rmse_px, 3),
            "reproj_p95_px": round(reproj_p95_px, 3),
            "board_pos_std_mm": round(board_pos_std_mm, 2),
            "board_rot_std_deg": round(board_rot_std_deg, 2),
            "board_scale": round(s_board, 4),
            "effective_square_mm": round(board_spec.square_mm * s_board, 2),
            "per_view_reproj_px": per_view_errs,
        },
        **({"_kept_views": kept_views} if return_views else {}),
    }


# ==============================================================================
# 机械臂固有径向重力下垂解耦模型（2 点近/远触板标定，永久复用）
# ==============================================================================


def default_sag_model() -> dict[str, Any]:
    return {
        "calibrated": False,
        "r0_mm": SAG_REF_RADIUS_MM,
        "c0_mm": 0.0,
        "k_sag": 0.0,
        "plane_offset": None,
        "xy_offset_mm": [0.0, 0.0],
        "samples": [],
    }


def eval_sag_dz_mm(sag_model: dict[str, Any] | None, x_mm: float, y_mm: float) -> float:
    """计算在基坐标系水平坐标 (x_mm, y_mm) 处所需的机械臂固有重力下垂与倾角补偿 Δz_sag(x, y) (mm)。"""
    if not isinstance(sag_model, dict) or not sag_model.get("calibrated"):
        return 0.0
    po = sag_model.get("plane_offset")
    if isinstance(po, list) and len(po) == 3 and all(math.isfinite(float(v)) for v in po):
        dz_p = float(po[0]) * float(x_mm) + float(po[1]) * float(y_mm) + float(po[2])
        return max(-40.0, min(40.0, dz_p))
    r0 = float(sag_model.get("r0_mm") or SAG_REF_RADIUS_MM)
    c0 = float(sag_model.get("c0_mm") or 0.0)
    k = float(sag_model.get("k_sag") or 0.0)
    if not (math.isfinite(r0) and math.isfinite(c0) and math.isfinite(k)):
        return 0.0
    r = math.hypot(float(x_mm), float(y_mm))
    return max(-35.0, min(40.0, c0 + k * (r - r0)))




def refine_handeye_j4_with_near_touches(
    views: list[dict[str, Any]],
    near_touch_q_list: list[list[float]],
    camera_matrix: np.ndarray | list[list[float]],
    dist_coeffs: np.ndarray | list[float],
    t_wc_init: np.ndarray | list[list[float]],
    t_bb_init: np.ndarray | list[list[float]],
    *,
    s_board_init: float = 1.0,
    spec: CharucoBoardSpec | None = None,
    nominal_near_sag_mm: float = 1.0,
    max_dq4_deg: float = 8.0,
    max_iters: int = 40,
) -> dict[str, Any]:
    """14-DoF 视觉+近端触板闭环联合精修 (T_wrist_cam, T_base_board, s_board, ΔJ4)。

    在完成硬件限位对齐与 6-DoF 手眼标定后，利用第 2 步垂降（pitch=90°）近端触板高度约束
    打破俯拍视角中 (ΔJ4, t_wc_z) 的弱可观退化，自动消除 3D 打印机械硬限位个体 ±2°~4° 公差。
    """
    from so101.kinematics.fk import fk_wrist_tf_deg
    from so101.kinematics.gripper import get_tcp_tip_tf

    if len(views) < 6 or not near_touch_q_list:
        return {"ok": False, "reason": "insufficient_inputs"}

    board_spec = spec or CharucoBoardSpec()
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    dist = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    t_wc = np.asarray(t_wc_init, dtype=np.float64).reshape(4, 4).copy()
    t_bb = np.asarray(t_bb_init, dtype=np.float64).reshape(4, 4).copy()
    s_b = float(max(0.85, min(1.04, s_board_init)))
    dq4 = 0.0

    tip_tf = np.asarray(get_tcp_tip_tf(), dtype=np.float64).reshape(4, 4)
    tip_tf[:3, 3] *= 1000.0

    def _fk_tip_mm(q_deg: list[float]) -> np.ndarray:
        w = np.asarray(fk_wrist_tf_deg(q_deg), dtype=np.float64).reshape(4, 4)
        w[:3, 3] *= 1000.0
        return (w @ tip_tf)[:3, 3]

    q0_list = [np.asarray(v["q_deg"], dtype=np.float64).reshape(5) for v in views]
    obj_list = [np.asarray(v["obj_points"], dtype=np.float64).reshape(-1, 3) for v in views]
    obs_list = [np.asarray(v["corners"], dtype=np.float64).reshape(-1, 2) for v in views]
    dz_list = [v.get("corner_depths_mm") for v in views]
    has_depth = any(isinstance(dz, np.ndarray) and int(np.count_nonzero(dz > 0.0)) > 0 for dz in dz_list)
    touch_qs = [np.asarray(q, dtype=np.float64).reshape(5) for q in near_touch_q_list]

    def _apply(cwc: np.ndarray, cbb: np.ndarray, cs: float, cdq4: float, dx: np.ndarray):
        nwc = cwc.copy()
        nwc[:3, :3] = cwc[:3, :3] @ _so3_exp(dx[0:3])
        nwc[:3, 3] = cwc[:3, 3] + dx[3:6]
        nbb = cbb.copy()
        nbb[:3, :3] = cbb[:3, :3] @ _so3_exp(dx[6:9])
        nbb[:3, 3] = cbb[:3, 3] + dx[9:12]
        ns = max(0.85, min(1.04, cs + float(dx[12])))
        ndq4 = max(-max_dq4_deg, min(max_dq4_deg, cdq4 + float(dx[13])))
        return nwc, nbb, ns, ndq4

    def _residuals(cwc: np.ndarray, cbb: np.ndarray, cs: float, cdq4: float) -> tuple[np.ndarray, int, int]:
        inv_wc = _se3_inv(cwc)
        px_chunks: list[np.ndarray] = []
        d_chunks: list[np.ndarray] = []
        for q0, obj, obs, dz in zip(q0_list, obj_list, obs_list, dz_list):
            q = [float(q0[0]), float(q0[1]), float(q0[2]), float(q0[3]) + cdq4, float(q0[4])]
            w = np.asarray(fk_wrist_tf_deg(q), dtype=np.float64).reshape(4, 4)
            w[:3, 3] *= 1000.0
            t_cb = inv_wc @ _se3_inv(w) @ cbb
            p_cam = ((obj * cs) @ t_cb[:3, :3].T) + t_cb[:3, 3]
            px_chunks.append((_project_points_pinhole_dist(p_cam, K, dist) - obs).reshape(-1))
            if has_depth and isinstance(dz, np.ndarray) and dz.shape[0] == p_cam.shape[0]:
                vd = dz > 0.0
                if np.any(vd):
                    d_chunks.append((p_cam[vd, 2] - dz[vd]) * 0.25)
        px_r = np.concatenate(px_chunks) if px_chunks else np.empty(0, dtype=np.float64)
        n_px = int(px_r.size)
        d_r = np.empty(0, dtype=np.float64)
        if d_chunks:
            d_raw = np.concatenate(d_chunks) / 0.25
            med_b = float(np.median(d_raw))
            ex = max(0.0, abs(med_b) - 2.5) * (1.0 if med_b >= 0.0 else -1.0)
            d_r = (d_raw - med_b + ex) * 0.25
        n_d = int(d_r.size)

        normal = cbb[:3, 2].copy()
        if float(normal[2]) < 0.0:
            normal = -normal
        origin = cbb[:3, 3]
        t_res: list[float] = []
        for qt in touch_qs:
            q_cor = [float(qt[0]), float(qt[1]), float(qt[2]), float(qt[3]) + cdq4, float(qt[4])]
            tip = _fk_tip_mm(q_cor)
            sd = float(np.dot(normal, tip - origin)) - float(nominal_near_sag_mm)
            t_res.append(sd * 2.5)

        bn = cbb[:3, 2]
        bn_xy = float(math.hypot(float(bn[0]), float(bn[1])))
        td = math.sin(math.radians(3.5))
        if bn_xy > td and bn_xy > 1e-9:
            er = (bn_xy - td) / bn_xy
            tilt_r = np.array([float(bn[0]) * er * 160.0, float(bn[1]) * er * 160.0], dtype=np.float64)
        else:
            tilt_r = np.zeros(2, dtype=np.float64)
        dq_r = np.array([cdq4 * 0.3], dtype=np.float64)
        scale_r = np.array([(cs - s_board_init) * (35.0 if has_depth else 15.0)], dtype=np.float64)
        return np.concatenate([px_r, d_r, np.asarray(t_res, dtype=np.float64), tilt_r, dq_r, scale_r]), n_px, n_d

    def _cost_w(r: np.ndarray, n_px: int, n_d: int) -> tuple[float, np.ndarray]:
        rp = r[:n_px].reshape(-1, 2)
        nm = np.linalg.norm(rp, axis=1)
        wp = np.where(nm <= 2.0, 1.0, 2.0 / np.maximum(nm, 1e-9))
        parts = [np.repeat(wp, 2)]
        if n_d > 0:
            rd = np.abs(r[n_px : n_px + n_d])
            parts.append(np.where(rd <= 3.0, 1.0, 3.0 / np.maximum(rd, 1e-9)))
        n_tail = int(r.size - n_px - n_d)
        if n_tail > 0:
            parts.append(np.ones(n_tail, dtype=np.float64))
        w = np.concatenate(parts)
        return float(0.5 * np.sum(w * r * r)), w

    r0, n_px, n_d = _residuals(t_wc, t_bb, s_b, dq4)
    if n_px < 24 or not np.all(np.isfinite(r0)):
        return {"ok": False, "reason": "invalid_initial_residuals"}

    cost, w = _cost_w(r0, n_px, n_d)
    lam = 1e-2
    eps = np.array(
        [1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3, 1e-4, 2e-3],
        dtype=np.float64,
    )
    for _ in range(max_iters):
        J = np.empty((r0.size, 14), dtype=np.float64)
        for j in range(14):
            dp = np.zeros(14, dtype=np.float64)
            dp[j] = eps[j]
            rp, _, _ = _residuals(*_apply(t_wc, t_bb, s_b, dq4, dp))
            J[:, j] = (rp - r0) / eps[j]
        if not np.all(np.isfinite(J)):
            break
        Jw = J * w[:, None]
        H = Jw.T @ J
        g = Jw.T @ r0
        diag_h = np.maximum(np.diag(H), 1e-6)
        accepted = False
        done_converged = False
        for _ in range(8):
            try:
                dx = -np.linalg.solve(H + lam * np.diag(diag_h), g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.all(np.isfinite(dx)):
                lam *= 10.0
                continue
            cand = _apply(t_wc, t_bb, s_b, dq4, dx)
            rc, _, _ = _residuals(*cand)
            if not np.all(np.isfinite(rc)):
                lam *= 10.0
                continue
            cc, cw = _cost_w(rc, n_px, n_d)
            if cc < cost:
                imp = cost - cc
                t_wc, t_bb, s_b, dq4 = cand
                r0, cost, w = rc, cc, cw
                lam = max(1e-7, lam * 0.35)
                accepted = True
                if imp < 1e-6 or float(np.linalg.norm(dx)) < 1e-6:
                    done_converged = True
                break
            lam = min(1e6, lam * 5.0)
        if not accepted or done_converged:
            break

    inv_wc = _se3_inv(t_wc)
    all_errs: list[float] = []
    depth_diffs: list[float] = []
    for q0, obj, obs, dz in zip(q0_list, obj_list, obs_list, dz_list):
        q = [float(q0[0]), float(q0[1]), float(q0[2]), float(q0[3]) + dq4, float(q0[4])]
        w_m = np.asarray(fk_wrist_tf_deg(q), dtype=np.float64).reshape(4, 4)
        w_m[:3, 3] *= 1000.0
        t_cb = inv_wc @ _se3_inv(w_m) @ t_bb
        p_cam = ((obj * s_b) @ t_cb[:3, :3].T) + t_cb[:3, 3]
        all_errs.extend(np.linalg.norm(_project_points_pinhole_dist(p_cam, K, dist) - obs, axis=1).tolist())
        if has_depth and isinstance(dz, np.ndarray) and dz.shape[0] == p_cam.shape[0]:
            vd = dz > 0.0
            if np.any(vd):
                depth_diffs.extend((p_cam[vd, 2] - dz[vd]).tolist())

    errs_arr = np.asarray(all_errs, dtype=np.float64)
    reproj_mean = float(np.mean(errs_arr)) if errs_arr.size else 999.0
    reproj_rmse = float(np.sqrt(np.mean(errs_arr * errs_arr))) if errs_arr.size else 999.0
    reproj_p95 = float(np.percentile(errs_arr, 95)) if errs_arr.size else 999.0
    plane, normal = _plane_from_tf(t_bb)
    tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(normal[2])))))
    bc_local = np.array(
        [0.5 * (board_spec.cols - 2) * board_spec.square_mm * s_b, 0.5 * (board_spec.rows - 2) * board_spec.square_mm * s_b, 0.0],
        dtype=np.float64,
    )
    bc_world = (t_bb[:3, :3] @ bc_local) + t_bb[:3, 3]
    raw_depth_bias = float(np.median(depth_diffs)) if depth_diffs else 0.0
    depth_bias = max(-6.0, min(6.0, raw_depth_bias))

    return {
        "ok": True,
        "dq4_deg": round(float(dq4), 2),
        "t_wc": t_wc,
        "t_bb": t_bb,
        "s_board": round(float(s_b), 4),
        "effective_square_mm": round(float(board_spec.square_mm * s_b), 2),
        "cam_in_ee_tf": [[round(float(x), 6) for x in row] for row in t_wc.tolist()],
        "board_in_base_tf": [[round(float(x), 6) for x in row] for row in t_bb.tolist()],
        "board_plane_base": plane,
        "board_center_base_mm": [round(float(x), 2) for x in bc_world.tolist()],
        "board_tilt_deg": round(float(tilt_deg), 2),
        "reproj_mean_px": round(reproj_mean, 3),
        "reproj_rmse_px": round(reproj_rmse, 3),
        "reproj_p95_px": round(reproj_p95, 3),
        "depth_z_bias_mm": round(depth_bias, 2),
    }


def fit_sag_model_from_touches(
    samples: list[dict[str, Any]],
    *,
    physical_table_plane: list[float] | None,
    fallback_phys_z_mm: float | None = None,
) -> dict[str, Any]:
    """由触板点拟合 SO-101 固有重力下垂与倾角补偿模型（支持 2 点径向线性与 3+ 点全平面 [Δa, Δb, Δc]）。

    - 3+ 个不共线点（如近左/近右/远中）：同步消除 X/Y 双向倾角偏置与 Z 零偏，彻底杜绝左右高度倾斜，
      且换桌/倾斜桌面时保留实时 D405 Δdesk 变化；
    - 2 个点（近端+远端，手动录点兼容）：退化为径向线性 Δz(r) = c0 + k*(r - r0)。
    """
    if len(samples) < 2:
        raise ValueError("至少需要 1 个近点和 1 个远点（共 2 点）才能拟合重力下垂曲线")

    xs: list[float] = []
    ys: list[float] = []
    rs: list[float] = []
    dzs: list[float] = []
    dxs: list[float] = []
    dys: list[float] = []
    clean_samples: list[dict[str, Any]] = []

    for s in samples:
        x = float(s["x_mm"])
        y = float(s["y_mm"])
        z_cmd = float(s["z_mm"])
        if physical_table_plane is not None and len(physical_table_plane) == 3:
            z_phys = float(physical_table_plane[0]) * x + float(physical_table_plane[1]) * y + float(physical_table_plane[2])
        elif fallback_phys_z_mm is not None:
            z_phys = float(fallback_phys_z_mm)
        else:
            raise ValueError("缺少物理桌面/标定板参考平面，请先完成 6-DoF 自动标定")
        r = math.hypot(x, y)
        dz = z_cmd - z_phys
        if abs(dz) > 45.0:
            raise ValueError(f"触点高度与标定板平面偏差过大（{dz:+.1f} mm），请确认闭合爪尖确实轻触标定板表面")
        xs.append(x)
        ys.append(y)
        rs.append(r)
        dzs.append(dz)
        if s.get("target_x_mm") is not None and s.get("target_y_mm") is not None:
            dx_i = x - float(s["target_x_mm"])
            dy_i = y - float(s["target_y_mm"])
            if abs(dx_i) <= 35.0 and abs(dy_i) <= 35.0:
                dxs.append(dx_i)
                dys.append(dy_i)
        clean_samples.append(
            {
                "slot": str(s.get("slot") or ""),
                "x_mm": round(x, 2),
                "y_mm": round(y, 2),
                "z_mm": round(z_cmd, 2),
                "radius_mm": round(r, 1),
                "phys_z_mm": round(z_phys, 2),
                "sag_dz_mm": round(dz, 2),
            }
        )

    r_arr = np.asarray(rs, dtype=np.float64)
    dz_arr = np.asarray(dzs, dtype=np.float64)
    r_span = float(np.max(r_arr) - np.min(r_arr))
    if r_span < 35.0:
        raise ValueError(f"近/远两点径向跨度过小（仅 {r_span:.1f} mm，建议 >= 60 mm），请分别轻触标定板近端与远端")

    # 线性拟合径向参数 dz = c0 + k * (r - r0)（用于 UI 展示与 2 点兼容）
    A_r = np.column_stack([np.ones_like(r_arr), r_arr - SAG_REF_RADIUS_MM])
    coef_r, _, _, _ = np.linalg.lstsq(A_r, dz_arr, rcond=None)
    c0 = max(-35.0, min(35.0, float(coef_r[0])))
    k_sag = max(-0.22, min(0.22, float(coef_r[1])))

    # 若有 >= 3 个不共线点（X 与 Y 均有足够跨度），拟合全 3-DoF 平面偏移 Δz(x, y) = da*x + db*y + dc
    plane_offset: list[float] | None = None
    if len(samples) >= 3:
        x_arr = np.asarray(xs, dtype=np.float64)
        y_arr = np.asarray(ys, dtype=np.float64)
        x_span = float(np.max(x_arr) - np.min(x_arr))
        y_span = float(np.max(y_arr) - np.min(y_arr))
        if x_span >= 35.0 and y_span >= 45.0:
            A_xy = np.column_stack([x_arr, y_arr, np.ones_like(x_arr)])
            if float(np.linalg.cond(A_xy)) < 1e5:
                coef_p, _, _, _ = np.linalg.lstsq(A_xy, dz_arr, rcond=None)
                if np.all(np.isfinite(coef_p)):
                    da = max(-0.28, min(0.28, float(coef_p[0])))
                    db = max(-0.28, min(0.28, float(coef_p[1])))
                    dc = max(-65.0, min(65.0, float(coef_p[2])))
                    plane_offset = [round(da, 6), round(db, 6), round(dc, 3)]

    xy_off = [
        round(float(np.mean(dxs)), 2) if dxs else 0.0,
        round(float(np.mean(dys)), 2) if dys else 0.0,
    ]
    near_samples = [item for item in clean_samples if float(item["radius_mm"]) <= 215.0]
    worst_near = max(near_samples, key=lambda item: abs(float(item["sag_dz_mm"]))) if near_samples else None
    posture_warning = ""
    if worst_near is not None and abs(float(worst_near["sag_dz_mm"])) >= 9.5:
        posture_warning = (
            f"近端触板偏差 {float(worst_near['sag_dz_mm']):+.1f} mm，请检查相机支架固定与姿态校准后重跑标定"
        )
    return {
        "calibrated": True,
        "r0_mm": SAG_REF_RADIUS_MM,
        "c0_mm": round(c0, 3),
        "k_sag": round(k_sag, 5),
        "plane_offset": plane_offset,
        "radius_span_mm": round(r_span, 1),
        "xy_offset_mm": xy_off,
        "posture_warning": posture_warning,
        "samples": clean_samples,
    }


def combine_physical_plane_with_sag(
    physical_table_plane: list[float],
    sag_model: dict[str, Any] | None,
    *,
    x_range: tuple[float, float] = (145.0, 305.0),
    y_range: tuple[float, float] = (-110.0, 110.0),
) -> tuple[list[float], float]:
    """将物理桌面平面 z_phys(x, y) 叠加机械臂下垂/倾角模型 Δz_sag(x, y)，输出等效指令平面 [a, b, c] 与参考高度。"""
    a_p, b_p, c_p = float(physical_table_plane[0]), float(physical_table_plane[1]), float(physical_table_plane[2])
    if not isinstance(sag_model, dict) or not sag_model.get("calibrated"):
        surf_z = a_p * 225.0 + c_p
        return [round(a_p, 6), round(b_p, 6), round(c_p, 3)], round(surf_z, 2)

    po = sag_model.get("plane_offset")
    if isinstance(po, list) and len(po) == 3 and all(math.isfinite(float(v)) for v in po):
        eff_plane = [
            round(a_p + float(po[0]), 6),
            round(b_p + float(po[1]), 6),
            round(c_p + float(po[2]), 3),
        ]
        surf_z = float(eff_plane[0] * 225.0 + eff_plane[2])
        return eff_plane, round(surf_z, 2)

    xs = np.linspace(x_range[0], x_range[1], 7)
    ys = np.linspace(y_range[0], y_range[1], 7)
    gx, gy = np.meshgrid(xs, ys)
    x_flat = gx.ravel()
    y_flat = gy.ravel()
    z_phys = a_p * x_flat + b_p * y_flat + c_p
    r_flat = np.hypot(x_flat, y_flat)
    r0 = float(sag_model.get("r0_mm") or SAG_REF_RADIUS_MM)
    c0 = float(sag_model.get("c0_mm") or 0.0)
    k = float(sag_model.get("k_sag") or 0.0)
    z_eff = z_phys + np.clip(c0 + k * (r_flat - r0), -35.0, 40.0)

    A = np.column_stack([x_flat, y_flat, np.ones_like(x_flat)])
    coef, _, _, _ = np.linalg.lstsq(A, z_eff, rcond=None)
    eff_plane = [round(float(coef[0]), 6), round(float(coef[1]), 6), round(float(coef[2]), 3)]
    surf_z = float(eff_plane[0] * 225.0 + eff_plane[2])
    return eff_plane, round(surf_z, 2)


# ==============================================================================
# 去畸变 LUT、动态单应合成与实时 D405 RANSAC 桌面拟合
# ==============================================================================


def get_undistorted_ray_lut(
    camera_matrix: list[list[float]] | np.ndarray,
    dist_coeffs: list[float] | np.ndarray | None,
    width: int,
    height: int,
) -> tuple[np.ndarray, np.ndarray]:
    """构建并缓存整帧像素到归一化相机射线 (x_n, y_n) 的去畸变查找表（有界 LRU 缓存）。"""
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    d = np.asarray(dist_coeffs if dist_coeffs is not None else [0.0] * 5, dtype=np.float64).reshape(-1)
    key = (
        int(width),
        int(height),
        tuple(round(float(x), 4) for x in K.ravel()),
        tuple(round(float(x), 5) for x in d[:5]),
    )
    with _LUT_LOCK:
        hit = _UNDISTORT_LUT_CACHE.get(key)
        if hit is not None:
            _UNDISTORT_LUT_CACHE.move_to_end(key)
            return hit

    us = np.arange(width, dtype=np.float64)
    vs = np.arange(height, dtype=np.float64)
    gu, gv = np.meshgrid(us, vs)
    has_dist = bool(np.any(np.abs(d[:5]) > 1e-7))
    if has_dist:
        try:
            cv2 = _cv2()
            pts = np.stack([gu, gv], axis=-1).reshape(-1, 1, 2).astype(np.float64)
            und = cv2.undistortPoints(pts, K, d[:5]).reshape(height, width, 2)
            xn = und[:, :, 0].copy()
            yn = und[:, :, 1].copy()
        except Exception:
            xn = (gu - float(K[0, 2])) / float(K[0, 0])
            yn = (gv - float(K[1, 2])) / float(K[1, 1])
    else:
        xn = (gu - float(K[0, 2])) / float(K[0, 0])
        yn = (gv - float(K[1, 2])) / float(K[1, 1])

    with _LUT_LOCK:
        _UNDISTORT_LUT_CACHE[key] = (xn, yn)
        _UNDISTORT_LUT_CACHE.move_to_end(key)
        while len(_UNDISTORT_LUT_CACHE) > _MAX_LUT_ENTRIES:
            _UNDISTORT_LUT_CACHE.popitem(last=False)
    return xn, yn


def undistort_pixel_to_ray(
    camera_matrix: list[list[float]] | np.ndarray,
    dist_coeffs: list[float] | np.ndarray | None,
    u_px: float,
    v_px: float,
) -> np.ndarray:
    """将单个图像像素 (u_px, v_px) 去畸变为归一化相机射线向量 [x_n, y_n, 1.0]。"""
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    d = np.asarray(dist_coeffs if dist_coeffs is not None else [0.0] * 5, dtype=np.float64).reshape(-1)
    if np.any(np.abs(d[:5]) > 1e-7):
        try:
            cv2 = _cv2()
            pt = np.array([[[float(u_px), float(v_px)]]], dtype=np.float64)
            und = cv2.undistortPoints(pt, K, d[:5]).reshape(2)
            return np.array([float(und[0]), float(und[1]), 1.0], dtype=np.float64)
        except Exception:
            pass
    xn = (float(u_px) - float(K[0, 2])) / float(K[0, 0])
    yn = (float(v_px) - float(K[1, 2])) / float(K[1, 1])
    return np.array([xn, yn, 1.0], dtype=np.float64)


def synthesize_homography_from_6dof(
    camera_matrix: list[list[float]] | np.ndarray,
    dist_coeffs: list[float] | np.ndarray | None,
    t_base_cam_mm: np.ndarray,
    physical_table_plane: list[float],
    image_size: tuple[int, int],
    *,
    xy_offset_mm: tuple[float, float] = (0.0, 0.0),
) -> tuple[list[list[float]], dict[str, Any] | None]:
    """由 6-DoF 相机位姿 T_base_cam + 物理桌面平面实时合成 3x3 平面单应与去畸变残差场。

    使下游所有既有 pixel_to_robot_xy / norm_pixel_to_robot_xyz 调用无缝复用且自动消除径向畸变。
    """
    img_w, img_h = float(image_size[0]), float(image_size[1])
    r_c2b = np.asarray(t_base_cam_mm[:3, :3], dtype=np.float64)
    c_base = np.asarray(t_base_cam_mm[:3, 3], dtype=np.float64)
    a_p, b_p, c_p = float(physical_table_plane[0]), float(physical_table_plane[1]), float(physical_table_plane[2])
    ox, oy = float(xy_offset_mm[0]), float(xy_offset_mm[1])

    us = np.linspace(img_w * 0.08, img_w * 0.92, 7)
    vs = np.linspace(img_h * 0.08, img_h * 0.92, 5)
    uv_pts: list[list[float]] = []
    xy_pts: list[list[float]] = []

    num_base = a_p * float(c_base[0]) + b_p * float(c_base[1]) + c_p - float(c_base[2])
    for v_px in vs:
        for u_px in us:
            ray_c = undistort_pixel_to_ray(camera_matrix, dist_coeffs, float(u_px), float(v_px))
            ray_b = r_c2b @ ray_c
            denom = float(ray_b[2]) - a_p * float(ray_b[0]) - b_p * float(ray_b[1])
            if abs(denom) < 1e-6:
                continue
            t = num_base / denom
            if t < 50.0 or t > 1100.0:
                continue
            p_hit = c_base + t * ray_b
            uv_pts.append([float(u_px), float(v_px)])
            xy_pts.append([float(p_hit[0]) + ox, float(p_hit[1]) + oy])

    if len(uv_pts) < 6:
        raise ValueError("当前扫描位视角与桌面平面交点不足，无法合成实时单应矩阵")

    h_mat = compute_homography(uv_pts, xy_pts)
    res_field = fit_residual_field(h_mat, uv_pts, xy_pts, max_correction_mm=10.0)
    return [[float(v) for v in row] for row in h_mat.tolist()], res_field


def project_pixel_at_ticks(
    calib: dict[str, Any],
    u_px: float,
    v_px: float,
    ticks: dict[int, int],
) -> tuple[float, float, float]:
    """在 6-DoF 标定下，直接按当前实时机械臂位姿 ticks 将图像像素 (u, v) 射线交于物理桌面平面，输出 (x_mm, y_mm, z_eff_mm)。"""
    if not is_6dof_calib(calib):
        raise ValueError("当前不是 6-DoF 手眼标定")
    from so101.kinematics.fk import fk_wrist_tf_ticks

    phys_plane = calib.get("physical_table_plane") or calib.get("board_plane_base")
    if not isinstance(phys_plane, list) or len(phys_plane) != 3:
        raise ValueError("缺少物理桌面平面参数")

    t_b_w = np.asarray(fk_wrist_tf_ticks(ticks), dtype=np.float64).reshape(4, 4)
    t_b_w[:3, 3] *= 1000.0
    t_w_c = np.asarray(calib["cam_in_ee_tf"], dtype=np.float64).reshape(4, 4)
    t_b_c = t_b_w @ t_w_c
    r_c2b = t_b_c[:3, :3]
    c_base = t_b_c[:3, 3]

    a_p, b_p, c_p = float(phys_plane[0]), float(phys_plane[1]), float(phys_plane[2])
    ray_c = undistort_pixel_to_ray(calib["camera_matrix"], calib.get("dist_coeffs"), float(u_px), float(v_px))
    ray_b = r_c2b @ ray_c
    denom = float(ray_b[2]) - a_p * float(ray_b[0]) - b_p * float(ray_b[1])
    if abs(denom) < 1e-5:
        raise ValueError("当前视角射线与桌面近乎平行，请回到高俯拍扫描位后再选点")
    num = a_p * float(c_base[0]) + b_p * float(c_base[1]) + c_p - float(c_base[2])
    t = num / denom
    if t < 60.0 or t > 1100.0:
        raise ValueError("所选像素未落在相机前方有效桌面范围内，请回到扫描位后再选点")

    p_hit = c_base + t * ray_b
    sag = calib.get("sag_model") if isinstance(calib.get("sag_model"), dict) else None
    xy_off = sag.get("xy_offset_mm") if isinstance(sag, dict) and isinstance(sag.get("xy_offset_mm"), list) else [0.0, 0.0]
    x_mm = float(p_hit[0]) + float(xy_off[0])
    y_mm = float(p_hit[1]) + float(xy_off[1])
    eff_plane = calib.get("table_plane")
    if isinstance(eff_plane, list) and len(eff_plane) == 3:
        z_eff = float(eff_plane[0]) * x_mm + float(eff_plane[1]) * y_mm + float(eff_plane[2])
    else:
        z_eff = float(p_hit[2]) + eval_sag_dz_mm(sag, x_mm, y_mm)
    return x_mm, y_mm, z_eff


def fit_live_table_plane_ransac(
    depth_u16: np.ndarray,
    depth_scale_mm: float,
    camera_matrix: list[list[float]] | np.ndarray,
    dist_coeffs: list[float] | np.ndarray | None,
    t_base_cam_mm: np.ndarray,
    *,
    calib_image_size: tuple[int, int] | None = None,
    depth_z_bias_mm: float = 0.0,
    curr_ticks: dict[int, int] | None = None,
    prev_physical_plane: list[float] | None = None,
    stride: int = 4,
    inlier_thresh_mm: float = 4.5,
    max_tilt_deg: float = 16.0,
    min_inliers: int = 260,
) -> dict[str, Any]:
    """从扫描位 D405 深度帧实时 RANSAC 拟合当前真实物理桌面平面（含 4 重防呆护栏，典型耗时 < 15ms）。"""
    if depth_u16 is None or depth_u16.size == 0:
        return {"ok": False, "reason": "empty_depth"}

    dh, dw = int(depth_u16.shape[0]), int(depth_u16.shape[1])
    img_w = int(calib_image_size[0]) if calib_image_size else dw
    img_h = int(calib_image_size[1]) if calib_image_size else dh

    xn_lut, yn_lut = get_undistorted_ray_lut(camera_matrix, dist_coeffs, img_w, img_h)
    sub = depth_u16[::stride, ::stride].astype(np.float64) * float(depth_scale_mm) + float(depth_z_bias_mm)
    valid = (sub >= 75.0) & (sub <= 650.0)
    if int(np.count_nonzero(valid)) < min_inliers:
        return {"ok": False, "reason": "too_few_depth_pixels", "valid_count": int(np.count_nonzero(valid))}

    vs, us = np.nonzero(valid)
    u_cal = np.clip((us * stride * (float(img_w) / float(dw))).astype(np.int32), 0, img_w - 1)
    v_cal = np.clip((vs * stride * (float(img_h) / float(dh))).astype(np.int32), 0, img_h - 1)
    z_c = sub[valid]
    x_c = xn_lut[v_cal, u_cal] * z_c
    y_c = yn_lut[v_cal, u_cal] * z_c
    p_cam = np.column_stack([x_c, y_c, z_c])

    r_c2b = np.asarray(t_base_cam_mm[:3, :3], dtype=np.float64)
    c_base = np.asarray(t_base_cam_mm[:3, 3], dtype=np.float64)
    xyz = (p_cam @ r_c2b.T) + c_base

    # 过滤工作区外与机械臂本体点云
    ws_mask = (
        (xyz[:, 0] >= 55.0)
        & (xyz[:, 0] <= 440.0)
        & (xyz[:, 1] >= -290.0)
        & (xyz[:, 1] <= 290.0)
        & (xyz[:, 2] >= -210.0)
        & (xyz[:, 2] <= 90.0)
    )
    if curr_ticks is not None:
        try:
            from so101.domain.rgbd_perception import filter_robot_self_points

            ws_mask &= filter_robot_self_points(xyz, curr_ticks, is_hover=False)
        except Exception:
            pass

    pts = xyz[ws_mask]
    n_pts = int(pts.shape[0])
    if n_pts < min_inliers:
        return {"ok": False, "reason": "too_few_workspace_points", "workspace_points": n_pts}

    # 确定性 RNG 防止同样输入抖动
    rng = np.random.default_rng(20250101)
    max_slope = math.tan(math.radians(max_tilt_deg))
    best_score = -1.0
    best_inliers: np.ndarray | None = None

    # 优先从较低 70% 高度带中采样三点（避开高大桌面物体顶面劫持 RANSAC）
    z_q75 = float(np.percentile(pts[:, 2], 75))
    low_idx = np.nonzero(pts[:, 2] <= z_q75 + 12.0)[0]
    pool = low_idx if low_idx.size >= 60 else np.arange(n_pts)

    for _ in range(90):
        tri = pts[rng.choice(pool, size=3, replace=False)]
        v1 = tri[1] - tri[0]
        v2 = tri[2] - tri[0]
        n_vec = np.cross(v1, v2)
        n_norm = float(np.linalg.norm(n_vec))
        if n_norm < 1e-6:
            continue
        n_vec /= n_norm
        if n_vec[2] < 0.0:
            n_vec = -n_vec
        if n_vec[2] < math.cos(math.radians(max_tilt_deg + 2.0)):
            continue
        # 计算各点沿垂直 Z 方向相对该平面的有符号高度差
        a = -float(n_vec[0]) / float(n_vec[2])
        b = -float(n_vec[1]) / float(n_vec[2])
        if math.hypot(a, b) > max_slope * 1.15:
            continue
        c = float(np.dot(n_vec, tri[0])) / float(n_vec[2])
        dz = pts[:, 2] - (a * pts[:, 0] + b * pts[:, 1] + c)
        inliers = np.abs(dz) <= inlier_thresh_mm
        cnt = int(np.count_nonzero(inliers))
        if cnt < min_inliers:
            continue
        # 物理桌面下方不应有大量点云：若 > 12% 点低于该平面 9mm 以上，说明抽中了箱子/书本顶面而非桌面
        below_ratio = float(np.count_nonzero(dz < -9.0)) / float(n_pts)
        if below_ratio > 0.12:
            continue
        # 倾向内点多且更接近底面的平面
        score = float(cnt) - 180.0 * below_ratio
        if score > best_score:
            best_score = score
            best_inliers = inliers

    if best_inliers is None:
        return {"ok": False, "reason": "ransac_no_valid_plane", "workspace_points": n_pts}

    # 用内点做精确最小二乘平差
    in_pts = pts[best_inliers]
    A = np.column_stack([in_pts[:, 0], in_pts[:, 1], np.ones(in_pts.shape[0], dtype=np.float64)])
    coef, _, _, _ = np.linalg.lstsq(A, in_pts[:, 2], rcond=None)
    if not np.all(np.isfinite(coef)):
        return {"ok": False, "reason": "plane_fit_nonfinite"}
    a_f, b_f, c_f = float(coef[0]), float(coef[1]), float(coef[2])
    tilt_deg = math.degrees(math.atan(math.hypot(a_f, b_f)))

    # 护栏 1~4 校验
    inlier_cnt = int(in_pts.shape[0])
    inlier_ratio = inlier_cnt / float(n_pts)
    res_z = in_pts[:, 2] - (a_f * in_pts[:, 0] + b_f * in_pts[:, 1] + c_f)
    mad_mm = float(np.median(np.abs(res_z)))

    if inlier_ratio < 0.22:
        return {"ok": False, "reason": "low_inlier_ratio", "inlier_ratio": round(inlier_ratio, 3)}
    if tilt_deg > max_tilt_deg:
        return {"ok": False, "reason": "excessive_tilt", "tilt_deg": round(tilt_deg, 2)}
    if mad_mm > 3.2:
        return {"ok": False, "reason": "high_plane_residual", "mad_mm": round(mad_mm, 2)}

    z_center = a_f * 225.0 + c_f
    if prev_physical_plane is not None and len(prev_physical_plane) == 3:
        prev_z_center = float(prev_physical_plane[0]) * 225.0 + float(prev_physical_plane[2])
        if abs(z_center - prev_z_center) > 95.0:
            return {
                "ok": False,
                "reason": "excessive_height_jump",
                "jump_mm": round(z_center - prev_z_center, 1),
            }

    return {
        "ok": True,
        "physical_table_plane": [round(a_f, 6), round(b_f, 6), round(c_f, 3)],
        "physical_z_center_mm": round(z_center, 2),
        "tilt_deg": round(tilt_deg, 2),
        "inlier_count": inlier_cnt,
        "inlier_ratio": round(inlier_ratio, 3),
        "mad_mm": round(mad_mm, 2),
    }


# ==============================================================================
# 相机被碰偏移自检（固定爪底边模板 Watchdog，< 5ms）
# ==============================================================================


def capture_jaw_watchdog_template(
    jpeg_bytes: bytes,
    *,
    roi_y_frac: tuple[float, float] = (0.72, 0.98),
    roi_x_frac: tuple[float, float] = (0.18, 0.82),
    template_size: tuple[int, int] = (96, 36),
) -> dict[str, Any] | None:
    """在标定完成后的扫描位截取底部固定爪边缘模板（约 3KB），用于后续运行期检测摄像头是否被碰歪。"""
    try:
        cv2 = _cv2()
        bgr = decode_jpeg_bgr(jpeg_bytes)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        h, w = int(gray.shape[0]), int(gray.shape[1])
        y0, y1 = int(h * roi_y_frac[0]), int(h * roi_y_frac[1])
        x0, x1 = int(w * roi_x_frac[0]), int(w * roi_x_frac[1])
        roi = gray[y0:y1, x0:x1]
        if roi.size < 200:
            return None
        # Sobel 梯度幅值对桌面光照/背景色变化完全不敏感，仅锚定固定爪与支架硬轮廓
        gx = cv2.Sobel(roi, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(roi, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(gx, gy)
        mag_u8 = np.clip(mag * (255.0 / max(1.0, float(np.percentile(mag, 98)))), 0, 255).astype(np.uint8)
        small = cv2.resize(mag_u8, template_size, interpolation=cv2.INTER_AREA)
        ok_enc, png = cv2.imencode(".png", small)
        if not ok_enc:
            return None
        return {
            "kind": "jaw_edge_ncc_v1",
            "image_width": w,
            "image_height": h,
            "roi_x_frac": [roi_x_frac[0], roi_x_frac[1]],
            "roi_y_frac": [roi_y_frac[0], roi_y_frac[1]],
            "template_w": int(template_size[0]),
            "template_h": int(template_size[1]),
            "png_b64": base64.b64encode(png.tobytes()).decode("ascii"),
        }
    except Exception:
        return None


def check_jaw_watchdog_drift(
    jpeg_bytes: bytes,
    watchdog: dict[str, Any] | None,
    *,
    min_corr: float = 0.52,
    alert_shift_px: float = 7.5,
) -> dict[str, Any]:
    """对比当前扫描位底边固定爪轮廓与标定基准模板的像素位移（< 5ms），检测相机支架是否被碰偏移。"""
    if not isinstance(watchdog, dict) or watchdog.get("kind") != "jaw_edge_ncc_v1" or not watchdog.get("png_b64"):
        return {"checked": False, "drifted": False}
    try:
        cv2 = _cv2()
        tpl_bytes = base64.b64decode(str(watchdog["png_b64"]))
        tpl_arr = np.frombuffer(tpl_bytes, dtype=np.uint8)
        tpl = cv2.imdecode(tpl_arr, cv2.IMREAD_GRAYSCALE)
        if tpl is None:
            return {"checked": False, "drifted": False}

        bgr = decode_jpeg_bgr(jpeg_bytes)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        h, w = int(gray.shape[0]), int(gray.shape[1])

        rx = watchdog.get("roi_x_frac") or [0.18, 0.82]
        ry = watchdog.get("roi_y_frac") or [0.72, 0.98]
        # 搜索窗口向四周各扩 12% 画面，支持检测最大约 ±70px 偏移
        pad_x = 0.10
        pad_y = 0.08
        sx0 = max(0, int(w * (float(rx[0]) - pad_x)))
        sx1 = min(w, int(w * (float(rx[1]) + pad_x)))
        sy0 = max(0, int(h * (float(ry[0]) - pad_y)))
        sy1 = min(h, int(h * (float(ry[1]) + pad_y)))
        search_roi = gray[sy0:sy1, sx0:sx1]
        if search_roi.size < 400:
            return {"checked": False, "drifted": False}

        gx = cv2.Sobel(search_roi, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(search_roi, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(gx, gy)
        mag_u8 = np.clip(mag * (255.0 / max(1.0, float(np.percentile(mag, 98)))), 0, 255).astype(np.uint8)

        tw = int(watchdog.get("template_w") or tpl.shape[1])
        th = int(watchdog.get("template_h") or tpl.shape[0])
        base_roi_w = max(1.0, float(w) * (float(rx[1]) - float(rx[0])))
        base_roi_h = max(1.0, float(h) * (float(ry[1]) - float(ry[0])))
        scale_x = float(tw) / base_roi_w
        scale_y = float(th) / base_roi_h
        sw = max(tw + 2, int(round((sx1 - sx0) * scale_x)))
        sh = max(th + 2, int(round((sy1 - sy0) * scale_y)))
        search_small = cv2.resize(mag_u8, (sw, sh), interpolation=cv2.INTER_AREA)

        res = cv2.matchTemplate(search_small, tpl, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)
        corr = float(max_val)
        if corr < min_corr:
            return {"checked": False, "drifted": False, "corr": round(corr, 3)}

        expected_x = (int(w * float(rx[0])) - sx0) * scale_x
        expected_y = (int(h * float(ry[0])) - sy0) * scale_y
        du_px = (float(max_loc[0]) - expected_x) / max(1e-6, scale_x)
        dv_px = (float(max_loc[1]) - expected_y) / max(1e-6, scale_y)
        # 换算到 640x480 基准尺度便于统一门禁
        shift_px = math.hypot(du_px * (640.0 / max(1.0, float(w))), dv_px * (480.0 / max(1.0, float(h))))
        drifted = shift_px >= float(alert_shift_px)
        warning = (
            f"检测到腕部相机画面相对标定基准偏移约 {shift_px:.1f} px（Δu={du_px:+.1f}, Δv={dv_px:+.1f}），"
            "疑似支架受碰松动，建议前往「标定」页重新运行 18 秒一键自动标定"
            if drifted
            else ""
        )
        return {
            "checked": True,
            "drifted": drifted,
            "corr": round(corr, 3),
            "du_px": round(du_px, 1),
            "dv_px": round(dv_px, 1),
            "shift_px": round(shift_px, 1),
            "warning": warning,
        }
    except Exception:
        return {"checked": False, "drifted": False}


# ==============================================================================
# 6-DoF 标定运行态工具函数与自动采集位姿生成
# ==============================================================================


def is_6dof_calib(calib: dict[str, Any] | None) -> bool:
    """判断给定手眼标定字典是否为新版 6-DoF 标定（含 K 与 T_wrist_cam）。"""
    if not isinstance(calib, dict) or not calib.get("calibrated"):
        return False
    return (
        calib.get("version") == "v2_6dof"
        and isinstance(calib.get("camera_matrix"), list)
        and isinstance(calib.get("cam_in_ee_tf"), list)
    )


def refresh_6dof_calib_for_pose(
    calib: dict[str, Any],
    *,
    scan_ticks: dict[int, int],
    physical_table_plane: list[float] | None = None,
) -> dict[str, Any]:
    """在 6-DoF 标定下，结合给定扫描位与物理桌面平面实时更新等效 table_plane、surface_z_mm 与 homography。"""
    if not is_6dof_calib(calib):
        return calib
    from so101.kinematics.fk import fk_wrist_tf_ticks

    phys_plane = physical_table_plane or calib.get("physical_table_plane") or calib.get("board_plane_base")
    if not isinstance(phys_plane, list) or len(phys_plane) != 3:
        return calib

    t_b_w = np.asarray(fk_wrist_tf_ticks(scan_ticks), dtype=np.float64).reshape(4, 4)
    t_b_w[:3, 3] *= 1000.0
    t_w_c = np.asarray(calib["cam_in_ee_tf"], dtype=np.float64).reshape(4, 4)
    t_b_c = t_b_w @ t_w_c

    sag = calib.get("sag_model") if isinstance(calib.get("sag_model"), dict) else None
    xy_off = sag.get("xy_offset_mm") if isinstance(sag, dict) and isinstance(sag.get("xy_offset_mm"), list) else [0.0, 0.0]
    img_w = int(calib.get("image_width") or 640)
    img_h = int(calib.get("image_height") or 480)

    h_mat, res_field = synthesize_homography_from_6dof(
        calib["camera_matrix"],
        calib.get("dist_coeffs"),
        t_b_c,
        phys_plane,
        (img_w, img_h),
        xy_offset_mm=(float(xy_off[0]), float(xy_off[1])),
    )
    eff_plane, surf_z = combine_physical_plane_with_sag(phys_plane, sag)

    out = dict(calib)
    out["physical_table_plane"] = [float(v) for v in phys_plane]
    out["table_plane"] = eff_plane
    out["surface_z_mm"] = surf_z
    out["homography"] = h_mat
    out["residual_field"] = res_field
    out["scan_ticks"] = {str(k): int(v) for k, v in scan_ticks.items()}
    return out


def generate_charuco_capture_poses(
    seed_ticks: dict[int, int],
    *,
    gripper_tick: int | None = None,
) -> list[dict[str, Any]]:
    """生成 12~14 个位于 SO-101 舒适俯拍工作区内、充分激励旋转+平移的 ChArUco 自动采集位姿。

    所有位姿经 IK 与球面可达性实时过滤，并按蛇形顺序排列以减小运动行程与舵机回差。
    """
    from so101 import kinematics

    g_tick = int(gripper_tick if gripper_tick is not None else seed_ticks.get(6, kinematics.gripper_close_tick()))
    # (label, x_mm, y_mm, z_mm, pitch_deg, roll_deg)
    # 按底座 J1 单向扫描顺序排列（左 +Y -> 中 0 -> 右 -Y），覆盖 68°~88° 俯仰跨度并确保 14 视角全部完整入画
    candidates: list[tuple[str, float, float, float, float, float]] = [
        ("左侧高斜俯", 190.0, 44.0, 170.0, 68.0, -24.0),
        ("左侧中俯翻腕", 214.0, 42.0, 150.0, 74.0, 36.0),
        ("左侧陡俯", 232.0, 38.0, 136.0, 84.0, -34.0),
        ("左侧低位", 206.0, 36.0, 122.0, 88.0, -24.0),
        ("左近斜俯", 180.0, 20.0, 158.0, 70.0, -16.0),
        ("中位高斜俯", 188.0, 0.0, 172.0, 70.0, 0.0),
        ("中位正俯拍", 218.0, 0.0, 152.0, 76.0, 0.0),
        ("中位低垂俯", 212.0, 0.0, 120.0, 88.0, 18.0),
        ("中远陡俯", 236.0, 0.0, 138.0, 86.0, 0.0),
        ("右近斜俯", 180.0, -20.0, 158.0, 70.0, 16.0),
        ("右侧低位", 206.0, -36.0, 122.0, 88.0, 24.0),
        ("右侧陡俯", 232.0, -38.0, 136.0, 84.0, 34.0),
        ("右侧中俯翻腕", 214.0, -42.0, 150.0, 74.0, -36.0),
        ("右侧高斜俯", 190.0, -44.0, 170.0, 68.0, 24.0),
    ]

    valid_poses: list[dict[str, Any]] = []
    cur_seed = dict(seed_ticks)
    for label, x, y, z, pitch, roll in candidates:
        ok_r, _ = kinematics.check_spherical_reach(x, y, z)
        if not ok_r:
            continue
        sol, ik_err, _ = kinematics.solve_ik_flexible_pitch(
            x,
            y,
            z,
            preferred_pitch_deg=pitch,
            roll_deg=roll,
            seed_ticks=cur_seed,
        )
        if sol is None or ik_err > 6.0:
            continue
        sol[5] = kinematics.joint_deg_to_tick(5, roll)
        sol[6] = g_tick
        valid_poses.append(
            {
                "label": label,
                "target": {"x_mm": x, "y_mm": y, "z_mm": z, "pitch_deg": pitch, "roll_deg": roll},
                "ticks": sol,
            }
        )
        cur_seed = sol

    return valid_poses
