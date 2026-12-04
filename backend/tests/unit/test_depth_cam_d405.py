"""测试 Intel RealSense D405 USB 3.0 共用传感器深度预协商与 EIO 自愈逻辑。"""
from __future__ import annotations

import errno

from so101.hardware import depth_cam


def test_select_depth_mode_aligns_with_preferred_rgb_fps() -> None:
    orig_probe = depth_cam._probe_v4l2_modes
    try:
        depth_cam._probe_v4l2_modes = lambda _dev: {"Z16": {(640, 480): [90, 60, 30, 15, 5]}}
        assert depth_cam._select_depth_mode("/dev/video0", 640, 480, 5000, preferred_fps=30) == (640, 480, 30)
        assert depth_cam._select_depth_mode("/dev/video0", 640, 480, 5000, preferred_fps=15) == (640, 480, 15)
    finally:
        depth_cam._probe_v4l2_modes = orig_probe


def test_preconfigure_paired_depth_sets_z16_before_rgb_streamon() -> None:
    orig_disc = depth_cam.discover_paired_depth_device
    orig_probe = depth_cam._probe_v4l2_modes
    orig_open = depth_cam.os.open
    orig_close = depth_cam.os.close
    orig_read = depth_cam._read_current_v4l2_mode
    orig_set = depth_cam._set_v4l2_z16_mode
    set_calls: list[tuple[int, int, int]] = []
    try:
        depth_cam.discover_paired_depth_device = lambda _rgb: {
            "depth_device": "/dev/video0",
            "rgb_device": "/dev/video4",
            "usb_speed_mbps": 5000,
            "depth_scale_mm": 0.1,
        }
        depth_cam._probe_v4l2_modes = lambda _dev: {"Z16": {(640, 480): [90, 60, 30, 15, 5]}}
        depth_cam.os.open = lambda _p, _f: 99  # type: ignore[assignment]
        depth_cam.os.close = lambda _fd: None  # type: ignore[assignment]
        depth_cam._read_current_v4l2_mode = lambda _fd: (256, 144, depth_cam._V4L2_PIX_FMT_Z16, 90)
        depth_cam._set_v4l2_z16_mode = lambda _fd, w, h, fps: (set_calls.append((w, h, fps)) or (w, h))

        assert depth_cam.preconfigure_paired_depth("/dev/video4", 640, 480, 30) is True
        assert set_calls == [(640, 480, 30)]

        # 已匹配内核缓存格式时直接跳过 S_FMT
        set_calls.clear()
        depth_cam._read_current_v4l2_mode = lambda _fd: (640, 480, depth_cam._V4L2_PIX_FMT_Z16, 30)
        assert depth_cam.preconfigure_paired_depth("/dev/video4", 640, 480, 30) is True
        assert set_calls == []
    finally:
        depth_cam.discover_paired_depth_device = orig_disc
        depth_cam._probe_v4l2_modes = orig_probe
        depth_cam.os.open = orig_open
        depth_cam.os.close = orig_close
        depth_cam._read_current_v4l2_mode = orig_read
        depth_cam._set_v4l2_z16_mode = orig_set
