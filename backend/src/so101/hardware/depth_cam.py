"""零重型依赖的深度双目相机（Z16）自动配对与按需同步采集层（纯 Linux V4L2 mmap）。

设计要点：
- 通过 Linux sysfs 自动发现与当前 RGB 节点同属一个物理 USB 设备的 Z16 兄弟节点（如 Intel RealSense D405
  的 /dev/video4 YUYV <-> /dev/video0 Z16），普通单目相机零配置自动旁路；
- 采用纯 Python Linux V4L2 mmap 零拷贝采集 Z16，不依赖 pyrealsense2 或 GStreamer Z16 插件，
  且独立于 camera_hub.py 的彩色流运行，不干扰实时 RGB 画面；空闲超过 idle_timeout_s 自动释放 USB 带宽；
- 支持与 RGB 同步 0/90/180/270 旋转；对最近 3 帧有效深度做零值剔除中值融合，抑制立体匹配椒盐噪点。
"""
from __future__ import annotations

import fcntl
import logging
import mmap
import os
import pathlib
import select
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np

from so101.hardware.camera_hub import _probe_v4l2_modes

logger = logging.getLogger(__name__)

# Linux x86_64/arm64 V4L2 ioctl 编号与结构体偏移（64-bit struct alignment）
_VIDIOC_ENUM_FMT = 0xC0405602
_VIDIOC_S_FMT = 0xC0D05605
_VIDIOC_REQBUFS = 0xC0145608
_VIDIOC_QUERYBUF = 0xC0585609
_VIDIOC_QBUF = 0xC058560F
_VIDIOC_DQBUF = 0xC0585611
_VIDIOC_STREAMON = 0x40045612
_VIDIOC_STREAMOFF = 0x40045613
_VIDIOC_S_PARM = 0xC0CC5616

_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
_V4L2_MEMORY_MMAP = 1
_V4L2_FIELD_ANY = 0
_V4L2_PIX_FMT_Z16 = int.from_bytes(b"Z16 ", "little")

# 已知 Z16 深度相机的硬件深度尺度（mm/count）；未命中时默认 1.0，并在扫描位结合桌面距离自动复核
_KNOWN_DEPTH_SCALE_MM: dict[tuple[str, str], float] = {
    ("8086", "0b5b"): 0.1,  # Intel RealSense D405 (0.1 mm / count)
}


def _enum_fourccs(dev_path: str) -> list[str]:
    out: list[str] = []
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return out
    try:
        idx = 0
        while idx < 16:
            buf = bytearray(64)
            struct.pack_into("<II", buf, 0, idx, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                fcntl.ioctl(fd, _VIDIOC_ENUM_FMT, buf)
            except OSError:
                break
            fcc = bytes(buf[44:48]).decode("ascii", "ignore").strip()
            if fcc:
                out.append(fcc)
            idx += 1
    finally:
        os.close(fd)
    return out


def _find_usb_device_root(video_dev: str) -> pathlib.Path | None:
    """给定 /dev/videoN（或符号链接），返回其在 sysfs 中含 idVendor/idProduct 的物理 USB 设备根目录。"""
    try:
        real = pathlib.Path(video_dev).resolve()
        if not real.name.startswith("video"):
            return None
        cur = (pathlib.Path("/sys/class/video4linux") / real.name / "device").resolve()
        for _ in range(6):
            if (cur / "idVendor").exists() and (cur / "idProduct").exists():
                return cur
            if cur.parent == cur:
                break
            cur = cur.parent
    except Exception:
        return None
    return None


def _read_sysfs_text(p: pathlib.Path, default: str = "") -> str:
    try:
        return p.read_text(encoding="utf-8", errors="ignore").strip()
    except Exception:
        return default


_discovery_lock = threading.Lock()
_discovery_cache: dict[str, tuple[float, dict[str, Any] | None]] = {}
_DISCOVERY_TTL_S = 5.0


def discover_paired_depth_device(rgb_device: str | None) -> dict[str, Any] | None:
    """自动查找与指定 RGB 设备同属一台物理 USB 相机的 Z16 深度节点；无深度能力返回 None。"""
    if not rgb_device:
        return None
    now = time.monotonic()
    with _discovery_lock:
        hit = _discovery_cache.get(rgb_device)
        if hit is not None and now - hit[0] <= _DISCOVERY_TTL_S:
            return dict(hit[1]) if hit[1] is not None else None

    result: dict[str, Any] | None = None
    try:
        rgb_real = str(pathlib.Path(rgb_device).resolve())
        usb_root = _find_usb_device_root(rgb_real)
        if usb_root is not None:
            vid = _read_sysfs_text(usb_root / "idVendor").lower()
            pid = _read_sysfs_text(usb_root / "idProduct").lower()
            product = _read_sysfs_text(usb_root / "product")
            speed_raw = _read_sysfs_text(usb_root / "speed", "480")
            try:
                usb_speed_mbps = int(float(speed_raw))
            except Exception:
                usb_speed_mbps = 480

            v4l_dir = pathlib.Path("/sys/class/video4linux")
            if v4l_dir.exists():
                for entry in sorted(v4l_dir.iterdir(), key=lambda x: x.name):
                    if not entry.name.startswith("video"):
                        continue
                    cand = f"/dev/{entry.name}"
                    if cand == rgb_real:
                        continue
                    if _find_usb_device_root(cand) != usb_root:
                        continue
                    fmts = _enum_fourccs(cand)
                    if any(f.upper() == "Z16" for f in fmts):
                        scale_mm = _KNOWN_DEPTH_SCALE_MM.get((vid, pid), 1.0)
                        result = {
                            "depth_device": cand,
                            "rgb_device": rgb_real,
                            "vendor_id": vid,
                            "product_id": pid,
                            "product": product or f"{vid}:{pid}",
                            "usb_speed_mbps": usb_speed_mbps,
                            "depth_scale_mm": scale_mm,
                        }
                        break
    except Exception as exc:
        logger.debug("探测配对深度设备失败 (%s): %s", rgb_device, exc)
        result = None

    with _discovery_lock:
        _discovery_cache[rgb_device] = (now, dict(result) if result is not None else None)
    return result


def rotate_depth_array(arr: np.ndarray, rotate_deg: int) -> np.ndarray:
    """将 2D 深度数组按与 RGB 一致的方向顺时针旋转 0/90/180/270 度。"""
    rot = int(rotate_deg) % 360
    if rot == 90:
        return np.ascontiguousarray(np.rot90(arr, k=3))
    if rot == 180:
        return np.ascontiguousarray(np.rot90(arr, k=2))
    if rot == 270:
        return np.ascontiguousarray(np.rot90(arr, k=1))
    return arr


def temporal_median_depth(frames: list[np.ndarray]) -> np.ndarray:
    """对多帧 uint16 深度做忽略零值空洞的逐像素时间域中值融合（纯 NumPy 无分支实现）。"""
    if len(frames) == 1:
        return frames[0].copy()
    if len(frames) == 2:
        a, b = frames[0], frames[1]
        both = (a > 0) & (b > 0)
        out = np.where(a > 0, a, b)
        out = np.where(both, ((a.astype(np.uint32) + b.astype(np.uint32)) // 2).astype(np.uint16), out)
        return out
    a, b, c = frames[-3], frames[-2], frames[-1]
    va, vb, vc = a > 0, b > 0, c > 0
    cnt = va.astype(np.uint8) + vb.astype(np.uint8) + vc.astype(np.uint8)
    s3 = a.astype(np.uint32) + b.astype(np.uint32) + c.astype(np.uint32)
    mn3 = np.minimum(np.minimum(a, b), c).astype(np.uint32)
    mx3 = np.maximum(np.maximum(a, b), c).astype(np.uint32)
    med3 = (s3 - mn3 - mx3).astype(np.uint16)
    avg2 = (s3 // 2).astype(np.uint16)
    one1 = s3.astype(np.uint16)
    out = np.zeros_like(c)
    out = np.where(cnt == 3, med3, out)
    out = np.where(cnt == 2, avg2, out)
    out = np.where(cnt == 1, one1, out)
    return out


@dataclass(frozen=True)
class DepthFrame:
    depth_u16: np.ndarray
    width: int
    height: int
    depth_scale_mm: float
    timestamp: float
    seq: int
    device: str
    rotate: int
    usb_speed_mbps: int

    def depth_mm(self) -> np.ndarray:
        return self.depth_u16.astype(np.float32) * float(self.depth_scale_mm)


def _select_depth_mode(
    device: str,
    want_w: int,
    want_h: int,
    usb_speed_mbps: int,
) -> tuple[int, int, int]:
    """根据设备支持的 Z16 模式与 USB 带宽选择稳定分辨率与帧率。"""
    target_fps = 30 if usb_speed_mbps >= 5000 else 15
    modes = _probe_v4l2_modes(device)
    z16_sizes = modes.get("Z16") or modes.get("Z16 ") or {}
    if not z16_sizes:
        return want_w, want_h, target_fps

    if (want_w, want_h) in z16_sizes:
        fps_list = z16_sizes[(want_w, want_h)]
        le_fps = [f for f in fps_list if f <= target_fps]
        chosen_fps = max(le_fps) if le_fps else min(fps_list)
        return want_w, want_h, chosen_fps

    best_size = min(
        z16_sizes.keys(),
        key=lambda sz: abs(sz[0] * sz[1] - want_w * want_h),
    )
    fps_list = z16_sizes[best_size]
    le_fps = [f for f in fps_list if f <= target_fps]
    chosen_fps = max(le_fps) if le_fps else min(fps_list)
    return best_size[0], best_size[1], chosen_fps


class _DepthWorker:
    """单设备纯 V4L2 mmap Z16 采集线程：空闲自动释放句柄，绝不与 RGB 通道冲突。"""

    def __init__(
        self,
        *,
        depth_device: str,
        width: int,
        height: int,
        rotate: int,
        depth_scale_mm: float,
        usb_speed_mbps: int,
        idle_timeout_s: float = 12.0,
    ) -> None:
        self.depth_device = depth_device
        self.want_width = int(width)
        self.want_height = int(height)
        self.rotate = int(rotate) % 360
        self.depth_scale_mm = float(depth_scale_mm)
        self.usb_speed_mbps = int(usb_speed_mbps)
        self.idle_timeout_s = float(idle_timeout_s)

        self.cap_width = self.want_width
        self.cap_height = self.want_height
        self.cap_fps = 15

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._thread: threading.Thread | None = None
        self._running = False
        self._closed = False
        self._seq = 0
        self._last_ts = 0.0
        self._last_use_ts = time.monotonic()
        self._ring: deque[np.ndarray] = deque(maxlen=3)
        self._last_error: str | None = None

    def matches(self, depth_device: str, width: int, height: int, rotate: int) -> bool:
        return (
            self.depth_device == depth_device
            and self.want_width == int(width)
            and self.want_height == int(height)
            and self.rotate == int(rotate) % 360
        )

    def ensure_started(self) -> None:
        with self._lock:
            self._last_use_ts = time.monotonic()
            if self._closed:
                return
            if self._running and self._thread is not None and self._thread.is_alive():
                return
            self._running = True
            self._last_error = None
            t = threading.Thread(
                target=self._v4l2_loop,
                daemon=True,
                name=f"depth-{pathlib.Path(self.depth_device).name}",
            )
            self._thread = t
            t.start()

    def _v4l2_loop(self) -> None:
        fd: int | None = None
        bufs: list[tuple[mmap.mmap, int]] = []
        streaming = False
        try:
            cap_w, cap_h, cap_fps = _select_depth_mode(
                self.depth_device, self.want_width, self.want_height, self.usb_speed_mbps
            )
            fd = os.open(self.depth_device, os.O_RDWR)

            # 1. 设置 Z16 分辨率与像素格式（x86_64/arm64 v4l2_format 偏移 8）
            fmt = bytearray(208)
            struct.pack_into("<I", fmt, 0, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
            struct.pack_into("<IIII", fmt, 8, cap_w, cap_h, _V4L2_PIX_FMT_Z16, _V4L2_FIELD_ANY)
            fcntl.ioctl(fd, _VIDIOC_S_FMT, fmt)
            act_w, act_h, _, _, _, act_sz = struct.unpack_from("<IIIIII", fmt, 8)
            self.cap_width, self.cap_height, self.cap_fps = int(act_w), int(act_h), int(cap_fps)

            # 2. 尝试设置帧率（部分 UVC Z16 固件不允许运行时改帧率，忽略 EIO 继续）
            try:
                parm = bytearray(204)
                struct.pack_into("<IIIII", parm, 0, _V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, 0, 1, cap_fps)
                fcntl.ioctl(fd, _VIDIOC_S_PARM, parm)
            except OSError:
                pass

            # 3. 申请并映射 4 块内核环形缓冲区
            req = bytearray(struct.pack("<IIII", 4, _V4L2_BUF_TYPE_VIDEO_CAPTURE, _V4L2_MEMORY_MMAP, 0))
            fcntl.ioctl(fd, _VIDIOC_REQBUFS, req)
            buf_cnt = struct.unpack_from("<I", req, 0)[0]
            if buf_cnt < 1:
                raise RuntimeError("V4L2 深度缓冲区分配失败")

            for i in range(buf_cnt):
                qb = bytearray(88)
                struct.pack_into("<II", qb, 0, i, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
                struct.pack_into("<I", qb, 60, _V4L2_MEMORY_MMAP)
                fcntl.ioctl(fd, _VIDIOC_QUERYBUF, qb)
                length = struct.unpack_from("<I", qb, 72)[0]
                offset = struct.unpack_from("<I", qb, 64)[0]
                mm = mmap.mmap(fd, length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=offset)
                bufs.append((mm, length))
                fcntl.ioctl(fd, _VIDIOC_QBUF, qb)

            fcntl.ioctl(fd, _VIDIOC_STREAMON, struct.pack("<I", _V4L2_BUF_TYPE_VIDEO_CAPTURE))
            streaming = True
            logger.info(
                "深度相机 %s 已启动 V4L2 Z16 采集: %dx%d@%dfps rotate=%d scale=%.4fmm usb=%dMbps",
                self.depth_device,
                self.cap_width,
                self.cap_height,
                self.cap_fps,
                self.rotate,
                self.depth_scale_mm,
                self.usb_speed_mbps,
            )

            expected_bytes = self.cap_width * self.cap_height * 2
            while True:
                with self._lock:
                    if self._closed or not self._running:
                        break
                    idle_s = time.monotonic() - self._last_use_ts
                    if idle_s >= self.idle_timeout_s:
                        logger.info("深度相机 %s 空闲 %.1fs，自动释放采集句柄", self.depth_device, idle_s)
                        break

                rlist, _, _ = select.select([fd], [], [], 0.25)
                if not rlist:
                    continue
                dq = bytearray(88)
                struct.pack_into("<I", dq, 4, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
                struct.pack_into("<I", dq, 60, _V4L2_MEMORY_MMAP)
                fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
                idx = struct.unpack_from("<I", dq, 0)[0]
                used = struct.unpack_from("<I", dq, 8)[0]
                raw = bytes(bufs[idx][0][: min(used, expected_bytes)])
                fcntl.ioctl(fd, _VIDIOC_QBUF, dq)

                if len(raw) < expected_bytes:
                    continue
                arr = np.frombuffer(raw, dtype="<u2").reshape((self.cap_height, self.cap_width)).copy()
                arr = rotate_depth_array(arr, self.rotate)
                now = time.monotonic()
                with self._cond:
                    self._ring.append(arr)
                    self._seq += 1
                    self._last_ts = now
                    self._cond.notify_all()
        except Exception as exc:
            logger.warning("深度相机 V4L2 采集异常 (%s): %s", self.depth_device, exc)
            with self._cond:
                self._last_error = str(exc)
                self._cond.notify_all()
        finally:
            if streaming and fd is not None:
                try:
                    fcntl.ioctl(fd, _VIDIOC_STREAMOFF, struct.pack("<I", _V4L2_BUF_TYPE_VIDEO_CAPTURE))
                except OSError:
                    pass
            for mm, _ in bufs:
                try:
                    mm.close()
                except Exception:
                    pass
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
            with self._cond:
                self._running = False
                self._cond.notify_all()

    def capture_fresh(
        self,
        *,
        after_seq: int = 0,
        timeout_s: float = 2.5,
        temporal_frames: int = 3,
    ) -> DepthFrame | None:
        self.ensure_started()
        deadline = time.monotonic() + max(0.3, float(timeout_s))
        want_n = max(1, min(3, int(temporal_frames)))
        with self._cond:
            self._last_use_ts = time.monotonic()
            while True:
                if self._closed:
                    return None
                if self._seq > after_seq and len(self._ring) >= want_n:
                    frames = list(self._ring)[-want_n:]
                    seq_now = self._seq
                    ts_now = self._last_ts
                    break
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    if self._seq > after_seq and len(self._ring) >= 1:
                        frames = list(self._ring)
                        seq_now = self._seq
                        ts_now = self._last_ts
                        break
                    return None
                if not self._running and self._last_error:
                    return None
                self._cond.wait(timeout=min(0.1, rem))

        fused = temporal_median_depth(frames)
        h, w = fused.shape
        return DepthFrame(
            depth_u16=fused,
            width=w,
            height=h,
            depth_scale_mm=self.depth_scale_mm,
            timestamp=ts_now,
            seq=seq_now,
            device=self.depth_device,
            rotate=self.rotate,
            usb_speed_mbps=self.usb_speed_mbps,
        )

    def peek_latest(self, max_age_s: float = 1.0) -> DepthFrame | None:
        with self._lock:
            self._last_use_ts = time.monotonic()
            if self._closed or not self._ring:
                return None
            if time.monotonic() - self._last_ts > float(max_age_s):
                return None
            arr = self._ring[-1].copy()
            seq_now = self._seq
            ts_now = self._last_ts
        h, w = arr.shape
        return DepthFrame(
            depth_u16=arr,
            width=w,
            height=h,
            depth_scale_mm=self.depth_scale_mm,
            timestamp=ts_now,
            seq=seq_now,
            device=self.depth_device,
            rotate=self.rotate,
            usb_speed_mbps=self.usb_speed_mbps,
        )

    def health(self) -> dict[str, Any]:
        with self._lock:
            return {
                "depth_device": self.depth_device,
                "running": self._running,
                "seq": self._seq,
                "resolution": f"{self.cap_width}x{self.cap_height}",
                "fps": self.cap_fps,
                "rotate": self.rotate,
                "depth_scale_mm": self.depth_scale_mm,
                "usb_speed_mbps": self.usb_speed_mbps,
                "last_error": self._last_error,
            }

    def stop(self) -> None:
        with self._cond:
            self._closed = True
            self._running = False
            t = self._thread
            self._cond.notify_all()
        if t is not None and t.is_alive():
            t.join(timeout=1.5)


class DepthHub:
    """深度流按需调度中心：自动将 RGB 设备映射到配对 Z16 节点并复用 Worker。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._workers: dict[str, _DepthWorker] = {}
        self._shutdown = False

    def status_for_rgb(self, rgb_device: str | None) -> dict[str, Any]:
        info = discover_paired_depth_device(rgb_device)
        if info is None:
            return {"available": False, "rgb_device": rgb_device}
        depth_dev = info["depth_device"]
        with self._lock:
            w = self._workers.get(depth_dev)
            w_health = w.health() if w is not None else None
        return {
            "available": True,
            **info,
            "worker": w_health,
        }

    def warmup_for_rgb(
        self,
        rgb_device: str | None,
        *,
        width: int = 640,
        height: int = 480,
        rotate: int = 0,
    ) -> bool:
        """非阻塞预热配对深度流（与回扫描位机械臂运动并行重叠，消除首次采深冷启动延迟）。"""
        if self._shutdown or not rgb_device:
            return False
        info = discover_paired_depth_device(rgb_device)
        if info is None:
            return False
        depth_dev = info["depth_device"]
        with self._lock:
            if self._shutdown:
                return False
            worker = self._workers.get(depth_dev)
            if worker is None or not worker.matches(depth_dev, width, height, rotate):
                if worker is not None:
                    worker.stop()
                worker = _DepthWorker(
                    depth_device=depth_dev,
                    width=width,
                    height=height,
                    rotate=rotate,
                    depth_scale_mm=float(info["depth_scale_mm"]),
                    usb_speed_mbps=int(info["usb_speed_mbps"]),
                )
                self._workers[depth_dev] = worker
        try:
            worker.ensure_started()
            return True
        except Exception:
            return False

    def capture_for_rgb(
        self,
        rgb_device: str | None,
        *,
        width: int = 640,
        height: int = 480,
        rotate: int = 0,
        after_seq: int = 0,
        timeout_s: float = 2.5,
        temporal_frames: int = 3,
    ) -> DepthFrame | None:
        if self._shutdown or not rgb_device:
            return None
        info = discover_paired_depth_device(rgb_device)
        if info is None:
            return None
        depth_dev = info["depth_device"]
        with self._lock:
            if self._shutdown:
                return None
            worker = self._workers.get(depth_dev)
            if worker is None or not worker.matches(depth_dev, width, height, rotate):
                if worker is not None:
                    worker.stop()
                worker = _DepthWorker(
                    depth_device=depth_dev,
                    width=width,
                    height=height,
                    rotate=rotate,
                    depth_scale_mm=float(info["depth_scale_mm"]),
                    usb_speed_mbps=int(info["usb_speed_mbps"]),
                )
                self._workers[depth_dev] = worker
        try:
            return worker.capture_fresh(
                after_seq=after_seq,
                timeout_s=timeout_s,
                temporal_frames=temporal_frames,
            )
        except Exception as exc:
            logger.warning("采集深度帧失败 (%s): %s", depth_dev, exc)
            return None

    def peek_latest_for_rgb(
        self,
        rgb_device: str | None,
        *,
        width: int = 640,
        height: int = 480,
        rotate: int = 0,
        ensure_running: bool = False,
        max_age_s: float = 1.0,
    ) -> DepthFrame | None:
        """非阻塞读取最新深度帧（供 30Hz 数采录制使用，绝不阻塞主循环）。"""
        if self._shutdown or not rgb_device:
            return None
        info = discover_paired_depth_device(rgb_device)
        if info is None:
            return None
        depth_dev = info["depth_device"]
        with self._lock:
            worker = self._workers.get(depth_dev)
            if worker is None and ensure_running and not self._shutdown:
                worker = _DepthWorker(
                    depth_device=depth_dev,
                    width=width,
                    height=height,
                    rotate=rotate,
                    depth_scale_mm=float(info["depth_scale_mm"]),
                    usb_speed_mbps=int(info["usb_speed_mbps"]),
                )
                self._workers[depth_dev] = worker
        if worker is None:
            return None
        if ensure_running:
            worker.ensure_started()
        return worker.peek_latest(max_age_s=max_age_s)

    def shutdown(self) -> None:
        with self._lock:
            self._shutdown = True
            workers = list(self._workers.values())
            self._workers.clear()
        for w in workers:
            w.stop()


depth_hub = DepthHub()
