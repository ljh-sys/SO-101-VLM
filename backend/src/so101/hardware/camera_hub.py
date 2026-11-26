"""相机共享：一路 GStreamer 同时供浏览器与智能体取帧。"""
from __future__ import annotations

import logging
import shutil
import subprocess
import threading
import time
from typing import Iterator

from so101.repositories import settings_repo

logger = logging.getLogger(__name__)

CAMERA_GST = shutil.which("gst-launch-1.0")


def _device_supports_mjpg(device: str) -> bool:
    """检查 V4L2 相机是否支持硬件 MJPG 输出（大幅降低虚拟机 USB 带宽占用，消除 YUYV 丢包花屏）。"""
    import fcntl, os, struct

    VIDIOC_ENUM_FMT = 0xC0405602
    V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
    try:
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return False
    try:
        for idx in range(16):
            buf = bytearray(64)
            struct.pack_into("<II", buf, 0, idx, V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, buf, True)
            except OSError:
                break
            if buf[44:48].decode("ascii", "replace").strip() == "MJPG":
                return True
    finally:
        os.close(fd)
    return False


class _StreamWorker:
    """单个 GStreamer 采集进程，向多个消费者分发 JPEG。"""

    def __init__(self, device: str, width: int, height: int, fps: int, rotate: int) -> None:
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps
        self.rotate = rotate

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._proc: subprocess.Popen[bytes] | None = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        self._latest_jpeg: bytes | None = None
        self._frame_seq = 0
        self._last_frame_ts = 0.0
        self._last_demand_ts = time.monotonic()
        self._stream_clients = 0
        self._error: str | None = None

    def matches(self, device: str, width: int, height: int, fps: int, rotate: int) -> bool:
        return (
            self.device == device
            and self.width == width
            and self.height == height
            and self.fps == fps
            and self.rotate == rotate
        )

    def _build_cmd(self) -> list[str]:
        if CAMERA_GST is None:
            raise RuntimeError("主机未安装 GStreamer (gst-launch-1.0)")
        out_w, out_h = (self.height, self.width) if self.rotate in (90, 270) else (self.width, self.height)
        direction = {90: "1", 180: "2", 270: "3"}.get(self.rotate)
        # 优先强制使用硬件 MJPG 压缩流（带宽仅为 YUYV 的 1/10），避免虚拟机 USB 透传丢包导致绿紫横条花屏
        if _device_supports_mjpg(self.device):
            mjpg_caps = f"image/jpeg,width={self.width},height={self.height},framerate={self.fps}/1"
            if direction is None:
                return [
                    CAMERA_GST, "-q",
                    "v4l2src", f"device={self.device}",
                    "!", mjpg_caps,
                    "!", "jpegparse",
                    "!", "multipartmux", "boundary=frame",
                    "!", "fdsink", "fd=1",
                ]
            return [
                CAMERA_GST, "-q",
                "v4l2src", f"device={self.device}",
                "!", mjpg_caps,
                "!", "jpegparse",
                "!", "jpegdec",
                "!", "videoconvert",
                "!", "videoflip", f"video-direction={direction}",
                "!", "jpegenc", "quality=85",
                "!", "multipartmux", "boundary=frame",
                "!", "fdsink", "fd=1",
            ]
        # 不支持 MJPG 的设备回退 decodebin
        cmd = [CAMERA_GST, "-q", "v4l2src", f"device={self.device}", "!", "decodebin", "!", "videoconvert"]
        if direction is not None:
            cmd += ["!", "videoflip", f"video-direction={direction}"]
        cmd += [
            "!",
            "videoscale",
            "!",
            "videorate",
            "!",
            f"video/x-raw,width={out_w},height={out_h},framerate={self.fps}/1",
            "!",
            "jpegenc",
            "quality=85",
            "!",
            "multipartmux",
            "boundary=frame",
            "!",
            "fdsink",
            "fd=1",
        ]
        return cmd

    def ensure_started(self) -> None:
        with self._lock:
            self._last_demand_ts = time.monotonic()
            if self._thread is not None and self._thread.is_alive() and self._proc is not None and self._proc.poll() is None:
                return
            self._stop_locked()
            self._stop_event.clear()
            self._error = None
            cmd = self._build_cmd()
            # stderr 不能接 PIPE 且不读，否则 GStreamer 告警写满管道会阻塞采集
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            self._thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._thread.start()

    def _reader_loop(self) -> None:
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        buf = bytearray()
        try:
            while not self._stop_event.is_set():
                chunk = proc.stdout.read(32768)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    start = buf.find(b"\xff\xd8")
                    if start == -1:
                        if len(buf) > 16:
                            del buf[:-2]
                        break
                    end = buf.find(b"\xff\xd9", start + 2)
                    if end == -1:
                        if start > 0:
                            del buf[:start]
                        break
                    jpg = bytes(buf[start : end + 2])
                    del buf[: end + 2]
                    with self._cond:
                        self._latest_jpeg = jpg
                        self._frame_seq += 1
                        self._last_frame_ts = time.monotonic()
                        self._cond.notify_all()
                # 保持后台常驻采集，避免切换页面后冷启动闪烁（仅在切换参数或服务退出时停止）
        except Exception as exc:
            logger.warning("CameraHub reader stopped (%s): %s", self.device, exc)
            with self._cond:
                self._error = str(exc)
                self._cond.notify_all()
        finally:
            self._terminate_proc(proc)
            with self._cond:
                if self._proc is proc:
                    self._proc = None
                self._cond.notify_all()

    @staticmethod
    def _terminate_proc(proc: subprocess.Popen[bytes] | None) -> None:
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.terminate()
            proc.wait(timeout=1.5)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=1.0)
            except Exception:
                pass

    def _stop_locked(self) -> None:
        self._stop_event.set()
        proc = self._proc
        self._proc = None
        if proc is not None:
            self._terminate_proc(proc)
        self._cond.notify_all()

    def stop(self) -> None:
        with self._cond:
            self._stop_locked()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def current_seq(self) -> int:
        with self._lock:
            return self._frame_seq

    def capture_fresh(self, min_seq: int = 0, timeout_s: float = 3.0) -> bytes:
        """必要时启动管线并返回 min_seq 之后的新帧。"""
        self.ensure_started()
        deadline = time.monotonic() + timeout_s
        with self._cond:
            target_seq = max(min_seq, self._frame_seq) if min_seq == 0 else min_seq
            while True:
                self._last_demand_ts = time.monotonic()
                if self._latest_jpeg is not None and (
                    (min_seq == 0 and self._frame_seq > 0 and time.monotonic() - self._last_frame_ts < 0.5)
                    or self._frame_seq > target_seq
                ):
                    return self._latest_jpeg
                rem = deadline - time.monotonic()
                if rem <= 0:
                    if self._latest_jpeg is not None:
                        return self._latest_jpeg
                    raise RuntimeError(self._error or f"相机 {self.device} 在 {timeout_s}s 内未输出图像帧")
                self._cond.wait(timeout=min(rem, 0.2))

    def iter_mjpeg(self) -> Iterator[bytes]:
        """输出 MJPEG 流。"""
        self.ensure_started()
        with self._lock:
            self._stream_clients += 1
        last_sent_seq = 0
        try:
            while True:
                with self._cond:
                    self._last_demand_ts = time.monotonic()
                    if self._frame_seq <= last_sent_seq:
                        self._cond.wait(timeout=1.0)
                    if self._proc is None and self._frame_seq <= last_sent_seq:
                        break
                    if self._latest_jpeg is None or self._frame_seq <= last_sent_seq:
                        continue
                    jpg = self._latest_jpeg
                    last_sent_seq = self._frame_seq
                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                )
                yield header + jpg + b"\r\n"
        finally:
            with self._lock:
                self._stream_clients = max(0, self._stream_clients - 1)


class CameraHub:
    """相机共享协调器。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._workers: dict[str, _StreamWorker] = {}

    def get_default_camera_params(self, slot: int = 1) -> tuple[str, int, int, int]:
        prefix = "camera" if slot == 1 else f"camera{slot}"
        device = settings_repo.get(f"{prefix}_device") or ("/dev/video0" if slot == 1 else "")
        res = settings_repo.get(f"{prefix}_resolution") or "640x480"
        rot_raw = settings_repo.get(f"{prefix}_rotation") or "0"
        try:
            w_s, h_s = res.lower().split("x")
            width, height = int(w_s), int(h_s)
        except Exception:
            width, height = 640, 480
        try:
            rotate = int(rot_raw)
        except ValueError:
            rotate = 0
        if rotate not in (0, 90, 180, 270):
            rotate = 0
        return device, width, height, rotate

    def get_worker(
        self,
        device: str,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        rotate: int = 0,
    ) -> _StreamWorker:
        with self._lock:
            existing = self._workers.get(device)
            if existing is not None:
                if existing.matches(device, width, height, fps, rotate):
                    return existing
                existing.stop()
            worker = _StreamWorker(device, width, height, fps, rotate)
            self._workers[device] = worker
            return worker

    def current_seq(self, device: str | None = None) -> int:
        dev = device or self.get_default_camera_params()[0]
        with self._lock:
            worker = self._workers.get(dev)
            return worker.current_seq() if worker is not None else 0

    def get_camera_params_for_device(self, device: str | None) -> tuple[str, int, int, int]:
        primary = self.get_default_camera_params(1)
        secondary = self.get_default_camera_params(2)
        if device and secondary[0] and device == secondary[0]:
            return secondary
        if device and device != primary[0]:
            return device, 640, 480, 0
        return primary

    def capture_fresh_jpeg(
        self,
        device: str | None = None,
        after_seq: int = 0,
        timeout_s: float = 3.0,
    ) -> bytes:
        dev, width, height, rotate = self.get_camera_params_for_device(device)
        worker = self.get_worker(dev, width, height, 30, rotate)
        return worker.capture_fresh(min_seq=after_seq, timeout_s=timeout_s)

    def shutdown(self) -> None:
        with self._lock:
            workers = list(self._workers.values())
            self._workers.clear()
        for w in workers:
            w.stop()


camera_hub = CameraHub()
