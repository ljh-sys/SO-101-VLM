"""相机共享：一路 GStreamer 同时供浏览器与智能体取帧。"""
from __future__ import annotations

import asyncio
import ctypes
import fcntl
import json
import logging
import os
import shutil
import signal
import struct
import subprocess
import threading
import time
from typing import Any, AsyncIterator, Awaitable, Callable, Iterator

from so101.repositories import settings_repo

logger = logging.getLogger(__name__)

CAMERA_GST = shutil.which("gst-launch-1.0")
DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480
DEFAULT_JPEG_QUALITY = 90

_VIDIOC_ENUM_FMT = 0xC0405602
_VIDIOC_ENUM_FRAMESIZES = 0xC02C564A
_VIDIOC_ENUM_FRAMEINTERVALS = 0xC034564B
_VIDIOC_QUERYCTRL = 0xC0445624
_VIDIOC_G_CTRL = 0xC008561B
_VIDIOC_S_CTRL = 0xC008561C
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
_PR_SET_PDEATHSIG = 1

_CAMERA_LOCK_SETTINGS_KEY = "camera_lock_controls_json"
_V4L2_LOCK_CONTROLS: dict[str, int] = {
    "auto_white_balance": 0x0098090C,
    "white_balance_temperature": 0x0098091A,
    "exposure_auto": 0x009A0901,
    "exposure_absolute": 0x009A0902,
    "focus_auto": 0x009A090C,
    "focus_absolute": 0x009A090A,
}


def default_camera_lock_config() -> dict[str, Any]:
    return {
        "enabled": False,
        "lock_awb": True,
        "white_balance_temperature": None,
        "lock_ae": True,
        "exposure_absolute": None,
        "lock_af": True,
        "focus_absolute": None,
    }


def load_camera_lock_config() -> dict[str, Any]:
    cfg = default_camera_lock_config()
    try:
        raw = settings_repo.get(_CAMERA_LOCK_SETTINGS_KEY)
        if raw:
            parsed = json.loads(raw)
            if isinstance(parsed, dict):
                for k in cfg:
                    if k in parsed:
                        cfg[k] = parsed[k]
    except Exception:
        pass
    cfg["enabled"] = bool(cfg.get("enabled", False))
    cfg["lock_awb"] = bool(cfg.get("lock_awb", True))
    cfg["lock_ae"] = bool(cfg.get("lock_ae", True))
    cfg["lock_af"] = bool(cfg.get("lock_af", True))
    return cfg


def save_camera_lock_config(updates: dict[str, Any]) -> dict[str, Any]:
    cfg = load_camera_lock_config()
    for k in cfg:
        if k in updates:
            cfg[k] = updates[k]
    cfg["enabled"] = bool(cfg["enabled"])
    cfg["lock_awb"] = bool(cfg["lock_awb"])
    cfg["lock_ae"] = bool(cfg["lock_ae"])
    cfg["lock_af"] = bool(cfg["lock_af"])
    settings_repo.set(_CAMERA_LOCK_SETTINGS_KEY, json.dumps(cfg, ensure_ascii=False))
    return cfg


def probe_v4l2_controls(device: str) -> dict[str, dict[str, Any]]:
    """纯 Python V4L2 ioctl 探测相机支持的 AF/AE/AWB 控制项及当前值（无需外部 v4l2-ctl）。"""
    canon = _canonical_device(device)
    result: dict[str, dict[str, Any]] = {}
    try:
        fd = os.open(canon, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return result
    try:
        for name, cid in _V4L2_LOCK_CONTROLS.items():
            qbuf = bytearray(68)
            struct.pack_into("<I", qbuf, 0, cid)
            try:
                fcntl.ioctl(fd, _VIDIOC_QUERYCTRL, qbuf, True)
                _, _ctype, cname_raw, mn, mx, step, default, _flags = struct.unpack_from("<II32siiiiI", qbuf, 0)
                gbuf = bytearray(8)
                struct.pack_into("<Ii", gbuf, 0, cid, 0)
                fcntl.ioctl(fd, _VIDIOC_G_CTRL, gbuf, True)
                _, cur_val = struct.unpack_from("<Ii", gbuf, 0)
                result[name] = {
                    "label": cname_raw.split(b"\x00")[0].decode("ascii", "replace"),
                    "value": int(cur_val),
                    "min": int(mn),
                    "max": int(mx),
                    "step": int(step),
                    "default": int(default),
                }
            except OSError:
                continue
    finally:
        os.close(fd)
    return result


def apply_v4l2_locks(
    device: str,
    lock_cfg: dict[str, Any] | None = None,
    *,
    restore_auto: bool = False,
) -> dict[str, Any]:
    """按配置通过 V4L2 ioctl 锁定/解锁 AF/AE/AWB，不支持的控制项静默跳过。"""
    cfg = lock_cfg if lock_cfg is not None else load_camera_lock_config()
    canon = _canonical_device(device)
    applied: dict[str, int] = {}
    skipped: list[str] = []
    enabled = bool(cfg.get("enabled"))
    if not enabled and not restore_auto:
        return {"enabled": False, "applied": applied, "skipped": skipped}
    supported = probe_v4l2_controls(canon)
    if not supported:
        return {"enabled": enabled, "applied": applied, "skipped": list(_V4L2_LOCK_CONTROLS.keys())}

    try:
        fd = os.open(canon, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return {"enabled": enabled, "applied": applied, "skipped": list(_V4L2_LOCK_CONTROLS.keys())}

    def _set_ctrl(name: str, val: int) -> bool:
        if name not in supported:
            skipped.append(name)
            return False
        info = supported[name]
        clamped = max(int(info["min"]), min(int(info["max"]), int(val)))
        sbuf = bytearray(8)
        struct.pack_into("<Ii", sbuf, 0, _V4L2_LOCK_CONTROLS[name], clamped)
        try:
            fcntl.ioctl(fd, _VIDIOC_S_CTRL, sbuf, True)
            applied[name] = clamped
            return True
        except OSError:
            skipped.append(name)
            return False

    def _restore_exposure_auto() -> None:
        if "exposure_auto" not in supported:
            return
        # V4L2_EXPOSURE_APERTURE_PRIORITY = 3（大多数 UVC/RealSense 默认自动曝光）
        if not _set_ctrl("exposure_auto", 3):
            default_val = int(supported["exposure_auto"].get("default", 3))
            if default_val != 3:
                _set_ctrl("exposure_auto", default_val)

    try:
        if not enabled:
            _set_ctrl("auto_white_balance", 1)
            _restore_exposure_auto()
            _set_ctrl("focus_auto", 1)
        else:
            if cfg.get("lock_awb"):
                _set_ctrl("auto_white_balance", 0)
                wb = cfg.get("white_balance_temperature")
                if wb is not None:
                    _set_ctrl("white_balance_temperature", int(wb))
            elif restore_auto:
                _set_ctrl("auto_white_balance", 1)

            if cfg.get("lock_ae"):
                # V4L2_EXPOSURE_MANUAL = 1
                _set_ctrl("exposure_auto", 1)
                exp = cfg.get("exposure_absolute")
                if exp is not None:
                    _set_ctrl("exposure_absolute", int(exp))
            elif restore_auto:
                _restore_exposure_auto()

            if cfg.get("lock_af"):
                _set_ctrl("focus_auto", 0)
                foc = cfg.get("focus_absolute")
                if foc is not None:
                    _set_ctrl("focus_absolute", int(foc))
            elif restore_auto:
                _set_ctrl("focus_auto", 1)
    finally:
        os.close(fd)
    if applied:
        logger.info("相机 %s %s V4L2 参数: %s", canon, "已锁定" if enabled else "已恢复自动", applied)
    return {"enabled": enabled, "applied": applied, "skipped": skipped}


def _set_pdeathsig() -> None:
    """确保父进程 (uvicorn) 意外被 SIGKILL 终止时，内核自动终止 gst-launch-1.0，防止孤儿进程永久占用相机。"""
    try:
        ctypes.CDLL("libc.so.6").prctl(_PR_SET_PDEATHSIG, signal.SIGTERM)
    except Exception:
        pass


def _cleanup_stale_gst(device: str, keep_pids: set[int]) -> None:
    """清理本机遗留占用同一 V4L2 设备的孤儿 gst-launch-1.0 进程，避免 Device or resource busy 导致黑屏。"""
    target_args = {f"device={device}"}
    try:
        real_dev = os.path.realpath(device)
        if real_dev:
            target_args.add(f"device={real_dev}")
    except OSError:
        pass
    killed: list[int] = []
    try:
        entries = os.listdir("/proc")
    except OSError:
        return
    for name in entries:
        if not name.isdigit():
            continue
        pid = int(name)
        if pid in keep_pids or pid == os.getpid():
            continue
        try:
            raw = open(f"/proc/{pid}/cmdline", "rb").read()
        except OSError:
            continue
        if not raw:
            continue
        parts = [p.decode("utf-8", "replace") for p in raw.split(b"\x00") if p]
        if any("gst-launch-1.0" in p for p in parts) and any(arg in parts for arg in target_args):
            # 仅清理真正的孤儿进程 (PPID=1)，避免误杀另一个正常运行中的服务子进程
            try:
                stat_txt = open(f"/proc/{pid}/stat", "r", encoding="utf-8", errors="replace").read()
                after_comm = stat_txt.rsplit(")", 1)[1].split()
                ppid = int(after_comm[1]) if len(after_comm) > 1 else -1
            except (OSError, ValueError, IndexError):
                ppid = -1
            if ppid != 1:
                continue
            try:
                os.kill(pid, signal.SIGTERM)
                killed.append(pid)
            except OSError:
                pass
    if not killed:
        return
    logger.warning("清理遗留占用 %s 的 gst-launch-1.0 进程: %s", device, killed)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        alive = []
        for pid in killed:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except OSError:
                pass
        if not alive:
            return
        time.sleep(0.05)
    for pid in killed:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    time.sleep(0.1)


def _probe_v4l2_modes(device: str) -> dict[str, dict[tuple[int, int], list[int]]]:
    """枚举 V4L2 相机支持的所有像素格式、离散分辨率与整数帧率。"""
    modes: dict[str, dict[tuple[int, int], list[int]]] = {}
    try:
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return modes
    try:
        for idx in range(16):
            buf = bytearray(64)
            struct.pack_into("<II", buf, 0, idx, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                fcntl.ioctl(fd, _VIDIOC_ENUM_FMT, buf, True)
            except OSError:
                break
            pf = buf[44:48].decode("ascii", "replace").strip()
            pfi = struct.unpack_from("<I", buf, 44)[0]
            if not pf:
                continue
            sizes: dict[tuple[int, int], list[int]] = {}
            for sidx in range(32):
                sbuf = bytearray(44)
                struct.pack_into("<II", sbuf, 0, sidx, pfi)
                try:
                    fcntl.ioctl(fd, _VIDIOC_ENUM_FRAMESIZES, sbuf, True)
                except OSError:
                    break
                stype = struct.unpack_from("<I", sbuf, 8)[0]
                if stype != 1:  # discrete only
                    continue
                w, h = struct.unpack_from("<II", sbuf, 12)
                fps_list: list[int] = []
                for fidx in range(16):
                    fbuf = bytearray(52)
                    struct.pack_into("<IIII", fbuf, 0, fidx, pfi, w, h)
                    try:
                        fcntl.ioctl(fd, _VIDIOC_ENUM_FRAMEINTERVALS, fbuf, True)
                    except OSError:
                        break
                    ftype = struct.unpack_from("<I", fbuf, 16)[0]
                    if ftype == 1:
                        num, den = struct.unpack_from("<II", fbuf, 20)
                        if num > 0:
                            fps_val = max(1, int(round(den / num)))
                            if fps_val not in fps_list:
                                fps_list.append(fps_val)
                fps_list.sort(reverse=True)
                sizes[(w, h)] = fps_list
            if sizes:
                modes[pf] = sizes
    finally:
        os.close(fd)
    return modes


def _select_capture_mode(
    device: str,
    req_w: int,
    req_h: int,
    req_fps: int,
) -> tuple[bool, int, int, int]:
    """根据设备真实 V4L2 能力选择最佳原生采集参数 (use_mjpg, cap_w, cap_h, cap_fps)。"""
    modes = _probe_v4l2_modes(device)

    def pick_from_sizes(sizes: dict[tuple[int, int], list[int]]) -> tuple[int, int, int]:
        if (req_w, req_h) in sizes:
            chosen = (req_w, req_h)
        else:
            # 优先找面积 >= 目标的最小分辨率，否则选设备支持的最高原生分辨率（绝不用小图放大）
            larger = [wh for wh in sizes if wh[0] >= req_w and wh[1] >= req_h]
            if larger:
                chosen = min(larger, key=lambda wh: (wh[0] * wh[1], abs(wh[0] - req_w)))
            else:
                chosen = max(sizes, key=lambda wh: (wh[0] * wh[1], wh[0]))
        fps_list = sizes[chosen]
        if fps_list:
            le = [f for f in fps_list if f <= req_fps]
            cap_fps = max(le) if le else min(fps_list)
        else:
            cap_fps = req_fps
        return chosen[0], chosen[1], cap_fps

    if "MJPG" in modes:
        w, h, fps = pick_from_sizes(modes["MJPG"])
        return True, w, h, fps
    for raw_fmt in ("YUYV", "UYVY", "NV12", "RGB3", "BGR3", "YU12"):
        if raw_fmt in modes:
            w, h, fps = pick_from_sizes(modes[raw_fmt])
            return False, w, h, fps
    if modes:
        first_sizes = next(iter(modes.values()))
        w, h, fps = pick_from_sizes(first_sizes)
        return False, w, h, fps
    return False, req_w, req_h, req_fps


class _StreamWorker:
    """单个 GStreamer 采集进程，向多个消费者分发高画质 JPEG，支持断流与卡死自动自愈重启。"""

    def __init__(
        self,
        device: str,
        width: int,
        height: int,
        fps: int,
        rotate: int,
        *,
        initial_seq: int = 0,
        identity: str | None = None,
    ) -> None:
        self.device = device
        self._identity = identity or device
        self.width = width
        self.height = height
        self.fps = fps
        self.rotate = rotate

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._async_waiters: set[tuple[asyncio.AbstractEventLoop, asyncio.Event]] = set()
        self._proc: subprocess.Popen[bytes] | None = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._closed = False

        self._latest_jpeg: bytes | None = None
        self._frame_seq = initial_seq
        self._started_ts = 0.0
        self._last_frame_ts = 0.0
        self._last_demand_ts = time.monotonic()
        self._last_restart_ts = 0.0
        self._restart_failures = 0
        self._stream_clients = 0
        self._error: str | None = None

    def matches(self, device: str, width: int, height: int, fps: int, rotate: int) -> bool:
        return (
            not self._closed
            and self.device == device
            and self.width == width
            and self.height == height
            and self.fps == fps
            and self.rotate == rotate
        )

    def _refresh_device_node_locked(self) -> bool:
        """USB 重枚举后 /dev/videoN 会漂移；凭稳定 by-id 身份重新解析当前节点，避免钉死旧节点永久断联。"""
        if os.path.exists(self.device):
            return False
        resolved = _canonical_device(self._identity)
        if resolved == self.device or not os.path.exists(resolved):
            return False
        logger.warning("相机节点重枚举: %s -> %s，重新绑定采集管线", self.device, resolved)
        self.device = resolved
        return True

    def _is_stalled_locked(self, now: float, stall_s: float = 3.5) -> bool:
        if self._proc is None or self._proc.poll() is not None:
            return False
        if self._last_frame_ts > 0.0 and self._last_frame_ts >= self._started_ts:
            return (now - self._last_frame_ts) > stall_s
        if self._started_ts > 0.0:
            return (now - self._started_ts) > max(stall_s, 5.0)
        return False

    def _needs_restart_locked(self, now: float, stall_s: float = 3.5) -> bool:
        if self._closed:
            return False
        if self._proc is None or self._proc.poll() is not None:
            return True
        if self._thread is None or not self._thread.is_alive():
            return True
        return self._is_stalled_locked(now, stall_s=stall_s)

    def needs_restart(self, stall_s: float = 3.5) -> bool:
        with self._lock:
            return self._needs_restart_locked(time.monotonic(), stall_s=stall_s)

    def is_closed(self) -> bool:
        with self._lock:
            return self._closed

    def add_client(self) -> None:
        with self._lock:
            self._stream_clients += 1
            self._last_demand_ts = time.monotonic()

    def remove_client(self) -> None:
        with self._lock:
            self._stream_clients = max(0, self._stream_clients - 1)

    def peek_state(
        self,
        last_sent_seq: int,
        stall_s: float = 3.5,
    ) -> tuple[int, bytes | None, bool, bool]:
        """非阻塞读取最新帧状态: (frame_seq, jpeg_if_newer, closed, needs_restart)。"""
        with self._lock:
            now = time.monotonic()
            self._last_demand_ts = now
            if self._closed:
                return self._frame_seq, None, True, False
            needs = self._needs_restart_locked(now, stall_s=stall_s)
            if self._latest_jpeg is not None and self._frame_seq > last_sent_seq:
                return self._frame_seq, self._latest_jpeg, False, needs
            return self._frame_seq, None, False, needs

    def health_info(self) -> dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            running = self._proc is not None and self._proc.poll() is None and not self._closed
            age_ms = round((now - self._last_frame_ts) * 1000.0, 1) if self._last_frame_ts > 0.0 else None
            return {
                "device": self.device,
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "rotate": self.rotate,
                "running": running,
                "closed": self._closed,
                "seq": self._frame_seq,
                "age_ms": age_ms,
                "clients": self._stream_clients,
                "error": self._error,
            }

    def _build_cmd(self) -> list[str]:
        if CAMERA_GST is None:
            raise RuntimeError("主机未安装 GStreamer (gst-launch-1.0)")
        direction = {90: "1", 180: "2", 270: "3"}.get(self.rotate)
        use_mjpg, cap_w, cap_h, cap_fps = _select_capture_mode(
            self.device, self.width, self.height, self.fps
        )
        logger.info(
            "相机 %s 协商采集参数: mjpg=%s native=%dx%d@%dfps rotate=%d quality=%d",
            self.device, use_mjpg, cap_w, cap_h, cap_fps, self.rotate, DEFAULT_JPEG_QUALITY,
        )

        if use_mjpg:
            mjpg_caps = f"image/jpeg,width={cap_w},height={cap_h},framerate={cap_fps}/1"
            if direction is None:
                return [
                    CAMERA_GST, "-q",
                    "v4l2src", f"device={self.device}",
                    "!", mjpg_caps,
                    "!", "jpegparse",
                    "!", "queue", "max-size-buffers=1", "leaky=downstream",
                    "!", "multipartmux", "boundary=frame",
                    "!", "fdsink", "fd=1", "sync=false",
                ]
            return [
                CAMERA_GST, "-q",
                "v4l2src", f"device={self.device}",
                "!", mjpg_caps,
                "!", "jpegparse",
                "!", "queue", "max-size-buffers=1", "leaky=downstream",
                "!", "jpegdec",
                "!", "videoconvert",
                "!", "videoflip", f"video-direction={direction}",
                "!", "jpegenc", f"quality={DEFAULT_JPEG_QUALITY}",
                "!", "multipartmux", "boundary=frame",
                "!", "fdsink", "fd=1", "sync=false",
            ]

        # 原生 YUYV / 未压缩相机（如 Intel RealSense D405）：直接锁死原生分辨率与最高帧率，加 leaky 队列防堆积延迟
        raw_caps = f"video/x-raw,width={cap_w},height={cap_h},framerate={cap_fps}/1"
        cmd = [
            CAMERA_GST, "-q",
            "v4l2src", f"device={self.device}",
            "!", raw_caps,
            "!", "queue", "max-size-buffers=1", "leaky=downstream",
            "!", "videoconvert",
        ]
        if direction is not None:
            cmd += ["!", "videoflip", f"video-direction={direction}"]
        cmd += [
            "!", "jpegenc", f"quality={DEFAULT_JPEG_QUALITY}",
            "!", "multipartmux", "boundary=frame",
            "!", "fdsink", "fd=1", "sync=false",
        ]
        return cmd

    def _drain_stderr(self, proc: subprocess.Popen[bytes]) -> None:
        if proc.stderr is None:
            return
        try:
            for raw in proc.stderr:
                line = raw.decode("utf-8", "replace").strip()
                if not line:
                    continue
                logger.warning("GStreamer(%s): %s", self.device, line)
                with self._cond:
                    if not self._error:
                        self._error = line
        except Exception:
            pass

    def ensure_started(self, keep_pids: set[int] | None = None, *, stall_s: float = 3.5) -> None:
        with self._lock:
            if self._closed:
                return
            now = time.monotonic()
            self._last_demand_ts = now
            self._refresh_device_node_locked()
            stalled = self._is_stalled_locked(now, stall_s=stall_s)
            if (
                not stalled
                and self._thread is not None
                and self._thread.is_alive()
                and self._proc is not None
                and self._proc.poll() is None
            ):
                return
            # 连续重启失败时做轻量退避，避免设备短暂掉线时刷爆进程；
            # 节点整体消失（USB 掉线）时加大退避，防止高频 S_FMT/探针反复触发固件复位
            if self._restart_failures > 0:
                cap = 5.0 if not os.path.exists(self.device) else 2.0
                backoff = min(cap, 0.25 * (2 ** min(self._restart_failures - 1, 3)))
                if (now - self._last_restart_ts) < backoff:
                    return
            had_prev_proc = self._proc is not None
            if stalled:
                logger.warning("相机 %s 超过 %.1f 秒未出帧，自动重启采集管线", self.device, stall_s)
            elif self._started_ts > 0.0:
                logger.warning("相机 %s 采集进程已退出，自动拉起恢复", self.device)
            self._stop_locked()
            self._stop_event.clear()
            self._error = None
            self._last_restart_ts = time.monotonic()
            if had_prev_proc:
                # 留出短暂释放时间，避免内核 V4L2 尚未释放节点导致 EBUSY
                time.sleep(0.15)
            _cleanup_stale_gst(self.device, keep_pids or set())
            try:
                apply_v4l2_locks(self.device)
            except Exception as lock_exc:
                logger.warning("应用相机 %s V4L2 锁定参数失败（已忽略）: %s", self.device, lock_exc)
            try:
                from so101.hardware.depth_cam import preconfigure_paired_depth
                preconfigure_paired_depth(self.device, self.width, self.height, self.fps)
            except Exception as depth_pre_exc:
                logger.debug("预协商配对深度节点失败（已忽略）: %s", depth_pre_exc)
            try:
                cmd = self._build_cmd()
                self._proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                    preexec_fn=_set_pdeathsig,
                )
            except Exception as exc:
                self._restart_failures += 1
                self._error = str(exc)
                logger.warning("启动相机 %s 采集管线失败: %s", self.device, exc)
                raise
            self._started_ts = time.monotonic()
            threading.Thread(
                target=self._drain_stderr, args=(self._proc,), daemon=True, name="gst-stderr"
            ).start()
            self._thread = threading.Thread(
                target=self._reader_loop, args=(self._proc,), daemon=True, name="gst-reader"
            )
            self._thread.start()

    def _reader_loop(self, proc: subprocess.Popen[bytes] | None = None) -> None:
        if proc is None:
            proc = self._proc
        if proc is None or proc.stdout is None:
            return
        buf = bytearray()
        try:
            while not self._stop_event.is_set():
                chunk = proc.stdout.read(65536)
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
                        if self._proc is not proc:
                            return
                        self._latest_jpeg = jpg
                        self._frame_seq += 1
                        self._last_frame_ts = time.monotonic()
                        self._restart_failures = 0
                        self._error = None
                        self._cond.notify_all()
                        self._notify_async_waiters_locked()
        except Exception as exc:
            logger.warning("CameraHub reader stopped (%s): %s", self.device, exc)
            with self._cond:
                if self._proc is proc:
                    self._error = str(exc)
                self._cond.notify_all()
        finally:
            self._terminate_proc(proc)
            with self._cond:
                if self._proc is proc:
                    self._proc = None
                    if not self._closed and not self._stop_event.is_set():
                        self._restart_failures += 1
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
        self._notify_async_waiters_locked()

    def _notify_async_waiters_locked(self) -> None:
        if not self._async_waiters:
            return
        stale: list[tuple[asyncio.AbstractEventLoop, asyncio.Event]] = []
        for pair in self._async_waiters:
            loop, ev = pair
            try:
                if loop.is_closed():
                    stale.append(pair)
                else:
                    loop.call_soon_threadsafe(ev.set)
            except RuntimeError:
                stale.append(pair)
        for pair in stale:
            self._async_waiters.discard(pair)

    def register_async_waiter(self) -> tuple[asyncio.AbstractEventLoop, asyncio.Event]:
        pair = (asyncio.get_running_loop(), asyncio.Event())
        with self._lock:
            self._async_waiters.add(pair)
        return pair

    def unregister_async_waiter(self, pair: tuple[asyncio.AbstractEventLoop, asyncio.Event]) -> None:
        with self._lock:
            self._async_waiters.discard(pair)

    def stop(self) -> None:
        with self._cond:
            self._closed = True
            self._stop_locked()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def current_seq(self) -> int:
        with self._lock:
            return self._frame_seq

    def peek_latest(self) -> tuple[int, float, bytes | None]:
        """非阻塞读取最新缓存帧 (seq, monotonic_ts, jpeg_bytes)，用于 30Hz 同步录制。"""
        with self._lock:
            self._last_demand_ts = time.monotonic()
            return self._frame_seq, self._last_frame_ts, self._latest_jpeg

    def capture_fresh(
        self,
        min_seq: int = 0,
        timeout_s: float = 3.0,
        max_age_s: float = 1.5,
    ) -> bytes:
        """必要时启动管线并返回 min_seq 之后的新鲜帧；严禁返回过期旧图。"""
        self.ensure_started()
        deadline = time.monotonic() + timeout_s
        with self._cond:
            target_seq = max(min_seq, self._frame_seq) if min_seq == 0 else min_seq
            while True:
                now = time.monotonic()
                self._last_demand_ts = now
                frame_age = (now - self._last_frame_ts) if self._last_frame_ts > 0.0 else float("inf")
                if self._latest_jpeg is not None and frame_age <= max_age_s and (
                    (min_seq == 0 and self._frame_seq > 0 and frame_age < min(0.8, max_age_s))
                    or self._frame_seq > target_seq
                ):
                    return self._latest_jpeg
                rem = deadline - now
                if rem <= 0:
                    if self._latest_jpeg is not None and frame_age <= max_age_s and (min_seq == 0 or self._frame_seq > target_seq):
                        return self._latest_jpeg
                    if self._latest_jpeg is not None and frame_age > max_age_s:
                        raise RuntimeError(
                            f"相机 {self.device} 图像帧已过期（{frame_age:.2f}s > {max_age_s:.1f}s 未更新），拒绝使用旧图决策"
                        )
                    raise RuntimeError(self._error or f"相机 {self.device} 在 {timeout_s}s 内未输出新图像帧")
                self._cond.wait(timeout=min(rem, 0.2))

    def iter_mjpeg(self) -> Iterator[bytes]:
        """输出低延迟 MJPEG 流；若底层 GStreamer 异常退出或卡死会自动原地重启，不向浏览器发假 EOF。"""
        self.ensure_started()
        self.add_client()
        last_sent_seq = max(0, self.current_seq() - 1)
        try:
            while True:
                need_restart = False
                jpg: bytes | None = None
                with self._cond:
                    self._last_demand_ts = time.monotonic()
                    if self._closed:
                        break
                    if self._frame_seq <= last_sent_seq:
                        self._cond.wait(timeout=0.5)
                    if self._closed:
                        break
                    if self._latest_jpeg is not None and self._frame_seq > last_sent_seq:
                        jpg = self._latest_jpeg
                        last_sent_seq = self._frame_seq
                    elif self._needs_restart_locked(time.monotonic(), stall_s=3.5):
                        need_restart = True
                if need_restart:
                    try:
                        self.ensure_started(stall_s=3.5)
                    except Exception:
                        time.sleep(0.5)
                    continue
                if jpg is None:
                    continue
                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                )
                yield header + jpg + b"\r\n"
        finally:
            self.remove_client()


def _canonical_device(device: str) -> str:
    """将 /dev/v4l/by-id/... 符号链接归一到真实 /dev/videoN 节点，防止同一物理相机被重复打开报设备忙。"""
    if not device:
        return device
    try:
        return os.path.realpath(device)
    except OSError:
        return device


class CameraHub:
    """相机共享协调器。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._workers: dict[str, _StreamWorker] = {}
        self._shutdown = False

    def get_default_camera_params(self, slot: int = 1) -> tuple[str, int, int, int]:
        prefix = "camera" if slot == 1 else f"camera{slot}"
        device = (settings_repo.get(f"{prefix}_device") or "").strip()
        res = settings_repo.get(f"{prefix}_resolution") or f"{DEFAULT_WIDTH}x{DEFAULT_HEIGHT}"
        rot_raw = settings_repo.get(f"{prefix}_rotation") or "0"
        try:
            w_s, h_s = res.lower().split("x")
            width, height = int(w_s), int(h_s)
        except Exception:
            width, height = DEFAULT_WIDTH, DEFAULT_HEIGHT
        try:
            rotate = int(rot_raw)
        except ValueError:
            rotate = 0
        if rotate not in (0, 90, 180, 270):
            rotate = 0
        return device, width, height, rotate

    def _worker_for_canon_locked(self, canon: str) -> _StreamWorker | None:
        """按当前真实节点查 worker；若 worker 仍挂在重枚举前的旧节点键下，凭 by-id 身份迁移到新键。"""
        for key, worker in list(self._workers.items()):
            if key != canon and not worker.is_closed() and _canonical_device(worker._identity) == canon:
                self._workers[canon] = self._workers.pop(key)
                break
        return self._workers.get(canon)

    def get_worker(
        self,
        device: str,
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        fps: int = 30,
        rotate: int = 0,
    ) -> _StreamWorker:
        canon = _canonical_device(device)
        with self._lock:
            self._shutdown = False
            existing = self._worker_for_canon_locked(canon)
            initial_seq = 0
            if existing is not None:
                with existing._lock:
                    existing._refresh_device_node_locked()
                if existing.matches(canon, width, height, fps, rotate):
                    return existing
                initial_seq = existing.current_seq()
                existing.stop()
            worker = _StreamWorker(canon, width, height, fps, rotate, initial_seq=initial_seq, identity=device)
            self._workers[canon] = worker
            return worker

    def get_active_worker(self, device: str) -> _StreamWorker | None:
        canon = _canonical_device(device)
        with self._lock:
            worker = self._worker_for_canon_locked(canon)
            if worker is not None and not worker.is_closed():
                return worker
            return None

    def current_seq(self, device: str | None = None) -> int:
        dev = _canonical_device(device or self.get_default_camera_params()[0])
        with self._lock:
            worker = self._workers.get(dev)
            return worker.current_seq() if worker is not None else 0

    def health(self, device: str | None = None) -> dict[str, Any]:
        dev = _canonical_device(device or self.get_default_camera_params()[0])
        with self._lock:
            worker = self._workers.get(dev)
        if worker is None:
            return {"device": dev, "running": False, "seq": 0, "age_ms": None, "clients": 0, "error": None}
        return worker.health_info()

    def get_camera_params_for_device(self, device: str | None) -> tuple[str, int, int, int]:
        primary = self.get_default_camera_params(1)
        secondary = self.get_default_camera_params(2)
        if device:
            canon = _canonical_device(device)
            if secondary[0] and canon == _canonical_device(secondary[0]):
                return secondary
            if primary[0] and canon == _canonical_device(primary[0]):
                return primary
            return canon, DEFAULT_WIDTH, DEFAULT_HEIGHT, 0
        return primary

    def capture_fresh_jpeg(
        self,
        device: str | None = None,
        after_seq: int = 0,
        timeout_s: float = 3.0,
        max_age_s: float = 1.5,
    ) -> bytes:
        dev, width, height, rotate = self.get_camera_params_for_device(device)
        worker = self.get_worker(dev, width, height, 30, rotate)
        return worker.capture_fresh(min_seq=after_seq, timeout_s=timeout_s, max_age_s=max_age_s)

    def latest_jpeg(
        self,
        device: str | None = None,
        *,
        ensure_running: bool = False,
        max_age_s: float = 1.5,
    ) -> tuple[int, float, bytes | None]:
        """非阻塞获取最新一帧 JPEG（已含设定旋转角），供 30Hz 数采录制器与策略推理零延迟抽帧。"""
        # 30Hz 热路径快速通道：调用方已传入设备路径且仅抽帧不拉起时，直接查内存 worker，零数据库查询
        if device and not ensure_running:
            worker = self.get_active_worker(device)
            if worker is not None:
                seq, ts, jpg = worker.peek_latest()
                if jpg is None or (ts > 0.0 and (time.monotonic() - ts) > max_age_s):
                    return seq, ts, None
                return seq, ts, jpg

        dev, width, height, rotate = self.get_camera_params_for_device(device)
        if not dev:
            return 0, 0.0, None
        worker = self.get_active_worker(dev)
        if worker is None:
            if not ensure_running:
                return 0, 0.0, None
            worker = self.get_worker(dev, width, height, 30, rotate)
            worker.ensure_started()
        elif ensure_running:
            worker.ensure_started()
        seq, ts, jpg = worker.peek_latest()
        if jpg is None or (ts > 0.0 and (time.monotonic() - ts) > max_age_s):
            return seq, ts, None
        return seq, ts, jpg

    async def aiter_mjpeg(
        self,
        device: str,
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        fps: int = 30,
        rotate: int = 0,
        max_fps: int | None = None,
        is_disconnected: Callable[[], Awaitable[bool]] | None = None,
    ) -> AsyncIterator[bytes]:
        """异步低延迟 MJPEG 流：不占用 FastAPI 线程池，支持管线自愈重启、帧率节流与热切 worker。"""
        worker = self.get_worker(device, width, height, fps, rotate)
        await asyncio.to_thread(worker.ensure_started)
        worker.add_client()
        waiter = worker.register_async_waiter()
        last_sent_seq = max(0, worker.current_seq() - 1)
        min_interval = (1.0 / float(max(1, min(60, max_fps)))) if (max_fps and max_fps < fps) else 0.0
        last_sent_ts = 0.0
        try:
            while not self._shutdown:
                if is_disconnected is not None and await is_disconnected():
                    break
                if min_interval > 0.0:
                    wait_left = min_interval - (time.monotonic() - last_sent_ts)
                    if wait_left > 0.002:
                        await asyncio.sleep(min(wait_left, 0.05))
                        continue
                waiter[1].clear()
                seq, jpg, closed, needs_restart = worker.peek_state(last_sent_seq, stall_s=3.5)
                if closed:
                    if self._shutdown:
                        break
                    # 若被新配置替换，平滑跟随同一设备的新 worker，不中断浏览器画面
                    next_worker = self.get_active_worker(device)
                    if next_worker is None:
                        next_worker = self.get_worker(device, width, height, fps, rotate)
                    worker.unregister_async_waiter(waiter)
                    worker.remove_client()
                    worker = next_worker
                    worker.add_client()
                    waiter = worker.register_async_waiter()
                    try:
                        await asyncio.to_thread(worker.ensure_started)
                    except Exception:
                        await asyncio.sleep(0.5)
                    last_sent_seq = min(last_sent_seq, max(0, worker.current_seq() - 1))
                    continue
                if jpg is not None:
                    last_sent_seq = seq
                    last_sent_ts = time.monotonic()
                    header = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                    )
                    yield header + jpg + b"\r\n"
                    continue
                if needs_restart:
                    try:
                        await asyncio.to_thread(worker.ensure_started, None, stall_s=3.5)
                    except Exception:
                        await asyncio.sleep(0.5)
                        continue
                try:
                    await asyncio.wait_for(waiter[1].wait(), timeout=0.4)
                except asyncio.TimeoutError:
                    pass
        finally:
            worker.unregister_async_waiter(waiter)
            worker.remove_client()

    def pause_for_depth_probe(self, device: str | None) -> bool:
        """短暂暂停与深度共用传感器（如 RealSense D405）的 RGB 采集进程，供深度节点完成 V4L2 格式协商。"""
        if not device:
            return False
        worker = self.get_active_worker(device)
        if worker is None:
            return False
        with worker._cond:
            if worker._closed or worker._proc is None:
                return False
            worker._stop_locked()
        time.sleep(0.18)
        return True

    def resume_after_depth_probe(self, device: str | None) -> None:
        """恢复被深度格式协商短暂暂停的 RGB 采集进程。"""
        if not device:
            return
        worker = self.get_active_worker(device)
        if worker is None or worker.is_closed():
            return
        try:
            worker.ensure_started()
        except Exception as exc:
            logger.warning("恢复相机 %s 采集进程失败: %s", device, exc)

    def shutdown(self) -> None:
        with self._lock:
            self._shutdown = True
            workers = list(self._workers.values())
            self._workers.clear()
        for w in workers:
            w.stop()


camera_hub = CameraHub()
