"""账号认证、密码哈希（scrypt）、可配置长效 Token（带版本吊销）、登录防爆破与多账号上下文隔离。"""
from __future__ import annotations

import base64
import contextvars
import hashlib
import hmac
import json
import os
import secrets
import threading
import time
from pathlib import Path
from collections import deque
from typing import Any, Callable, TypeVar
from urllib.parse import urlparse

from so101.core.app_config import DEFAULT_ENV_FILE, _parse_dotenv, get_app_config

DEFAULT_PRIMARY_USER_ID = "u_vlm123"
DEFAULT_PRIMARY_USERNAME = "vlm123"
AUTH_COOKIE_NAME = "so101_token"
PERMANENT_COOKIE_MAX_AGE_SECONDS = 10 * 365 * 24 * 3600

_current_user_id: contextvars.ContextVar[str | None] = contextvars.ContextVar("so101_user_id", default=None)
_current_username: contextvars.ContextVar[str | None] = contextvars.ContextVar("so101_username", default=None)

_ACTIVE_LOCK = threading.RLock()
_ACTIVE_USER_ID: str = DEFAULT_PRIMARY_USER_ID
_ACTIVE_USERNAME: str = DEFAULT_PRIMARY_USERNAME
_SECRET_LOCK = threading.RLock()
_CACHED_SECRET: str | None = None

_T = TypeVar("_T")


def get_token_ttl_seconds() -> int:
    """读取配置的登录 Token 有效期（秒）。token_ttl_days <= 0 表示永不超时（返回 0）。"""
    days = int(get_app_config().auth.token_ttl_days)
    return 0 if days <= 0 else days * 24 * 3600


def get_cookie_max_age_seconds() -> int:
    ttl = get_token_ttl_seconds()
    return ttl if ttl > 0 else PERMANENT_COOKIE_MAX_AGE_SECONDS


def set_request_user(
    user_id: str | None, username: str | None = None
) -> tuple[contextvars.Token[str | None], contextvars.Token[str | None]]:
    t1 = _current_user_id.set(user_id)
    t2 = _current_username.set(username)
    return t1, t2


def reset_request_user(tokens: tuple[contextvars.Token[str | None], contextvars.Token[str | None]]) -> None:
    _current_user_id.reset(tokens[0])
    _current_username.reset(tokens[1])


def run_in_user_context(
    user_id: str,
    username: str,
    fn: Callable[..., _T],
    *args: Any,
    **kwargs: Any,
) -> _T:
    """在后台线程中显式绑定发起账号上下文，防止并发切换账号时写库串号。"""
    tokens = set_request_user(user_id, username)
    try:
        return fn(*args, **kwargs)
    finally:
        reset_request_user(tokens)


def set_active_operator(user_id: str, username: str = "") -> None:
    """记录本机控制台当前登录的操作账号，供无请求上下文时的硬件预热使用。"""
    global _ACTIVE_USER_ID, _ACTIVE_USERNAME
    with _ACTIVE_LOCK:
        _ACTIVE_USER_ID = str(user_id)
        if username:
            _ACTIVE_USERNAME = str(username)


def get_current_user_id() -> str:
    uid = _current_user_id.get()
    if uid:
        return uid
    with _ACTIVE_LOCK:
        return _ACTIVE_USER_ID


def get_current_username() -> str:
    usr = _current_username.get()
    if usr:
        return usr
    with _ACTIVE_LOCK:
        return _ACTIVE_USERNAME


def hash_password(password: str) -> str:
    salt = secrets.token_bytes(16)
    dk = hashlib.scrypt(password.encode("utf-8"), salt=salt, n=16384, r=8, p=1, dklen=32)
    return f"scrypt$16384$8$1${salt.hex()}${dk.hex()}"


def verify_password(password: str, stored_hash: str) -> bool:
    try:
        parts = stored_hash.split("$")
        if len(parts) != 6 or parts[0] != "scrypt":
            return False
        n, r, p = int(parts[1]), int(parts[2]), int(parts[3])
        salt = bytes.fromhex(parts[4])
        expected = bytes.fromhex(parts[5])
        actual = hashlib.scrypt(password.encode("utf-8"), salt=salt, n=n, r=r, p=p, dklen=len(expected))
        return hmac.compare_digest(actual, expected)
    except Exception:
        return False


def _b64u_encode(raw: bytes) -> str:
    return base64.urlsafe_b64encode(raw).rstrip(b"=").decode("ascii")


def _b64u_decode(text: str) -> bytes:
    pad = "=" * (-len(text) % 4)
    return base64.urlsafe_b64decode(text + pad)


def _get_auth_secret() -> bytes:
    global _CACHED_SECRET
    with _SECRET_LOCK:
        if _CACHED_SECRET:
            return _CACHED_SECRET.encode("utf-8")
        env_val = (
            os.environ.get("SO101_AUTH_SECRET")
            or _parse_dotenv(DEFAULT_ENV_FILE).get("SO101_AUTH_SECRET")
            or ""
        ).strip()
        if len(env_val) >= 16 and not env_val.lower().startswith("change-me"):
            _CACHED_SECRET = env_val
        else:
            import logging

            logging.getLogger(__name__).warning(
                "未配置有效的 SO101_AUTH_SECRET（或仍为占位符），本次将使用临时随机密钥；"
                "重启后已登录会话与加密落库的 API/OSS 密钥将无法解密，请尽快在 .env 中设置固定随机密钥（可运行 ./shell/setup.sh 自动生成）。"
            )
            _CACHED_SECRET = secrets.token_hex(32)
        return _CACHED_SECRET.encode("utf-8")


def create_access_token(
    user_id: str,
    username: str,
    *,
    token_version: int = 1,
    ttl_s: int | None = None,
) -> str:
    now = int(time.time())
    effective_ttl = get_token_ttl_seconds() if ttl_s is None else int(ttl_s)
    exp = 0 if effective_ttl == 0 else (now + effective_ttl)
    payload = {
        "uid": user_id,
        "usr": username,
        "ver": int(token_version),
        "iat": now,
        "exp": exp,
    }
    body = _b64u_encode(json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8"))
    sig = _b64u_encode(hmac.new(_get_auth_secret(), body.encode("ascii"), hashlib.sha256).digest())
    return f"{body}.{sig}"


def verify_access_token(token: str) -> dict[str, Any] | None:
    if not token or "." not in token:
        return None
    parts = token.split(".", 1)
    if len(parts) != 2:
        return None
    body, sig = parts
    expected_sig = _b64u_encode(hmac.new(_get_auth_secret(), body.encode("ascii"), hashlib.sha256).digest())
    if not hmac.compare_digest(sig, expected_sig):
        return None
    try:
        payload = json.loads(_b64u_decode(body).decode("utf-8"))
        if not isinstance(payload, dict):
            return None
        exp = int(payload.get("exp", 0))
        if exp != 0 and exp < int(time.time()):
            return None
        uid = str(payload.get("uid") or "").strip()
        usr = str(payload.get("usr") or "").strip()
        ver = int(payload.get("ver", 1))
        if not uid or not usr:
            return None
        return {"user_id": uid, "username": usr, "token_version": ver, "exp": exp}
    except Exception:
        return None


def verify_token_for_user(
    token: str,
    user_repo_obj: Any,
    *,
    use_cache: bool = True,
) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
    """校验 Token 签名、有效期与服务端 token_version（改密或踢出全部设备后立即失效）。"""
    claims = verify_access_token(token) if token else None
    if claims is None:
        return None, None
    user = user_repo_obj.get_by_id(claims["user_id"], use_cache=use_cache)
    if user is None:
        return None, None
    if int(user.get("token_version") or 1) != int(claims.get("token_version") or 1):
        return None, None
    return claims, user


def _normalize_host_port(host_port: str, scheme: str = "") -> str:
    """标准化 host[:port]，剔除默认端口（http:80 / https:443），兼容手机浏览器与 frp 转发差异。"""
    raw = (host_port or "").strip().lower()
    if not raw:
        return ""
    if scheme in ("http", "ws") and raw.endswith(":80"):
        return raw[:-3]
    if scheme in ("https", "wss") and raw.endswith(":443"):
        return raw[:-4]
    return raw



_LOCAL_HOSTNAMES_CACHE: tuple[float, set[str]] = (0.0, set())


def _get_local_hostnames() -> set[str]:
    """返回本机回环名与本机网卡 IPv4/IPv6 地址集合（带 60s 缓存），用于同机 Vite 局域网代理同源放行。"""
    global _LOCAL_HOSTNAMES_CACHE
    now = time.monotonic()
    cached_ts, cached_set = _LOCAL_HOSTNAMES_CACHE
    if cached_set and (now - cached_ts) < 60.0:
        return cached_set
    hosts: set[str] = {"127.0.0.1", "::1", "localhost"}
    import socket
    try:
        hostname = socket.gethostname()
        if hostname:
            hosts.add(hostname.lower())
            for info in socket.getaddrinfo(hostname, None):
                ip = str(info[4][0]).split("%")[0].strip().lower()
                if ip:
                    hosts.add(ip)
    except OSError:
        pass
    # 通过 UDP 路由探测本机首选出口局域网 IP（不产生实际网络发包）
    for probe_ip in ("192.0.2.1", "10.255.255.255", "192.168.1.1"):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect((probe_ip, 80))
                local_ip = sock.getsockname()[0].strip().lower()
                if local_ip:
                    hosts.add(local_ip)
        except OSError:
            pass
    # 读取 Linux /proc/net/fib_trie 中的 LOCAL 本机 IPv4（覆盖多网卡/VMware 仅主机网段）
    try:
        fib = Path("/proc/net/fib_trie").read_text(encoding="utf-8", errors="ignore").splitlines()
        prev_line = ""
        for line in fib:
            if "/32 host LOCAL" in line:
                parts = prev_line.strip().split()
                if parts:
                    cand = parts[-1].strip().lower()
                    if cand.count(".") == 3:
                        hosts.add(cand)
            prev_line = line
    except OSError:
        pass
    _LOCAL_HOSTNAMES_CACHE = (now, hosts)
    return hosts


def is_allowed_ws_origin(headers: Any) -> bool:
    """校验 WebSocket Origin 与当前 Host / X-Forwarded-Host 同源（防 CSWSH 跨站劫持，完全兼容 frp、微信浏览器与本地 Vite 调试）。"""
    origin = (headers.get("origin") or "").strip()
    if not origin:
        return True
    parsed = urlparse(origin)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        return False
    origin_host = _normalize_host_port(parsed.netloc, parsed.scheme)
    origin_hostname = (parsed.hostname or "").strip().lower()
    allowed: set[str] = set()
    allowed_hostnames: set[str] = set()
    for hdr_name in ("host", "x-forwarded-host"):
        val = (headers.get(hdr_name) or "").split(",")[0].strip()
        if val:
            allowed.add(_normalize_host_port(val, parsed.scheme))
            allowed.add(val.lower())
            hp = urlparse(f"http://{val}")
            if hp.hostname:
                allowed_hostnames.add(hp.hostname.strip().lower())
    if origin_host and origin_host in allowed:
        return True
    # 本地前后端分离调试（如 Vite http://localhost:5173 或本机局域网 IP http://192.168.x.x:5173 代理到 ws://127.0.0.1:8000）：
    # 仅放行指向本机回环或本机实际网卡 IP 的 Origin，仍严格拦截所有外部跨站 CSWSH
    loopbacks = {"127.0.0.1", "::1", "localhost"}
    if bool(allowed_hostnames & loopbacks) and origin_hostname in _get_local_hostnames():
        return True
    return False


class LoginRateLimiter:
    """线程安全的滑动窗口登录防爆破限流器（按 IP+账号、单 IP、纯账号三维度防护，兼容 frp 转发）。"""

    def __init__(
        self,
        *,
        max_attempts: int | None = None,
        window_s: int | None = None,
        lockout_s: int | None = None,
    ) -> None:
        self._max_attempts_override = max_attempts
        self._window_s_override = window_s
        self._lockout_s_override = lockout_s
        self._lock = threading.Lock()
        self._failures: dict[str, deque[float]] = {}
        self._locked_until: dict[str, float] = {}
        self._lockout_strikes: dict[str, int] = {}

    _LOOPBACK_IPS = frozenset({"127.0.0.1", "::1", "localhost"})
    _MAX_TRACKED_KEYS = 2048

    def _prune_locked(self, now: float, win_s: int) -> None:
        if len(self._failures) <= self._MAX_TRACKED_KEYS and len(self._locked_until) <= self._MAX_TRACKED_KEYS:
            return
        for key in list(self._locked_until.keys()):
            if self._locked_until[key] <= now:
                self._locked_until.pop(key, None)
        for key in list(self._failures.keys()):
            q = self._failures[key]
            while q and (now - q[0]) > win_s:
                q.popleft()
            if not q:
                self._failures.pop(key, None)
                if key not in self._locked_until:
                    self._lockout_strikes.pop(key, None)

    def _limits(self) -> tuple[int, int, int]:
        cfg = get_app_config().auth
        max_att = self._max_attempts_override if self._max_attempts_override is not None else max(1, int(cfg.login_max_attempts))
        win_s = self._window_s_override if self._window_s_override is not None else max(10, int(cfg.login_window_s))
        lock_s = self._lockout_s_override if self._lockout_s_override is not None else max(10, int(cfg.login_lockout_s))
        return max_att, win_s, lock_s

    @staticmethod
    def _keys(ip: str, username: str) -> tuple[str, str, str]:
        clean_ip = (ip or "unknown").strip() or "unknown"
        clean_user = (username or "").strip().lower()
        return f"acct:{clean_ip}:{clean_user}", f"ip:{clean_ip}", f"user:{clean_user}"

    def check(self, ip: str, username: str) -> tuple[bool, int]:
        """返回 (是否放行, 剩余锁定秒数)。本机/frp 回环地址不触发全局 IP 锁定，避免扫描器误锁真实账号。"""
        now = time.monotonic()
        clean_ip = (ip or "unknown").strip().lower() or "unknown"
        acct_key, ip_key, user_key = self._keys(ip, username)
        check_keys: list[str] = [acct_key]
        if clean_ip not in self._LOOPBACK_IPS:
            check_keys.append(ip_key)
        if username.strip():
            check_keys.append(user_key)
        with self._lock:
            for key in check_keys:
                until = self._locked_until.get(key, 0.0)
                if until > now:
                    return False, max(1, int(round(until - now)))
                if until:
                    self._locked_until.pop(key, None)
        return True, 0

    def record_failure(self, ip: str, username: str) -> tuple[bool, int]:
        """记录一次失败（含指数退避锁定升级）；锁定返回 (True, 锁定秒数)，否则返回 (False, 剩余尝试次数)。"""
        now = time.monotonic()
        max_att, win_s, lock_s = self._limits()
        ip_max_att = max(max_att * 3, 15)
        user_max_att = max(max_att * 3, 15)
        clean_ip = (ip or "unknown").strip().lower() or "unknown"
        acct_key, ip_key, user_key = self._keys(ip, username)
        tracked: list[tuple[str, int]] = [(acct_key, max_att)]
        if clean_ip not in self._LOOPBACK_IPS:
            tracked.append((ip_key, ip_max_att))
        if username.strip():
            tracked.append((user_key, user_max_att))
        with self._lock:
            self._prune_locked(now, win_s)
            locked = False
            applied_lock_s = lock_s
            for key, limit in tracked:
                q = self._failures.setdefault(key, deque())
                while q and (now - q[0]) > win_s:
                    q.popleft()
                q.append(now)
                if len(q) >= limit:
                    strikes = self._lockout_strikes.get(key, 0) + 1
                    self._lockout_strikes[key] = strikes
                    # 连续锁定指数退避：1x -> 2x -> 6x（上限 30 分钟），成功登录后清零
                    mult = 1 if strikes == 1 else (2 if strikes == 2 else 6)
                    dur = min(1800, lock_s * mult)
                    self._locked_until[key] = max(self._locked_until.get(key, 0.0), now + dur)
                    applied_lock_s = max(applied_lock_s, dur)
                    q.clear()
                    locked = True
            if locked:
                return True, applied_lock_s
            remaining = max(0, max_att - len(self._failures.get(acct_key, ())))
            return False, remaining

    def failure_delay_s(self, ip: str, username: str) -> float:
        """按当前失败次数返回渐进减速延迟（0.35s~1.6s），拖慢脚本爆破但不影响正常输入体验。"""
        acct_key, _, _ = self._keys(ip, username)
        with self._lock:
            fails = len(self._failures.get(acct_key, ()))
        if fails <= 1:
            return 0.35
        if fails == 2:
            return 0.70
        if fails == 3:
            return 1.10
        return 1.60

    def record_success(self, ip: str, username: str) -> None:
        acct_key, _, user_key = self._keys(ip, username)
        with self._lock:
            self._failures.pop(acct_key, None)
            self._locked_until.pop(acct_key, None)
            self._lockout_strikes.pop(acct_key, None)
            if username.strip():
                self._failures.pop(user_key, None)
                self._locked_until.pop(user_key, None)
                self._lockout_strikes.pop(user_key, None)

    def reset(self) -> None:
        with self._lock:
            self._failures.clear()
            self._locked_until.clear()
            self._lockout_strikes.clear()


login_rate_limiter = LoginRateLimiter()
