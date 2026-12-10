"""轻量反爬虫、漏洞扫描器拦截与蜜罐探针防爆破模块（完全兼容 frp 穿透与手机/微信浏览器）。"""
from __future__ import annotations

import threading
import time
from collections import deque

# 明确的搜索引擎爬虫、AI 抓取器与自动化漏洞扫描器特征（绝不包含正常手机/微信/桌面浏览器特征）
_BLOCKED_BOT_UA_TOKENS: tuple[str, ...] = (
    # 漏洞与端口扫描器
    "sqlmap",
    "nikto",
    "nmap",
    "masscan",
    "zgrab",
    "nuclei",
    "gobuster",
    "dirbuster",
    "ffuf",
    "wpscan",
    "acunetix",
    "nessus",
    "openvas",
    "burpsuite",
    "havij",
    "metasploit",
    "censys",
    "shodan",
    "fofa",
    "zoomeye",
    # 搜索引擎与通用爬虫
    "baiduspider",
    "googlebot",
    "bingbot",
    "bytespider",
    "sogou",
    "360spider",
    "yisouspider",
    "yandexbot",
    "semrushbot",
    "ahrefsbot",
    "mj12bot",
    "dotbot",
    "petalbot",
    "gptbot",
    "ccbot",
    "claudebot",
    "scrapy",
    "headlesschrome",
    "phantomjs",
)

# 本系统绝不存在的公网常见扫描器探针路径前缀
_SCANNER_PROBE_PREFIXES: tuple[str, ...] = (
    "/.env",
    "/.git",
    "/.svn",
    "/.hg",
    "/.htaccess",
    "/.ds_store",
    "/wp-login",
    "/wp-admin",
    "/wp-content",
    "/wp-includes",
    "/xmlrpc.php",
    "/phpmyadmin",
    "/pma",
    "/actuator",
    "/cgi-bin/",
    "/boaform/",
    "/solr/",
    "/vendor/phpunit",
    "/manager/html",
    "/druid/",
    "/config.json",
    "/backup.sql",
)

_LOOPBACK_IPS = frozenset({"127.0.0.1", "::1", "localhost"})


def is_blocked_bot_ua(user_agent: str | None) -> bool:
    """判断 User-Agent 是否命中明确的爬虫或漏洞扫描器特征（正常浏览器与手机微信永不误杀）。"""
    ua = (user_agent or "").strip().lower()
    if not ua:
        return False
    return any(tok in ua for tok in _BLOCKED_BOT_UA_TOKENS)


def is_scanner_probe_path(path: str | None) -> bool:
    """判断请求路径是否命中公网自动化扫描器的常见敏感探针。"""
    p = (path or "").strip().lower()
    if not p:
        return False
    if p.endswith((".php", ".asp", ".aspx", ".jsp", ".cgi")):
        return True
    return any(p == prefix or p.startswith(prefix + "/") or p.startswith(prefix + ".") for prefix in _SCANNER_PROBE_PREFIXES)


class ScannerGuard:
    """基于滑动窗口的扫描器探针封禁器（frp 回环地址免疫全局封禁，防误伤演示与手机控制）。"""

    def __init__(self, *, max_probes: int = 3, window_s: int = 300, ban_s: int = 600) -> None:
        self._max_probes = max(1, int(max_probes))
        self._window_s = max(10, int(window_s))
        self._ban_s = max(30, int(ban_s))
        self._lock = threading.Lock()
        self._probes: dict[str, deque[float]] = {}
        self._banned_until: dict[str, float] = {}

    @staticmethod
    def _is_loopback(ip: str) -> bool:
        return (ip or "").strip().lower() in _LOOPBACK_IPS

    def _prune_locked(self, now: float) -> None:
        if len(self._probes) <= 2048 and len(self._banned_until) <= 2048:
            return
        for ip in list(self._banned_until.keys()):
            if self._banned_until[ip] <= now:
                self._banned_until.pop(ip, None)
        for ip in list(self._probes.keys()):
            q = self._probes[ip]
            while q and (now - q[0]) > self._window_s:
                q.popleft()
            if not q:
                self._probes.pop(ip, None)

    def is_banned(self, ip: str) -> bool:
        clean = (ip or "").strip().lower()
        if not clean or clean == "unknown" or self._is_loopback(clean):
            return False
        now = time.monotonic()
        with self._lock:
            until = self._banned_until.get(clean, 0.0)
            if until > now:
                return True
            if until:
                self._banned_until.pop(clean, None)
        return False

    def record_probe(self, ip: str) -> bool:
        """记录一次恶意探针；非回环地址累计超限则临时封禁并返回 True。"""
        clean = (ip or "").strip().lower()
        if not clean or clean == "unknown" or self._is_loopback(clean):
            return False
        now = time.monotonic()
        with self._lock:
            self._prune_locked(now)
            q = self._probes.setdefault(clean, deque())
            while q and (now - q[0]) > self._window_s:
                q.popleft()
            q.append(now)
            if len(q) >= self._max_probes:
                self._banned_until[clean] = now + self._ban_s
                q.clear()
                return True
        return False

    def reset(self) -> None:
        with self._lock:
            self._probes.clear()
            self._banned_until.clear()


scanner_guard = ScannerGuard()
