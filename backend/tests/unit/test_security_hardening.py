"""网络安全加固与 frp / 移动端浏览器兼容性回归测试。"""
from __future__ import annotations

import stat
import zipfile
from pathlib import Path
from types import SimpleNamespace

import pytest

from so101.api.app import create_app
from so101.api.routers.auth import _client_ip, _is_https_request
from so101.core.auth import LoginRateLimiter, is_allowed_ws_origin
from so101.integrations.llm import validate_llm_endpoint_url
from so101.policy.registry import upload_model_zip


def test_ws_origin_allows_frp_and_mobile_but_blocks_cswsh() -> None:
    """WebSocket 同源校验完全兼容 frp TCP/HTTP 穿透与手机默认端口差异，同时阻断跨站劫持。"""
    # 1. frp TCP 穿透（如手机访问 http://123.57.62.14:8000）
    assert is_allowed_ws_origin({"host": "123.57.62.14:8000", "origin": "http://123.57.62.14:8000"}) is True
    # 2. frp HTTP 代理 + host_header_rewrite（通过 X-Forwarded-Host 匹配）
    assert (
        is_allowed_ws_origin(
            {
                "host": "127.0.0.1:8000",
                "x-forwarded-host": "demo.so101.example",
                "origin": "https://demo.so101.example:443",
            }
        )
        is True
    )
    # 3. 手机/微信浏览器携带或省略默认 :80 端口
    assert is_allowed_ws_origin({"host": "123.57.62.14", "origin": "http://123.57.62.14:80"}) is True
    # 3b. 本地 Vite 开发服务器（localhost:5173 代理到 127.0.0.1:8000）调试放行
    assert is_allowed_ws_origin({"host": "127.0.0.1:8000", "origin": "http://localhost:5173"}) is True
    from so101.core.auth import _get_local_hostnames
    local_ips = [ip for ip in _get_local_hostnames() if ip not in ("127.0.0.1", "::1", "localhost")]
    if local_ips:
        assert is_allowed_ws_origin({"host": "127.0.0.1:8000", "origin": f"http://{local_ips[0]}:5173"}) is True
    assert is_allowed_ws_origin({"host": "127.0.0.1:8000", "origin": "http://203.0.113.99:5173"}) is False
    # 4. 非浏览器客户端无 Origin
    assert is_allowed_ws_origin({"host": "127.0.0.1:8000"}) is True
    # 5. 跨站恶意网页发起 CSWSH 劫持必须拦截
    assert is_allowed_ws_origin({"host": "123.57.62.14:8000", "origin": "https://evil.example"}) is False
    assert is_allowed_ws_origin({"host": "127.0.0.1:8000", "origin": "javascript:alert(1)"}) is False


def test_proxy_headers_only_trusted_from_loopback_and_per_user_rate_limit() -> None:
    """非本机反代来源的 X-Forwarded-For/Proto 不被采信；跨 IP 轮换爆破同一账号也会被拦截。"""
    fake_direct = SimpleNamespace(
        client=SimpleNamespace(host="203.0.113.5"),
        headers={"x-forwarded-for": "1.2.3.4", "x-forwarded-proto": "https"},
        url=SimpleNamespace(scheme="http"),
    )
    assert _client_ip(fake_direct) == "203.0.113.5"
    assert _is_https_request(fake_direct) is False

    fake_proxy = SimpleNamespace(
        client=SimpleNamespace(host="127.0.0.1"),
        headers={"x-forwarded-for": "198.51.100.9, 127.0.0.1", "x-forwarded-proto": "https"},
        url=SimpleNamespace(scheme="http"),
    )
    assert _client_ip(fake_proxy) == "198.51.100.9"
    assert _is_https_request(fake_proxy) is True

    limiter = LoginRateLimiter(max_attempts=5, window_s=300, lockout_s=120)
    locked = False
    for idx in range(15):
        locked, _ = limiter.record_failure(f"10.0.0.{idx + 1}", "vlm123")
    assert locked is True
    ok, retry_after = limiter.check("10.0.9.99", "vlm123")
    assert ok is False and retry_after > 0
    limiter.record_success("10.0.9.99", "vlm123")
    assert limiter.check("10.0.9.99", "vlm123")[0] is True


def test_llm_endpoint_ssrf_blocks_file_and_cloud_metadata_but_allows_lan_and_public() -> None:
    """SSRF 防护阻断非 http(s) 与云主机元数据，但完整保留公网网关与本地/局域网 Ollama/vLLM。"""
    assert validate_llm_endpoint_url("https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions").startswith("https://")
    assert validate_llm_endpoint_url("http://127.0.0.1:11434/v1/chat/completions").startswith("http://")
    assert validate_llm_endpoint_url("http://192.168.1.50:8000/v1/models").startswith("http://")

    for bad_url in (
        "file:///etc/passwd",
        "http://169.254.169.254/latest/meta-data/",
        "http://100.100.100.200/latest/meta-data/",
        "http://metadata.google.internal/computeMetadata/v1/",
        "ftp://example.com/v1/models",
    ):
        with pytest.raises(ValueError):
            validate_llm_endpoint_url(bad_url)


def test_upload_model_zip_rejects_symlinks_and_path_traversal(tmp_path: Path) -> None:
    """策略 .zip 上传严格拒绝符号链接与路径穿越条目。"""
    sym_zip = tmp_path / "sym.zip"
    with zipfile.ZipFile(sym_zip, "w") as zf:
        zi = zipfile.ZipInfo("config.json")
        zi.external_attr = (stat.S_IFLNK | 0o777) << 16
        zf.writestr(zi, "/etc/passwd")
    with pytest.raises(ValueError, match="符号链接"):
        upload_model_zip(sym_zip, filename="sym.zip")

    trav_zip = tmp_path / "trav.zip"
    with zipfile.ZipFile(trav_zip, "w") as zf:
        zf.writestr("../escape.txt", "boom")
    with pytest.raises(ValueError, match="路径穿越"):
        upload_model_zip(trav_zip, filename="trav.zip")


def test_app_hides_docs_by_default_and_allows_env_opt_in(monkeypatch) -> None:
    """默认关闭未鉴权 /docs 与 /openapi.json，设置 SO101_ENABLE_DOCS=1 可随时开启。"""
    monkeypatch.delenv("SO101_ENABLE_DOCS", raising=False)
    app_default = create_app()
    assert app_default.docs_url is None
    assert app_default.openapi_url is None

    monkeypatch.setenv("SO101_ENABLE_DOCS", "1")
    app_dev = create_app()
    assert app_dev.docs_url == "/docs"
    assert app_dev.openapi_url == "/openapi.json"


def test_anti_crawler_blocks_scanners_and_spiders_without_touching_mobile_or_frp() -> None:
    """反爬虫精准拦截扫描器与搜索引擎爬虫，绝不误伤手机/微信浏览器与 frp 回环演示。"""
    from so101.core.anti_abuse import ScannerGuard, is_blocked_bot_ua, is_scanner_probe_path

    # 1. 合法桌面/手机/微信浏览器全部放行
    good_uas = [
        "Mozilla/5.0 (iPhone; CPU iPhone OS 17_4 like Mac OS X) AppleWebKit/605.1.15 Mobile/15E148 MicroMessenger/8.0.48",
        "Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 Chrome/125.0.0.0 Mobile Safari/537.36",
        "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 Chrome/126.0.0.0 Safari/537.36",
        "",
    ]
    for ua in good_uas:
        assert is_blocked_bot_ua(ua) is False, f"合法浏览器被误杀: {ua}"

    # 2. 扫描器与爬虫全部拦截
    bad_uas = [
        "sqlmap/1.8.4#stable",
        "Mozilla/5.0 (compatible; Baiduspider/2.0; +http://www.baidu.com/search/spider.html)",
        "Mozilla/5.0 (compatible; Googlebot/2.1)",
        "GPTBot/1.0",
        "Nuclei - Open-source project",
        "Scrapy/2.11",
    ]
    for ua in bad_uas:
        assert is_blocked_bot_ua(ua) is True, f"扫描器/爬虫未拦截: {ua}"

    # 3. 合法路径放行，常见漏洞探针拦截
    for ok_path in ("/", "/login", "/agent", "/api/auth/login", "/api/camera/stream", "/robot/so101-meshes.bin"):
        assert is_scanner_probe_path(ok_path) is False
    for bad_path in ("/.env", "/.git/config", "/wp-login.php", "/phpmyadmin/index.php", "/actuator/env", "/admin.php"):
        assert is_scanner_probe_path(bad_path) is True

    # 4. ScannerGuard：公网扫描 IP 连续 3 次探针即封禁，但 frp 本机回环 127.0.0.1 永不误封
    guard = ScannerGuard(max_probes=3, window_s=300, ban_s=600)
    assert guard.record_probe("198.51.100.77") is False
    assert guard.record_probe("198.51.100.77") is False
    assert guard.record_probe("198.51.100.77") is True
    assert guard.is_banned("198.51.100.77") is True

    for _ in range(10):
        assert guard.record_probe("127.0.0.1") is False
    assert guard.is_banned("127.0.0.1") is False


def test_bruteforce_exponential_backoff_and_frp_loopback_isolation() -> None:
    """密码爆破触发指数退避锁定（1x -> 2x -> 6x），且 frp 回环下撞库其他账号绝不误锁真实账号。"""
    limiter = LoginRateLimiter(max_attempts=3, window_s=300, lockout_s=100)

    # 1. frp TCP 模式下，扫描器通过 127.0.0.1 暴力试探 20 个随机账号，不得锁死真实账号 vlm123
    for i in range(20):
        limiter.record_failure("127.0.0.1", f"admin_{i}")
    assert limiter.check("127.0.0.1", "vlm123") == (True, 0)

    # 2. 针对同一账号连续触发多轮锁定，锁定时长指数递增：100s -> 200s -> 600s
    _, dur1 = None, 0
    for _ in range(3):
        locked, dur1 = limiter.record_failure("198.51.100.5", "target_u")
    assert locked is True and dur1 == 100
    assert limiter.failure_delay_s("198.51.100.5", "other_u") == 0.35

    # 模拟解锁后再爆破一轮 -> 2x (200s)
    limiter._locked_until.clear()
    for _ in range(3):
        locked, dur2 = limiter.record_failure("198.51.100.5", "target_u")
    assert locked is True and dur2 == 200

    # 第三轮 -> 6x (600s)
    limiter._locked_until.clear()
    for _ in range(3):
        locked, dur3 = limiter.record_failure("198.51.100.5", "target_u")
    assert locked is True and dur3 == 600

    # 登录成功后全部清零
    limiter.record_success("198.51.100.5", "target_u")
    assert limiter.check("198.51.100.5", "target_u") == (True, 0)

