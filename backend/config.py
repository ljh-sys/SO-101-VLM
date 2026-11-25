"""Configuration constants, legacy migration, and SQLite settings helpers."""
from __future__ import annotations

import json
import logging
import re
from pathlib import Path
from typing import Any

import teach

logger = logging.getLogger(__name__)

BACKEND_DIR = Path(__file__).resolve().parent
ROOT = BACKEND_DIR.parent
FRONTEND_DIST = ROOT / "frontend" / "dist"
SETTINGS_PATH = BACKEND_DIR / "settings.json"

CAMERA_DEVICE_RE = re.compile(r"^/dev/video\d+$")
SERIAL_PORT_RE = re.compile(r"^/dev/(?:ttyUSB|ttyACM)\d+$")

DEFAULT_SERIAL_PORT = "/dev/ttyUSB0"
DEFAULT_SERIAL_BAUD = 1_000_000

LLM_DEFAULTS: dict[str, Any] = {
    "provider": "anthropic",
    "model": "claude-sonnet-5-5",
    "base_url": "https://api.anthropic.com",
    "temperature": 0.7,
    "max_tokens": 4096,
    "system_prompt": "你是一个机械臂控制助手,负责理解用户指令并生成动作序列。",
    "enabled": True,
}

LLM_SETTING_KEYS: dict[str, str] = {
    "provider": "llm_provider",
    "model": "llm_model",
    "base_url": "llm_base_url",
    "api_key": "llm_api_key",
    "temperature": "llm_temperature",
    "max_tokens": "llm_max_tokens",
    "system_prompt": "llm_system_prompt",
    "enabled": "llm_enabled",
}


def migrate_legacy_settings() -> None:
    """Migrate legacy settings.json into SQLite on first startup if present."""
    old_root_path = ROOT / "settings.json"
    if old_root_path.is_file() and not SETTINGS_PATH.is_file():
        try:
            old_root_path.replace(SETTINGS_PATH)
        except OSError:
            pass

    if not SETTINGS_PATH.is_file():
        return

    try:
        data = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise TypeError("settings.json 顶层不是对象")
        if teach.get_setting("speed_percent") is None and "speed_percent" in data:
            percent = int(data["speed_percent"])
            if 1 <= percent <= 100:
                teach.set_setting("speed_percent", str(percent))
        if teach.get_setting("serial_port") is None:
            port = data.get("serial_port")
            if isinstance(port, str) and SERIAL_PORT_RE.fullmatch(port):
                teach.set_setting("serial_port", port)
        if teach.get_setting("serial_baud") is None:
            baud = int(data.get("serial_baud", DEFAULT_SERIAL_BAUD))
            if baud > 0:
                teach.set_setting("serial_baud", str(baud))
    except (OSError, ValueError, TypeError) as exc:
        logger.warning("迁移旧配置文件失败: %s", exc)
        return

    try:
        SETTINGS_PATH.replace(SETTINGS_PATH.with_name(SETTINGS_PATH.name + ".migrated"))
    except OSError as exc:
        logger.warning("旧配置文件重命名失败: %s", exc)


def load_settings() -> dict[str, Any]:
    """Load persisted speed and serial settings from SQLite with validation."""
    settings: dict[str, Any] = {
        "speed_percent": 100,
        "serial_port": DEFAULT_SERIAL_PORT,
        "serial_baud": DEFAULT_SERIAL_BAUD,
    }
    percent_raw = teach.get_setting("speed_percent")
    if percent_raw is not None:
        try:
            percent = int(percent_raw)
            if 1 <= percent <= 100:
                settings["speed_percent"] = percent
            else:
                logger.warning("SQLite speed_percent=%s 超出 1-100,使用 100", percent)
        except ValueError:
            logger.warning("SQLite speed_percent 非法: %s", percent_raw)

    port = teach.get_setting("serial_port")
    if port and SERIAL_PORT_RE.fullmatch(port):
        settings["serial_port"] = port
    elif port:
        logger.warning("SQLite serial_port 非法: %s", port)

    baud_raw = teach.get_setting("serial_baud")
    if baud_raw is not None:
        try:
            baud = int(baud_raw)
            if baud > 0:
                settings["serial_baud"] = baud
            else:
                logger.warning("SQLite serial_baud=%s 非法,使用 %s", baud, DEFAULT_SERIAL_BAUD)
        except ValueError:
            logger.warning("SQLite serial_baud 非法: %s", baud_raw)
    return settings


def save_settings(speed_percent: int, serial_port: str, serial_baud: int) -> None:
    """Persist speed and serial settings to SQLite."""
    teach.set_setting("speed_percent", str(speed_percent))
    teach.set_setting("serial_port", serial_port)
    teach.set_setting("serial_baud", str(serial_baud))


def read_llm_config() -> dict[str, Any]:
    """Read normalized LLM configuration from SQLite without exposing the raw API key."""
    def read(name: str) -> str | None:
        return teach.get_setting(LLM_SETTING_KEYS[name])

    provider = read("provider") or LLM_DEFAULTS["provider"]
    model = read("model") or LLM_DEFAULTS["model"]
    base_url = read("base_url") or LLM_DEFAULTS["base_url"]
    system_prompt = read("system_prompt")
    if system_prompt is None:
        system_prompt = LLM_DEFAULTS["system_prompt"]

    try:
        temperature = float(read("temperature") or LLM_DEFAULTS["temperature"])
    except ValueError:
        temperature = float(LLM_DEFAULTS["temperature"])
    temperature = min(2.0, max(0.0, temperature))

    try:
        max_tokens = int(read("max_tokens") or LLM_DEFAULTS["max_tokens"])
    except ValueError:
        max_tokens = int(LLM_DEFAULTS["max_tokens"])
    if max_tokens <= 0:
        max_tokens = int(LLM_DEFAULTS["max_tokens"])

    enabled_raw = read("enabled")
    enabled = LLM_DEFAULTS["enabled"] if enabled_raw is None else enabled_raw == "1"

    return {
        "provider": provider,
        "model": model,
        "base_url": base_url,
        "temperature": temperature,
        "max_tokens": max_tokens,
        "system_prompt": system_prompt,
        "enabled": enabled,
        "api_key_set": bool(read("api_key")),
        "stored": read("provider") is not None,
    }
