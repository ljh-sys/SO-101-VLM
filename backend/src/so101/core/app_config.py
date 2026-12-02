"""SO-101-VLM 统一应用配置加载器（YAML + .env + 环境变量分层覆写）。"""
from __future__ import annotations

import logging
import os
import threading
from pathlib import Path
from typing import Any

import yaml
from pydantic import BaseModel, Field

logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_CONFIG_YAML = PROJECT_ROOT / "config" / "config.yaml"
DEFAULT_LOCAL_CONFIG_YAML = PROJECT_ROOT / "config" / "config.local.yaml"
DEFAULT_ENV_FILE = PROJECT_ROOT / ".env"


class AppSection(BaseModel):
    name: str = "SO-101-VLM"
    host: str = "0.0.0.0"
    port: int = 8000
    log_level: str = "info"


class AuthSection(BaseModel):
    token_ttl_days: int = 30
    login_max_attempts: int = 5
    login_window_s: int = 300
    login_lockout_s: int = 300
    register_invite_code: str = ""


class DatabaseSection(BaseModel):
    driver: str = "postgresql"
    url: str = ""


class HardwareSection(BaseModel):
    serial_port: str = ""
    serial_baud: int = 1_000_000
    default_speed_percent: int = 100


class CameraSection(BaseModel):
    default_resolution: str = "640x480"
    default_fps: int = 30
    default_rotation: int = 0


class StorageSection(BaseModel):
    provider: str = "aliyun_oss"
    endpoint: str = "https://oss-cn-beijing.aliyuncs.com"
    region: str = "cn-beijing"
    bucket: str = "so-101-vlm"
    access_key_id: str = ""
    access_key_secret: str = ""
    prefix: str = ""
    addressing_style: str = "virtual"
    presign_expires_s: int = 900


class DatasetSection(BaseModel):
    codebase_version: str = "v2.1"
    fps: int = 30
    default_target_episodes: int = 50
    only_clean_success: bool = True
    auto_return_scan: bool = True
    max_clean_steps: int = 8


class PolicySection(BaseModel):
    default_fps: int = 30
    default_n_action_steps: int = 25
    default_speed_scale: float = 0.85
    default_max_duration_s: float = 20.0
    tmp_cache_dir: str = "/tmp/so101_model_cache"
    max_upload_mb: int = 1024
    max_cache_mb: int = 2048


class LlmSection(BaseModel):
    provider: str = "anthropic"
    model: str = "claude-sonnet-5-5"
    base_url: str = "https://api.anthropic.com"
    temperature: float = 0.7
    max_tokens: int = 4096
    system_prompt: str = "你是一个机械臂控制助手,负责理解用户指令并生成动作序列。"
    enabled: bool = True


class AppConfig(BaseModel):
    app: AppSection = Field(default_factory=AppSection)
    auth: AuthSection = Field(default_factory=AuthSection)
    database: DatabaseSection = Field(default_factory=DatabaseSection)
    hardware: HardwareSection = Field(default_factory=HardwareSection)
    camera: CameraSection = Field(default_factory=CameraSection)
    storage: StorageSection = Field(default_factory=StorageSection)
    dataset: DatasetSection = Field(default_factory=DatasetSection)
    policy: PolicySection = Field(default_factory=PolicySection)
    llm: LlmSection = Field(default_factory=LlmSection)


def _parse_dotenv(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if not path.is_file():
        return values
    try:
        for raw_line in path.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, val = line.split("=", 1)
            key = key.strip()
            val = val.strip()
            if len(val) >= 2 and val[0] == val[-1] and val[0] in ("'", '"'):
                val = val[1:-1]
            if key:
                values[key] = val
    except OSError as exc:
        logger.warning("读取 .env 失败 (%s): %s", path, exc)
    return values


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def _read_yaml_dict(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {}
    try:
        parsed = yaml.safe_load(path.read_text(encoding="utf-8"))
        return parsed if isinstance(parsed, dict) else {}
    except Exception as exc:
        logger.warning("解析 YAML 配置失败 (%s): %s", path, exc)
        return {}


def load_app_config(
    *,
    config_path: Path | None = None,
    local_config_path: Path | None = None,
    env_file: Path | None = None,
    environ: dict[str, str] | None = None,
) -> AppConfig:
    """加载分层配置：默认值 < config.yaml < config.local.yaml < .env < 进程环境变量。"""
    yaml_path = Path(config_path) if config_path is not None else Path(
        os.environ.get("SO101_CONFIG_PATH") or DEFAULT_CONFIG_YAML
    )
    local_path = Path(local_config_path) if local_config_path is not None else DEFAULT_LOCAL_CONFIG_YAML
    dotenv_path = Path(env_file) if env_file is not None else DEFAULT_ENV_FILE

    merged = _deep_merge(_read_yaml_dict(yaml_path), _read_yaml_dict(local_path))

    # 安全边界：禁止通过 config.yaml 注入数据库连接信息，仅允许从 .env / 环境变量读取 SO101_DATABASE_URL
    if "database" in merged:
        logger.warning("已忽略 YAML 中的 database 配置段落，数据库连接信息必须通过 .env 的 SO101_DATABASE_URL 配置")
        merged.pop("database", None)
    if isinstance(merged.get("storage"), dict):
        merged["storage"].pop("enabled", None)
    if isinstance(merged.get("auth"), dict):
        merged["auth"].pop("register_invite_code", None)

    env_map: dict[str, str] = {}
    env_map.update(_parse_dotenv(dotenv_path))
    env_map.update(os.environ if environ is None else environ)

    def _set(section: str, key: str, value: Any) -> None:
        merged.setdefault(section, {})
        if isinstance(merged[section], dict):
            merged[section][key] = value

    env_overrides: list[tuple[str, str, str, Any]] = [
        ("SO101_APP_NAME", "app", "name", str),
        ("SO101_HOST", "app", "host", str),
        ("SO101_PORT", "app", "port", int),
        ("SO101_LOG_LEVEL", "app", "log_level", str),
        ("SO101_AUTH_TOKEN_TTL_DAYS", "auth", "token_ttl_days", int),
        ("SO101_REGISTER_INVITE_CODE", "auth", "register_invite_code", str),
        ("SO101_DATABASE_URL", "database", "url", str),
        ("SO101_SERIAL_PORT", "hardware", "serial_port", str),
        ("SO101_SERIAL_BAUD", "hardware", "serial_baud", int),
        ("SO101_OSS_ENDPOINT", "storage", "endpoint", str),
        ("SO101_OSS_REGION", "storage", "region", str),
        ("SO101_OSS_BUCKET", "storage", "bucket", str),
        ("SO101_OSS_PREFIX", "storage", "prefix", str),
        ("SO101_OSS_ACCESS_KEY_ID", "storage", "access_key_id", str),
        ("SO101_OSS_ACCESS_KEY_SECRET", "storage", "access_key_secret", str),
        ("SO101_MODEL_CACHE_DIR", "policy", "tmp_cache_dir", str),
    ]
    for env_key, section, field, caster in env_overrides:
        raw = env_map.get(env_key)
        if raw is not None and raw != "":
            try:
                _set(section, field, caster(raw))
            except (TypeError, ValueError):
                logger.warning("忽略非法环境变量 %s=%r", env_key, raw)

    return AppConfig.model_validate(merged)


_LOCK = threading.RLock()
_CACHED: AppConfig | None = None


def get_app_config() -> AppConfig:
    global _CACHED
    with _LOCK:
        if _CACHED is None:
            _CACHED = load_app_config()
        return _CACHED


def reload_app_config() -> AppConfig:
    global _CACHED
    with _LOCK:
        _CACHED = load_app_config()
        return _CACHED
