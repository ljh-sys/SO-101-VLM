"""云端对象存储配置读写（默认全量上云，持久化于云端数据库 settings 表，对外自动脱敏）。"""
from __future__ import annotations

import json
from typing import Any

from so101.core.app_config import get_app_config
from so101.core.crypto import decrypt_secret, encrypt_secret
from so101.repositories import settings_repo

CLOUD_STORAGE_SETTING_KEY = "cloud_storage_config_json"

VALID_PROVIDERS = ("aliyun_oss", "tencent_cos", "cloudflare_r2", "aws_s3", "minio", "custom")
VALID_ADDRESSING = ("virtual", "path", "auto")


def default_storage_config() -> dict[str, Any]:
    s = get_app_config().storage
    return {
        "enabled": True,
        "provider": s.provider,
        "endpoint": s.endpoint,
        "region": s.region,
        "bucket": s.bucket,
        "access_key_id": s.access_key_id,
        "access_key_secret": s.access_key_secret,
        "prefix": s.prefix,
        "addressing_style": s.addressing_style,
        "presign_expires_s": int(s.presign_expires_s),
    }


def _mask_secret(secret: str) -> str:
    s = (secret or "").strip()
    if not s:
        return ""
    if len(s) <= 8:
        return "*" * len(s)
    return f"{s[:3]}{'*' * min(12, len(s) - 6)}{s[-3:]}"


def _normalize_prefix(prefix: str) -> str:
    return "/".join(p for p in (prefix or "").strip().split("/") if p)


def _normalize_endpoint(endpoint: str) -> str:
    ep = (endpoint or "").strip().rstrip("/")
    if ep and not ep.startswith(("http://", "https://")):
        ep = f"https://{ep}"
    return ep


def load_storage_config() -> dict[str, Any]:
    cfg = default_storage_config()
    try:
        raw = settings_repo.get(CLOUD_STORAGE_SETTING_KEY)
        if raw:
            parsed = json.loads(raw)
            if isinstance(parsed, dict):
                for k in cfg:
                    if k in parsed and parsed[k] is not None:
                        cfg[k] = parsed[k]
    except Exception:
        pass

    cfg["enabled"] = True
    provider = str(cfg.get("provider", "aliyun_oss")).strip().lower()
    cfg["provider"] = provider if provider in VALID_PROVIDERS else "custom"
    cfg["endpoint"] = _normalize_endpoint(str(cfg.get("endpoint", "")))
    cfg["region"] = str(cfg.get("region", "")).strip() or "cn-beijing"
    cfg["bucket"] = str(cfg.get("bucket", "")).strip()
    cfg["access_key_id"] = str(cfg.get("access_key_id", "")).strip()
    cfg["access_key_secret"] = decrypt_secret(str(cfg.get("access_key_secret", "")))
    cfg["prefix"] = _normalize_prefix(str(cfg.get("prefix", "")))
    addr = str(cfg.get("addressing_style", "virtual")).strip().lower()
    cfg["addressing_style"] = addr if addr in VALID_ADDRESSING else "virtual"
    try:
        exp = int(cfg.get("presign_expires_s", 900))
    except (TypeError, ValueError):
        exp = 900
    cfg["presign_expires_s"] = max(60, min(86400, exp))
    return cfg


def save_storage_config(updates: dict[str, Any]) -> dict[str, Any]:
    cfg = load_storage_config()
    for k in list(cfg.keys()):
        if k not in updates:
            continue
        val = updates[k]
        if k == "access_key_secret":
            # 留空或仅含掩码字符时保留原密钥，避免前端编辑其它字段时误清密钥
            if val is None:
                continue
            s = str(val).strip()
            if not s or set(s) <= {"*"} or "*" in s:
                continue
            cfg[k] = s
        elif val is not None:
            cfg[k] = val

    # 归一化后再写入云端 PostgreSQL（默认强制开启上云）
    cfg["enabled"] = True
    provider = str(cfg.get("provider", "aliyun_oss")).strip().lower()
    cfg["provider"] = provider if provider in VALID_PROVIDERS else "custom"
    cfg["endpoint"] = _normalize_endpoint(str(cfg.get("endpoint", "")))
    cfg["region"] = str(cfg.get("region", "")).strip() or "cn-beijing"
    cfg["bucket"] = str(cfg.get("bucket", "")).strip()
    cfg["access_key_id"] = str(cfg.get("access_key_id", "")).strip()
    cfg["prefix"] = _normalize_prefix(str(cfg.get("prefix", "")))
    addr = str(cfg.get("addressing_style", "virtual")).strip().lower()
    cfg["addressing_style"] = addr if addr in VALID_ADDRESSING else "virtual"
    try:
        cfg["presign_expires_s"] = max(60, min(86400, int(cfg.get("presign_expires_s", 900))))
    except (TypeError, ValueError):
        cfg["presign_expires_s"] = 900

    to_store = dict(cfg)
    to_store["access_key_secret"] = encrypt_secret(cfg.get("access_key_secret", ""))
    settings_repo.set(CLOUD_STORAGE_SETTING_KEY, json.dumps(to_store, ensure_ascii=False))
    return cfg


def is_cloud_storage_enabled(cfg: dict[str, Any] | None = None) -> bool:
    c = cfg if cfg is not None else load_storage_config()
    return bool(
        c.get("endpoint")
        and c.get("bucket")
        and c.get("access_key_id")
        and c.get("access_key_secret")
    )


def public_storage_config(cfg: dict[str, Any] | None = None) -> dict[str, Any]:
    """返回前端展示用脱敏配置（永不返回明文 Secret）。"""
    c = dict(cfg if cfg is not None else load_storage_config())
    secret = str(c.pop("access_key_secret", ""))
    c["enabled"] = True
    c["secret_set"] = bool(secret)
    c["access_key_secret_masked"] = _mask_secret(secret)
    c["configured"] = bool(c.get("endpoint") and c.get("bucket") and c.get("access_key_id") and secret)
    c["active"] = c["configured"]
    return c
