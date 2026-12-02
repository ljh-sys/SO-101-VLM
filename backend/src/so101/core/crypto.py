"""敏感配置静态加密（Fernet AES-128-CBC + HMAC-SHA256，带 enc:v1: 前缀平滑兼容历史明文）。"""
from __future__ import annotations

import base64
import logging
import os
import threading

from cryptography.fernet import Fernet, InvalidToken
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.kdf.pbkdf2 import PBKDF2HMAC

logger = logging.getLogger(__name__)

ENC_PREFIX = "enc:v1:"
_DERIVE_SALT = b"so101-vlm-secrets-at-rest-v1"
_LOCK = threading.RLock()
_CACHED_KEY_MATERIAL: str | None = None
_CACHED_FERNET: Fernet | None = None


def _get_fernet() -> Fernet:
    global _CACHED_KEY_MATERIAL, _CACHED_FERNET
    with _LOCK:
        from so101.core.app_config import DEFAULT_ENV_FILE, _parse_dotenv
        from so101.core.auth import _get_auth_secret

        dotenv = _parse_dotenv(DEFAULT_ENV_FILE)
        raw_key = (
            os.environ.get("SO101_DATA_KEY")
            or dotenv.get("SO101_DATA_KEY")
            or _get_auth_secret().decode("utf-8")
        ).strip()
        if _CACHED_FERNET is not None and _CACHED_KEY_MATERIAL == raw_key:
            return _CACHED_FERNET
        kdf = PBKDF2HMAC(
            algorithm=hashes.SHA256(),
            length=32,
            salt=_DERIVE_SALT,
            iterations=100_000,
        )
        fernet_key = base64.urlsafe_b64encode(kdf.derive(raw_key.encode("utf-8")))
        _CACHED_FERNET = Fernet(fernet_key)
        _CACHED_KEY_MATERIAL = raw_key
        return _CACHED_FERNET


def is_encrypted_secret(value: str | None) -> bool:
    return bool(value) and str(value).startswith(ENC_PREFIX)


def encrypt_secret(plaintext: str | None) -> str:
    """将明文密钥加密为 enc:v1:... 密文；空值原样返回，已加密密文避免二次加密。"""
    s = (plaintext or "").strip()
    if not s:
        return ""
    if s.startswith(ENC_PREFIX):
        return s
    token = _get_fernet().encrypt(s.encode("utf-8")).decode("ascii")
    return f"{ENC_PREFIX}{token}"


def decrypt_secret(stored: str | None) -> str:
    """解密 enc:v1:... 密文；兼容未迁移的历史明文原样返回。"""
    s = (stored or "").strip()
    if not s:
        return ""
    if not s.startswith(ENC_PREFIX):
        return s
    payload = s[len(ENC_PREFIX) :].encode("ascii")
    try:
        return _get_fernet().decrypt(payload).decode("utf-8")
    except InvalidToken:
        logger.warning("密钥解密失败（可能已更换 SO101_AUTH_SECRET / SO101_DATA_KEY），请重新保存该密钥")
        return ""
    except Exception as exc:
        logger.warning("密钥解密异常: %s", exc)
        return ""
