"""S3 兼容云端对象存储模块（支持阿里云 OSS / 腾讯云 COS / Cloudflare R2 / MinIO / AWS S3）。"""
from __future__ import annotations

from so101.storage.client import (
    ObjectStorageError,
    S3ObjectStorage,
    get_object_storage,
    invalidate_storage_client,
)
from so101.storage.config import (
    CLOUD_STORAGE_SETTING_KEY,
    default_storage_config,
    is_cloud_storage_enabled,
    load_storage_config,
    public_storage_config,
    save_storage_config,
)

__all__ = [
    "CLOUD_STORAGE_SETTING_KEY",
    "ObjectStorageError",
    "S3ObjectStorage",
    "default_storage_config",
    "get_object_storage",
    "invalidate_storage_client",
    "is_cloud_storage_enabled",
    "load_storage_config",
    "public_storage_config",
    "save_storage_config",
]
