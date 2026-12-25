"""S3 兼容对象存储客户端封装（兼容阿里云 OSS / 腾讯云 COS / R2 / MinIO / AWS S3）。"""
from __future__ import annotations

import logging
import mimetypes
import re
import threading
import time
from pathlib import Path
from typing import Any, Callable, TypeVar

import boto3
from boto3.exceptions import Boto3Error, S3UploadFailedError
from botocore.config import Config as BotoConfig
from botocore.exceptions import BotoCoreError, ClientError

from so101.storage.config import is_cloud_storage_enabled, load_storage_config

logger = logging.getLogger(__name__)


class ObjectStorageError(RuntimeError):
    """云端对象存储访问异常。"""


_DEPTH_VIDEO_KEY_RE = re.compile(
    r"(?:^|/)(?:observation\.images\.wrist_depth|wrist_depth|depth_videos?)(?:/|$)|_depth\.(?:mp4|mkv|avi|mov|webm)$",
    re.IGNORECASE,
)


def is_depth_video_object_key(rel_path: str) -> bool:
    """判断对象路径是否属于禁止上传到云端存储的深度图视频。"""
    clean = "/".join(p for p in str(rel_path or "").replace("\\", "/").split("/") if p)
    return bool(clean and _DEPTH_VIDEO_KEY_RE.search(clean))


def _assert_upload_allowed(rel_path: str) -> None:
    if is_depth_video_object_key(rel_path):
        raise ObjectStorageError(f"已拦截深度图视频上传，禁止向云端对象存储写入深度视频 ({rel_path})")


def _guess_content_type(path: str, explicit: str | None = None) -> str:
    if explicit:
        return explicit
    low = path.lower()
    if low.endswith(".mp4"):
        return "video/mp4"
    if low.endswith(".parquet"):
        return "application/octet-stream"
    if low.endswith(".jsonl"):
        return "application/x-ndjson; charset=utf-8"
    if low.endswith(".json"):
        return "application/json; charset=utf-8"
    if low.endswith(".md") or low.endswith(".txt"):
        return "text/plain; charset=utf-8"
    if low.endswith(".safetensors"):
        return "application/octet-stream"
    guessed, _ = mimetypes.guess_type(path)
    return guessed or "application/octet-stream"


_T = TypeVar("_T")
_RETRY_BACKOFF_S: tuple[float, ...] = (0.8, 2.0, 4.0)


_NON_RETRYABLE_BOTO3_MARKERS: tuple[str, ...] = (
    "accessdenied",
    "access denied",
    "invalidaccesskeyid",
    "signaturedoesnotmatch",
    "nosuchbucket",
    "nosuchkey",
    "invalidbucketname",
    "invalidargument",
    "invalidsecurity",
    "expiredtoken",
    "forbidden",
    "unauthorized",
    "bad request",
    "(400)",
    "(401)",
    "(403)",
    "(404)",
)
_NON_RETRYABLE_HTTP_4XX_RE = re.compile(r"\b(?:http|status)\s*[:=]?\s*(4(?:0[0-79]|1\d|2[0-8]))\b")


def _is_retryable_s3_error(exc: Exception) -> bool:
    if isinstance(exc, ClientError):
        status = int(exc.response.get("ResponseMetadata", {}).get("HTTPStatusCode", 0) or 0)
        code = str(exc.response.get("Error", {}).get("Code", ""))
        return (
            status >= 500
            or status in (408, 429)
            or code in ("InternalError", "ServiceUnavailable", "SlowDown", "RequestTimeout")
        )
    if isinstance(exc, BotoCoreError):
        return True
    if isinstance(exc, (S3UploadFailedError, Boto3Error)):
        for linked in (exc.__cause__, exc.__context__):
            if linked is not None and linked is not exc:
                if isinstance(linked, (ClientError, BotoCoreError, Boto3Error)):
                    return _is_retryable_s3_error(linked)
                if isinstance(linked, (FileNotFoundError, PermissionError, IsADirectoryError)):
                    return False
                if isinstance(linked, (TimeoutError, ConnectionError)):
                    return True
        msg_low = str(exc).lower()
        if any(marker in msg_low for marker in _NON_RETRYABLE_BOTO3_MARKERS):
            return False
        if _NON_RETRYABLE_HTTP_4XX_RE.search(msg_low):
            return False
        return True
    return False


class S3ObjectStorage:
    """线程安全的 S3 兼容对象存储客户端。"""

    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = dict(cfg)
        self.bucket = str(cfg["bucket"]).strip()
        self.endpoint = str(cfg["endpoint"]).strip()
        self.region = str(cfg.get("region") or "cn-beijing").strip()
        self.prefix = str(cfg.get("prefix") or "").strip("/")
        self.presign_expires_s = int(cfg.get("presign_expires_s") or 900)
        addressing = str(cfg.get("addressing_style") or "virtual").strip().lower()
        if addressing not in ("virtual", "path", "auto"):
            addressing = "virtual"

        # 阿里云 OSS / COS / R2 与 boto3 >=1.36 兼容关键配置：
        # 关闭默认强制 CRC32 checksum header，采用 s3v4 + 指定 addressing_style
        boto_cfg = BotoConfig(
            signature_version="s3v4",
            s3={"addressing_style": addressing},
            connect_timeout=10,
            read_timeout=60,
            retries={"max_attempts": 3, "mode": "standard"},
            request_checksum_calculation="when_required",
            response_checksum_validation="when_required",
        )
        self._client = boto3.client(
            "s3",
            endpoint_url=self.endpoint,
            region_name=self.region,
            aws_access_key_id=str(cfg["access_key_id"]).strip(),
            aws_secret_access_key=str(cfg["access_key_secret"]).strip(),
            config=boto_cfg,
        )

    def full_key(self, rel_path: str) -> str:
        clean = "/".join(p for p in str(rel_path).replace("\\", "/").split("/") if p)
        if not clean:
            return self.prefix
        return f"{self.prefix}/{clean}" if self.prefix else clean

    def strip_prefix(self, key: str) -> str:
        if self.prefix and key.startswith(self.prefix + "/"):
            return key[len(self.prefix) + 1 :]
        return key

    def _run_with_retry(
        self,
        op_name: str,
        key: str,
        fn: Callable[[], _T],
        *,
        max_attempts: int = 4,
    ) -> _T:
        attempts = max(1, int(max_attempts))
        last_exc: Exception | None = None
        for idx in range(attempts):
            try:
                return fn()
            except (ClientError, BotoCoreError, Boto3Error) as exc:
                last_exc = exc
                if idx + 1 >= attempts or not _is_retryable_s3_error(exc):
                    raise
                delay = _RETRY_BACKOFF_S[min(idx, len(_RETRY_BACKOFF_S) - 1)]
                logger.warning(
                    "云端存储 %s 瞬时异常 (%s)，第 %d/%d 次重试将在 %.1fs 后执行: %s",
                    op_name,
                    key,
                    idx + 1,
                    attempts - 1,
                    delay,
                    exc,
                )
                time.sleep(delay)
        assert last_exc is not None
        raise last_exc

    def put_bytes(self, rel_path: str, data: bytes, *, content_type: str | None = None) -> str:
        _assert_upload_allowed(rel_path)
        key = self.full_key(rel_path)
        ct = _guess_content_type(rel_path, content_type)
        try:
            self._run_with_retry(
                "put_bytes",
                key,
                lambda: self._client.put_object(Bucket=self.bucket, Key=key, Body=data, ContentType=ct),
            )
            return key
        except (ClientError, BotoCoreError, Boto3Error) as exc:
            raise ObjectStorageError(f"上传对象失败 ({key}): {exc}") from exc

    def put_text(self, rel_path: str, text: str, *, content_type: str | None = None) -> str:
        return self.put_bytes(rel_path, text.encode("utf-8"), content_type=content_type)

    def put_file(self, rel_path: str, local_path: Path, *, content_type: str | None = None) -> str:
        _assert_upload_allowed(rel_path)
        key = self.full_key(rel_path)
        ct = _guess_content_type(rel_path, content_type)
        try:
            self._run_with_retry(
                "put_file",
                key,
                lambda: self._client.upload_file(
                    str(local_path),
                    self.bucket,
                    key,
                    ExtraArgs={"ContentType": ct},
                ),
            )
            return key
        except (ClientError, BotoCoreError, Boto3Error, OSError) as exc:
            raise ObjectStorageError(f"上传文件失败 ({key}): {exc}") from exc

    def get_bytes(self, rel_path: str) -> bytes:
        key = self.full_key(rel_path)
        try:
            resp = self._client.get_object(Bucket=self.bucket, Key=key)
            body = resp["Body"]
            try:
                return body.read()
            finally:
                body.close()
        except ClientError as exc:
            code = str(exc.response.get("Error", {}).get("Code", ""))
            if code in ("NoSuchKey", "404", "NotFound"):
                raise FileNotFoundError(f"云端对象不存在: {key}") from exc
            raise ObjectStorageError(f"读取云端对象失败 ({key}): {exc}") from exc
        except BotoCoreError as exc:
            raise ObjectStorageError(f"读取云端对象失败 ({key}): {exc}") from exc

    def get_text(self, rel_path: str) -> str:
        return self.get_bytes(rel_path).decode("utf-8")

    def download_file(self, rel_path: str, local_path: Path) -> Path:
        key = self.full_key(rel_path)
        local_path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = local_path.with_suffix(local_path.suffix + ".downloading")
        try:
            self._client.download_file(self.bucket, key, str(tmp_path))
            tmp_path.replace(local_path)
            return local_path
        except ClientError as exc:
            tmp_path.unlink(missing_ok=True)
            code = str(exc.response.get("Error", {}).get("Code", ""))
            if code in ("NoSuchKey", "404", "NotFound"):
                raise FileNotFoundError(f"云端对象不存在: {key}") from exc
            raise ObjectStorageError(f"下载云端文件失败 ({key}): {exc}") from exc
        except (BotoCoreError, Boto3Error, OSError) as exc:
            tmp_path.unlink(missing_ok=True)
            raise ObjectStorageError(f"下载云端文件失败 ({key}): {exc}") from exc

    def head(self, rel_path: str) -> dict[str, Any] | None:
        key = self.full_key(rel_path)
        try:
            resp = self._client.head_object(Bucket=self.bucket, Key=key)
            return {
                "key": key,
                "rel_path": rel_path,
                "size": int(resp.get("ContentLength", 0)),
                "etag": str(resp.get("ETag", "")).strip('"'),
                "content_type": str(resp.get("ContentType", "")),
            }
        except ClientError as exc:
            code = str(exc.response.get("Error", {}).get("Code", ""))
            status = int(exc.response.get("ResponseMetadata", {}).get("HTTPStatusCode", 0) or 0)
            if code in ("NoSuchKey", "404", "NotFound") or status == 404:
                return None
            raise ObjectStorageError(f"查询云端对象失败 ({key}): {exc}") from exc
        except BotoCoreError as exc:
            raise ObjectStorageError(f"查询云端对象失败 ({key}): {exc}") from exc

    def exists(self, rel_path: str) -> bool:
        return self.head(rel_path) is not None

    def delete(self, rel_path: str) -> None:
        key = self.full_key(rel_path)
        try:
            self._client.delete_object(Bucket=self.bucket, Key=key)
        except (ClientError, BotoCoreError) as exc:
            raise ObjectStorageError(f"删除云端对象失败 ({key}): {exc}") from exc

    def copy_object(self, src_rel: str, dst_rel: str) -> str:
        src_key = self.full_key(src_rel)
        dst_key = self.full_key(dst_rel)
        try:
            self._run_with_retry(
                "copy_object",
                dst_key,
                lambda: self._client.copy_object(
                    Bucket=self.bucket,
                    Key=dst_key,
                    CopySource={"Bucket": self.bucket, "Key": src_key},
                ),
            )
            return dst_key
        except (ClientError, BotoCoreError, Boto3Error) as exc:
            raise ObjectStorageError(f"复制云端对象失败 ({src_key} -> {dst_key}): {exc}") from exc

    def list_objects(self, rel_prefix: str = "") -> list[dict[str, Any]]:
        prefix = self.full_key(rel_prefix)
        if rel_prefix and not prefix.endswith("/"):
            prefix = prefix + "/"
        items: list[dict[str, Any]] = []
        try:
            paginator = self._client.get_paginator("list_objects_v2")
            for page in paginator.paginate(Bucket=self.bucket, Prefix=prefix):
                for obj in page.get("Contents") or []:
                    key = str(obj["Key"])
                    if key.endswith("/"):
                        continue
                    items.append(
                        {
                            "key": key,
                            "rel_path": self.strip_prefix(key),
                            "size": int(obj.get("Size", 0)),
                            "etag": str(obj.get("ETag", "")).strip('"'),
                        }
                    )
            return items
        except (ClientError, BotoCoreError) as exc:
            raise ObjectStorageError(f"列举云端对象失败 ({prefix}): {exc}") from exc

    def delete_prefix(self, rel_prefix: str) -> int:
        objs = self.list_objects(rel_prefix)
        if not objs:
            return 0
        deleted = 0
        # 逐批删（单次最多 1000 个）；兼容部分 S3 网关不支持批量 MD5 时回退逐条删
        keys = [o["key"] for o in objs]
        for i in range(0, len(keys), 500):
            chunk = keys[i : i + 500]
            try:
                self._client.delete_objects(
                    Bucket=self.bucket,
                    Delete={"Objects": [{"Key": k} for k in chunk], "Quiet": True},
                )
                deleted += len(chunk)
            except Exception:
                for k in chunk:
                    try:
                        self._client.delete_object(Bucket=self.bucket, Key=k)
                        deleted += 1
                    except Exception:
                        pass
        return deleted

    def presign_get_url(
        self,
        rel_path: str,
        *,
        expires_s: int | None = None,
        response_content_type: str | None = None,
        response_content_disposition: str | None = None,
    ) -> str:
        key = self.full_key(rel_path)
        params: dict[str, Any] = {"Bucket": self.bucket, "Key": key}
        if response_content_type:
            params["ResponseContentType"] = response_content_type
        if response_content_disposition:
            params["ResponseContentDisposition"] = response_content_disposition
        try:
            return str(
                self._client.generate_presigned_url(
                    ClientMethod="get_object",
                    Params=params,
                    ExpiresIn=int(expires_s or self.presign_expires_s),
                )
            )
        except (ClientError, BotoCoreError) as exc:
            raise ObjectStorageError(f"生成云端直链失败 ({key}): {exc}") from exc

    def ensure_cors_for_browser(self) -> dict[str, Any]:
        """为存储桶配置只读 GET/HEAD CORS，保证前端 <video> 直连播放顺畅。"""
        cors_rule = {
            "CORSRules": [
                {
                    "AllowedOrigins": ["*"],
                    "AllowedMethods": ["GET", "HEAD"],
                    "AllowedHeaders": ["*"],
                    "ExposeHeaders": ["ETag", "Content-Length", "Content-Range", "Accept-Ranges"],
                    "MaxAgeSeconds": 3600,
                }
            ]
        }
        try:
            self._client.put_bucket_cors(Bucket=self.bucket, CORSConfiguration=cors_rule)
            return {"ok": True}
        except (ClientError, BotoCoreError) as exc:
            logger.warning("配置存储桶 CORS 失败（不影响签名直链基本访问）: %s", exc)
            return {"ok": False, "error": str(exc)}

    def test_connection(self) -> dict[str, Any]:
        t0 = time.perf_counter()
        try:
            self._client.head_bucket(Bucket=self.bucket)
            probe_key = ".so101_healthcheck"
            self.put_bytes(probe_key, b"ok", content_type="text/plain")
            got = self.get_bytes(probe_key)
            self.delete(probe_key)
            if got != b"ok":
                raise ObjectStorageError("读写探针内容不一致")
            latency_ms = int((time.perf_counter() - t0) * 1000)
            return {
                "ok": True,
                "bucket": self.bucket,
                "endpoint": self.endpoint,
                "region": self.region,
                "latency_ms": latency_ms,
                "message": f"云端存储连通正常（{self.bucket} · {latency_ms}ms）",
            }
        except Exception as exc:
            latency_ms = int((time.perf_counter() - t0) * 1000)
            return {
                "ok": False,
                "bucket": self.bucket,
                "endpoint": self.endpoint,
                "region": self.region,
                "latency_ms": latency_ms,
                "error": str(exc),
            }


_CLIENT_LOCK = threading.RLock()
_CACHED_SIG: tuple[Any, ...] | None = None
_CACHED_CLIENT: S3ObjectStorage | None = None


def invalidate_storage_client() -> None:
    global _CACHED_SIG, _CACHED_CLIENT
    with _CLIENT_LOCK:
        _CACHED_SIG = None
        _CACHED_CLIENT = None


def get_object_storage(cfg: dict[str, Any] | None = None) -> S3ObjectStorage | None:
    """获取当前已启用的云端对象存储客户端；未启用时返回 None。"""
    global _CACHED_SIG, _CACHED_CLIENT
    resolved = cfg if cfg is not None else load_storage_config()
    if not is_cloud_storage_enabled(resolved):
        return None
    sig = (
        resolved.get("endpoint"),
        resolved.get("region"),
        resolved.get("bucket"),
        resolved.get("access_key_id"),
        resolved.get("access_key_secret"),
        resolved.get("prefix"),
        resolved.get("addressing_style"),
        resolved.get("presign_expires_s"),
    )
    with _CLIENT_LOCK:
        if _CACHED_CLIENT is not None and _CACHED_SIG == sig:
            return _CACHED_CLIENT
        client = S3ObjectStorage(resolved)
        if cfg is None:
            _CACHED_SIG = sig
            _CACHED_CLIENT = client
        return client
