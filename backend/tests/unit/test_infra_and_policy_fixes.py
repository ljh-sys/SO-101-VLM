"""基础设施与 ACT 策略闭环修复项单元测试（Issues #3, #5, #6）。"""
from __future__ import annotations

import asyncio
import io
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from boto3.exceptions import Boto3Error, S3UploadFailedError
from botocore.exceptions import ClientError, EndpointConnectionError
from fastapi import UploadFile

from so101.api.routers import policy as policy_router
from so101.core.auth import (
    get_current_user_id,
    get_current_username,
    reset_request_user,
    set_request_user,
)
from so101.hardware.runtime import ArmRuntime
from so101.hardware.servo_bus import ServoReading
from so101.policy.runner import _decode_servo_load
from so101.storage.client import (
    ObjectStorageError,
    S3ObjectStorage,
    _is_retryable_s3_error,
)


def _make_stub_s3() -> S3ObjectStorage:
    s3 = S3ObjectStorage.__new__(S3ObjectStorage)
    s3.bucket = "test-bucket"
    s3.endpoint = "https://cos.example.test"
    s3.region = "ap-beijing"
    s3.prefix = "so101"
    s3.presign_expires_s = 900
    return s3


def test_put_file_retries_transient_s3_upload_failed_and_succeeds(tmp_path: Path) -> None:
    s3 = _make_stub_s3()
    local_file = tmp_path / "episode.mp4"
    local_file.write_bytes(b"mp4-payload")
    attempts = {"n": 0}

    def _upload_file(filename, bucket, key, ExtraArgs=None):
        attempts["n"] += 1
        if attempts["n"] == 1:
            raise S3UploadFailedError("Failed to upload file: Connection reset by peer (SlowDown)")
        return None

    s3._client = SimpleNamespace(upload_file=_upload_file)
    with patch("so101.storage.client.time.sleep", return_value=None):
        key = s3.put_file("datasets/demo/episode.mp4", local_file)

    assert key == "so101/datasets/demo/episode.mp4"
    assert attempts["n"] == 2


def test_put_file_does_not_retry_access_denied_and_wraps_object_storage_error(tmp_path: Path) -> None:
    s3 = _make_stub_s3()
    local_file = tmp_path / "model.safetensors"
    local_file.write_bytes(b"weights")
    attempts = {"n": 0}

    def _upload_file(filename, bucket, key, ExtraArgs=None):
        attempts["n"] += 1
        raise S3UploadFailedError(
            "Failed to upload model.safetensors: An error occurred (AccessDenied) when calling PutObject (403)"
        )

    s3._client = SimpleNamespace(upload_file=_upload_file)
    with patch("so101.storage.client.time.sleep", return_value=None):
        with pytest.raises(ObjectStorageError, match="上传文件失败"):
            s3.put_file("models/act1/model.safetensors", local_file)

    assert attempts["n"] == 1


def test_is_retryable_s3_error_classification_for_boto3_errors() -> None:
    # 明确客户端 4xx / 权限 / 桶错误不重试
    assert not _is_retryable_s3_error(S3UploadFailedError("AccessDenied (403) Forbidden"))
    assert not _is_retryable_s3_error(S3UploadFailedError("InvalidAccessKeyId"))
    assert not _is_retryable_s3_error(S3UploadFailedError("SignatureDoesNotMatch"))
    assert not _is_retryable_s3_error(S3UploadFailedError("NoSuchBucket: missing"))
    assert not _is_retryable_s3_error(S3UploadFailedError("PutObject failed (400) Bad Request"))
    assert not _is_retryable_s3_error(S3UploadFailedError("PutObject failed (404) Not Found"))

    # __cause__ 为 403 ClientError 不重试；为 503 ClientError 或 EndpointConnectionError 应重试
    err_403 = ClientError(
        {"Error": {"Code": "AccessDenied", "Message": "Denied"}, "ResponseMetadata": {"HTTPStatusCode": 403}},
        "PutObject",
    )
    wrapped_403 = S3UploadFailedError("upload failed")
    wrapped_403.__cause__ = err_403
    assert not _is_retryable_s3_error(wrapped_403)

    err_503 = ClientError(
        {"Error": {"Code": "ServiceUnavailable", "Message": "Busy"}, "ResponseMetadata": {"HTTPStatusCode": 503}},
        "PutObject",
    )
    wrapped_503 = S3UploadFailedError("upload failed")
    wrapped_503.__cause__ = err_503
    assert _is_retryable_s3_error(wrapped_503)

    wrapped_net = S3UploadFailedError("upload failed")
    wrapped_net.__context__ = EndpointConnectionError(endpoint_url="https://cos.example.test")
    assert _is_retryable_s3_error(wrapped_net)

    # 瞬时网络 / 超时 / 5xx / SlowDown 应重试
    assert _is_retryable_s3_error(S3UploadFailedError("Failed to upload: RequestTimeout / SlowDown"))
    assert _is_retryable_s3_error(S3UploadFailedError("Failed to upload: HTTP 502 Bad Gateway"))


def test_download_file_wraps_boto3_error_and_cleans_temp(tmp_path: Path) -> None:
    s3 = _make_stub_s3()
    dest = tmp_path / "out.bin"

    def _download_file(bucket, key, filename):
        Path(filename).write_bytes(b"partial")
        raise Boto3Error("transfer interrupted")

    s3._client = SimpleNamespace(download_file=_download_file)
    with pytest.raises(ObjectStorageError, match="下载云端文件失败"):
        s3.download_file("models/m1/out.bin", dest)

    assert not dest.exists()
    assert not dest.with_suffix(".bin.downloading").exists()


def test_poll_servo_with_debounce_includes_load() -> None:
    rt = ArmRuntime.__new__(ArmRuntime)
    rt._comm_err_streak = {}

    class _FakeBus:
        def __init__(self, reading: ServoReading) -> None:
            self._reading = reading

        def read_status(self, sid: int) -> ServoReading:
            return self._reading

    ok_reading = ServoReading(
        id=6,
        position=1520,
        goal=1480,
        temperature=41,
        voltage=11.9,
        speed=12,
        load=1280,
        torque=True,
        moving=False,
        error=None,
    )
    snap_ok = rt._poll_servo_with_debounce(_FakeBus(ok_reading), 6, None)
    assert snap_ok["load"] == 1280
    assert snap_ok["position"] == 1520

    err_reading = ServoReading(
        id=6,
        position=1520,
        goal=1480,
        temperature=41,
        voltage=11.9,
        speed=0,
        load=1420,
        torque=True,
        moving=False,
        error="servo 6: status error 0x20 (过载堵转)",
    )
    snap_err = rt._poll_servo_with_debounce(_FakeBus(err_reading), 6, snap_ok)
    assert snap_err["load"] == 1420
    assert snap_err["error"] == err_reading.error


def test_decode_servo_load_feetech_sign_magnitude() -> None:
    assert _decode_servo_load(1280) == 256
    assert _decode_servo_load(1024) == 0
    assert _decode_servo_load(220) == 220
    assert _decode_servo_load(-150) == 150
    assert _decode_servo_load(None) is None
    assert _decode_servo_load(True) is None
    assert _decode_servo_load(False) is None
    assert _decode_servo_load(float("nan")) is None


def test_upload_policy_uses_threadpool_and_preserves_user_context() -> None:
    async def _run() -> None:
        loop_tid = threading.get_ident()
        observed: dict[str, object] = {}
        concurrent_ticks = {"n": 0}

        def _fake_upload_model_zip(
            zip_path: Path,
            *,
            filename: str = "",
            model_id: str | None = None,
            name: str | None = None,
        ) -> dict[str, object]:
            # 短暂阻塞以验证不会卡住 asyncio 事件循环
            time.sleep(0.05)
            observed["tid"] = threading.get_ident()
            observed["uid"] = get_current_user_id()
            observed["uname"] = get_current_username()
            observed["zip_exists"] = zip_path.is_file()
            observed["zip_bytes"] = zip_path.read_bytes()
            observed["filename"] = filename
            observed["model_id"] = model_id
            observed["name"] = name
            return {"id": model_id or "m_async", "name": name or "m_async"}

        async def _ticker() -> None:
            for _ in range(4):
                await asyncio.sleep(0.01)
                concurrent_ticks["n"] += 1

        upload = UploadFile(file=io.BytesIO(b"PK\x03\x04fake-zip-content"), filename="act_demo.zip")
        tokens = set_request_user("u_alice_99", "alice")
        try:
            with (
                patch.object(policy_router, "upload_model_zip", side_effect=_fake_upload_model_zip),
                patch.object(policy_router.policy_runner, "invalidate_model_cache") as mock_inv,
            ):
                res, _ = await asyncio.gather(
                    policy_router.upload_policy(file=upload, model_id="m_async", name="Async Model"),
                    _ticker(),
                )
        finally:
            reset_request_user(tokens)

        assert res == {"ok": True, "model": {"id": "m_async", "name": "Async Model"}}
        assert observed["tid"] != loop_tid
        assert observed["uid"] == "u_alice_99"
        assert observed["uname"] == "alice"
        assert observed["zip_exists"] is True
        assert observed["zip_bytes"] == b"PK\x03\x04fake-zip-content"
        assert observed["filename"] == "act_demo.zip"
        assert concurrent_ticks["n"] >= 1
        mock_inv.assert_called_once_with("m_async")

    asyncio.run(_run())
