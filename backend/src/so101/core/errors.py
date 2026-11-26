"""应用异常与 HTTP 状态码映射。"""
from __future__ import annotations


class AppError(Exception):
    status_code = 500

    def __init__(self, detail: str, status_code: int | None = None) -> None:
        super().__init__(detail)
        self.detail = detail
        if status_code is not None:
            self.status_code = status_code


class ConfigurationError(AppError):
    status_code = 400


class NotConnectedError(AppError):
    status_code = 409


class ServoFaultError(AppError):
    status_code = 502
