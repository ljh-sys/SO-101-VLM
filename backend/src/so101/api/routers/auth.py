"""账号注册、登录、退出、踢出全部设备、资料与密码修改路由（一账号代表一套设备）。"""
from __future__ import annotations

import hmac
import logging
import time
from typing import Any

from fastapi import APIRouter, HTTPException, Request, Response
from pydantic import BaseModel, Field

from so101 import kinematics
from so101.core import config
from so101.agent.state import state as agent_state
from so101.core.app_config import get_app_config
from so101.core.auth import (
    AUTH_COOKIE_NAME,
    create_access_token,
    get_cookie_max_age_seconds,
    get_current_user_id,
    login_rate_limiter,
    reset_request_user,
    set_active_operator,
    set_request_user,
    verify_token_for_user,
)
from so101.hardware.runtime import runtime
from so101.policy.runner import policy_runner
from so101.repositories import database, user_repo
from so101.storage import invalidate_storage_client

logger = logging.getLogger(__name__)

router = APIRouter(prefix="/api/auth", tags=["auth"])


class LoginRequest(BaseModel):
    username: str = Field(..., min_length=1, max_length=64)
    password: str = Field(..., min_length=1, max_length=128)


class RegisterRequest(BaseModel):
    username: str = Field(..., min_length=3, max_length=32)
    password: str = Field(..., min_length=6, max_length=128)
    display_name: str = Field(default="", max_length=64)
    device_label: str = Field(default="", max_length=64)
    invite_code: str = Field(default="", max_length=128)


class UpdateProfileRequest(BaseModel):
    display_name: str | None = Field(default=None, max_length=64)
    device_label: str | None = Field(default=None, max_length=64)


class ChangePasswordRequest(BaseModel):
    old_password: str = Field(..., min_length=1, max_length=128)
    new_password: str = Field(..., min_length=6, max_length=128)


class ManageCreateUserRequest(BaseModel):
    username: str = Field(..., min_length=3, max_length=32)
    password: str = Field(..., min_length=6, max_length=128)
    display_name: str = Field(default="", max_length=64)
    device_label: str = Field(default="", max_length=64)


class ManageUpdateUserRequest(BaseModel):
    username: str | None = Field(default=None, min_length=3, max_length=32)
    display_name: str | None = Field(default=None, max_length=64)
    device_label: str | None = Field(default=None, max_length=64)
    password: str | None = Field(default=None, max_length=128)


_TRUSTED_PROXY_HOSTS = frozenset({"127.0.0.1", "::1", "localhost"})


def _is_trusted_proxy_peer(request: Request) -> bool:
    peer = (request.client.host if request.client else "").strip().lower()
    return peer in _TRUSTED_PROXY_HOSTS


def _client_ip(request: Request) -> str:
    if _is_trusted_proxy_peer(request):
        fwd = (request.headers.get("x-forwarded-for") or "").split(",")[0].strip()
        if fwd:
            return fwd
    return request.client.host if request.client else "unknown"


def _is_https_request(request: Request) -> bool:
    if _is_trusted_proxy_peer(request):
        proto = (request.headers.get("x-forwarded-proto") or "").split(",")[0].strip().lower()
        if proto == "https":
            return True
    return request.url.scheme == "https"


def _extract_token(request: Request) -> str:
    auth_header = request.headers.get("authorization") or ""
    if auth_header.lower().startswith("bearer "):
        return auth_header[7:].strip()
    return (request.cookies.get(AUTH_COOKIE_NAME) or "").strip()


def _activate_account_runtime(user: dict[str, Any]) -> None:
    """切换当前操作账号后，刷新运行时配置缓存并清理空闲内存会话状态（防跨账号残留）。"""
    uid = str(user["id"])
    uname = str(user["username"])
    set_active_operator(uid, uname)
    agent_state.clear_if_idle_for_other_user(uid)
    tokens = set_request_user(uid, uname)
    try:
        invalidate_storage_client()
        policy_runner.invalidate_model_cache()
        try:
            kinematics.refresh_arm_calib()
        except Exception:
            pass
        try:
            persisted = config.load_settings()
            with runtime.lock:
                runtime.state["speed_percent"] = persisted["speed_percent"]
                runtime.state["serial_port"] = persisted["serial_port"]
                runtime.state["serial_baud"] = persisted["serial_baud"]
        except Exception as exc:
            logger.warning("加载账号 %s 硬件配置失败: %s", uname, exc)
    finally:
        reset_request_user(tokens)


def _set_auth_cookie(request: Request, response: Response, token: str) -> None:
    response.set_cookie(
        key=AUTH_COOKIE_NAME,
        value=token,
        max_age=get_cookie_max_age_seconds(),
        httponly=True,
        secure=_is_https_request(request),
        samesite="lax",
        path="/",
    )


@router.get("/status")
def auth_status(request: Request) -> dict[str, Any]:
    token = _extract_token(request)
    _, user = verify_token_for_user(token, user_repo, use_cache=True)
    return {
        "ok": True,
        "authenticated": user is not None,
        "user": user,
        "db_driver": database.driver_name,
        "token_ttl_days": int(get_app_config().auth.token_ttl_days),
        "invite_required": bool(get_app_config().auth.register_invite_code.strip()),
    }


@router.post("/login")
def login(req: LoginRequest, request: Request, response: Response) -> dict[str, Any]:
    ip = _client_ip(request)
    allowed, retry_after = login_rate_limiter.check(ip, req.username)
    if not allowed:
        raise HTTPException(
            status_code=429,
            detail=f"登录失败次数过多，请 {retry_after} 秒后再试",
            headers={"Retry-After": str(retry_after)},
        )

    user = user_repo.authenticate(req.username, req.password)
    if user is None:
        locked, info = login_rate_limiter.record_failure(ip, req.username)
        time.sleep(login_rate_limiter.failure_delay_s(ip, req.username))
        if locked:
            raise HTTPException(
                status_code=429,
                detail=f"账号或密码连续错误，已临时锁定 {info} 秒",
                headers={"Retry-After": str(info)},
            )
        hint = f"（还可重试 {info} 次）" if info <= 2 else ""
        raise HTTPException(status_code=401, detail=f"账号或密码错误{hint}")

    login_rate_limiter.record_success(ip, req.username)
    token = create_access_token(
        user["id"],
        user["username"],
        token_version=int(user.get("token_version") or 1),
    )
    _set_auth_cookie(request, response, token)
    _activate_account_runtime(user)
    return {"ok": True, "token": token, "user": user}


@router.post("/register")
def register(req: RegisterRequest, request: Request, response: Response) -> dict[str, Any]:
    ip = _client_ip(request)
    allowed, retry_after = login_rate_limiter.check(ip, req.username)
    if not allowed:
        raise HTTPException(
            status_code=429,
            detail=f"操作过于频繁，请 {retry_after} 秒后再试",
            headers={"Retry-After": str(retry_after)},
        )

    required_code = get_app_config().auth.register_invite_code.strip()
    if required_code and not hmac.compare_digest(req.invite_code.strip(), required_code):
        login_rate_limiter.record_failure(ip, req.username)
        raise HTTPException(status_code=403, detail="注册邀请码不正确")

    try:
        user = user_repo.create_user(
            username=req.username,
            password=req.password,
            display_name=req.display_name,
            device_label=req.device_label,
        )
    except FileExistsError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc

    token = create_access_token(
        user["id"],
        user["username"],
        token_version=int(user.get("token_version") or 1),
    )
    _set_auth_cookie(request, response, token)
    _activate_account_runtime(user)
    return {"ok": True, "token": token, "user": user}


@router.post("/logout")
def logout(response: Response) -> dict[str, Any]:
    response.delete_cookie(key=AUTH_COOKIE_NAME, path="/")
    return {"ok": True}


@router.post("/logout-all")
def logout_all_devices(response: Response) -> dict[str, Any]:
    """递增服务端 token_version，立即强制吊销当前账号在全部设备上的已登录 Token。"""
    uid = get_current_user_id()
    try:
        user_repo.bump_token_version(uid)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    response.delete_cookie(key=AUTH_COOKIE_NAME, path="/")
    return {"ok": True, "message": "已强制下线全部设备，请重新登录"}


@router.get("/me")
def get_me() -> dict[str, Any]:
    user = user_repo.get_by_id(get_current_user_id(), use_cache=True)
    if user is None:
        raise HTTPException(status_code=401, detail="账号不存在或已失效")
    return {"ok": True, "user": user, "db_driver": database.driver_name}


@router.put("/profile")
def update_profile(req: UpdateProfileRequest) -> dict[str, Any]:
    try:
        user = user_repo.update_profile(
            get_current_user_id(),
            display_name=req.display_name,
            device_label=req.device_label,
        )
        return {"ok": True, "user": user}
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


@router.post("/password")
def change_password(req: ChangePasswordRequest, request: Request, response: Response) -> dict[str, Any]:
    uid = get_current_user_id()
    ip = _client_ip(request)
    pwd_key = f"pwd:{uid}"
    allowed, retry_after = login_rate_limiter.check(ip, pwd_key)
    if not allowed:
        raise HTTPException(
            status_code=429,
            detail=f"原密码校验失败次数过多，请 {retry_after} 秒后再试",
            headers={"Retry-After": str(retry_after)},
        )
    try:
        new_ver = user_repo.change_password(
            uid,
            old_password=req.old_password,
            new_password=req.new_password,
        )
        login_rate_limiter.record_success(ip, pwd_key)
        user = user_repo.get_by_id(uid)
        if user is not None:
            fresh_token = create_access_token(user["id"], user["username"], token_version=new_ver)
            _set_auth_cookie(request, response, fresh_token)
        return {"ok": True, "message": "密码修改成功，其他设备的旧登录态已自动失效"}
    except ValueError as exc:
        locked, info = login_rate_limiter.record_failure(ip, pwd_key)
        if locked:
            raise HTTPException(
                status_code=429,
                detail=f"原密码连续错误，已临时锁定 {info} 秒",
                headers={"Retry-After": str(info)},
            ) from exc
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


def _require_current_user() -> dict[str, Any]:
    uid = get_current_user_id()
    current = user_repo.get_by_id(uid, use_cache=False)
    if current is None:
        raise HTTPException(status_code=401, detail="账号不存在或已失效")
    return current


@router.get("/users")
def list_accounts(q: str = "") -> dict[str, Any]:
    """查看全部设备账号及统计（所有已登录账号均可访问）。"""
    current = _require_current_user()
    items = user_repo.list_users_with_stats(keyword=q)
    for item in items:
        item["is_current"] = item["id"] == current["id"]
    return {"ok": True, "users": items, "total": len(items)}


@router.post("/users")
def create_account(req: ManageCreateUserRequest) -> dict[str, Any]:
    """新增设备账号。"""
    _require_current_user()
    try:
        created = user_repo.create_user(
            username=req.username,
            password=req.password,
            display_name=req.display_name,
            device_label=req.device_label,
        )
        return {"ok": True, "user": created}
    except FileExistsError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.put("/users/{user_id}")
def update_account(
    user_id: str,
    req: ManageUpdateUserRequest,
    request: Request,
    response: Response,
) -> dict[str, Any]:
    """编辑任意设备账号资料或重置密码。"""
    current = _require_current_user()
    try:
        updated = user_repo.update_user_admin(
            user_id,
            username=req.username,
            display_name=req.display_name,
            device_label=req.device_label,
            new_password=req.password,
        )
        # 若修改的是当前登录账号（改名或改密），顺手刷新当前浏览器 Cookie 避免误掉线
        if updated["id"] == current["id"] and (
            (req.password is not None and req.password != "") or req.username is not None
        ):
            fresh_token = create_access_token(
                updated["id"],
                updated["username"],
                token_version=int(updated.get("token_version") or 1),
            )
            _set_auth_cookie(request, response, fresh_token)
            set_active_operator(updated["id"], updated["username"])
        return {"ok": True, "user": updated}
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except FileExistsError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/users/{user_id}/force-logout")
def force_logout_account(user_id: str, response: Response) -> dict[str, Any]:
    """强制下线指定设备账号的全部已登录会话。"""
    current = _require_current_user()
    try:
        user_repo.bump_token_version(user_id)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    logged_out_self = user_id == current["id"]
    if logged_out_self:
        response.delete_cookie(key=AUTH_COOKIE_NAME, path="/")
    return {"ok": True, "logged_out_self": logged_out_self, "message": "已强制下线该账号的全部设备会话"}


@router.delete("/users/{user_id}")
def delete_account(user_id: str, response: Response) -> dict[str, Any]:
    """彻底删除任意设备账号及其名下全部数据库记录、云端 OSS 对象、本地与内存缓存。"""
    current = _require_current_user()
    from so101.services.account_service import purge_user_account

    try:
        deleted, cleanup = purge_user_account(user_id)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    deleted_self = user_id == current["id"]
    if deleted_self:
        response.delete_cookie(key=AUTH_COOKIE_NAME, path="/")
    return {"ok": True, "deleted": deleted, "deleted_self": deleted_self, "cleanup": cleanup}
