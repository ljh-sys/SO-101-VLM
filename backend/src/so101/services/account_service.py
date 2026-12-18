"""账号彻底删除服务：原子清理云端 OSS 对象、PostgreSQL 级联表、本地磁盘缓存与内存缓存。"""
from __future__ import annotations

import logging
import shutil
from pathlib import Path
from typing import Any

from so101.core.auth import DEFAULT_PRIMARY_USER_ID, run_in_user_context
from so101.dataset.store import DATASETS_ROOT
from so101.kinematics import fk as fk_mod
from so101.kinematics import gripper as gripper_mod
from so101.policy.registry import MODEL_CACHE_ROOT, MODELS_ROOT
from so101.repositories import dataset_repo, policy_repo, user_repo
from so101.storage import get_object_storage, invalidate_storage_client

logger = logging.getLogger(__name__)


def _is_safe_oss_prefix(prefix: str) -> bool:
    """严格防止误删整个桶或公共根目录，仅允许至少两级路径（如 users/{uid}、datasets/{slug}、models/{id}）。"""
    clean = prefix.strip().strip("/")
    if not clean or ".." in clean:
        return False
    parts = [seg for seg in clean.split("/") if seg]
    if len(parts) < 2:
        return False
    if parts[0] not in ("users", "datasets", "models"):
        return False
    return True


def _collect_oss_clients(target_user: dict[str, Any]) -> list[Any]:
    """收集可能存放该账号文件的 OSS 客户端（账号自身配置 + 当前操作者配置 + 主账号配置，按桶去重）。"""
    clients: list[Any] = []
    seen_sigs: set[tuple[str, str, str]] = set()

    def _try_add(cli: Any) -> None:
        if cli is None:
            return
        sig = (
            str(getattr(cli, "endpoint", "") or ""),
            str(getattr(cli, "bucket", "") or ""),
            str(getattr(cli, "prefix", "") or ""),
        )
        if sig not in seen_sigs:
            seen_sigs.add(sig)
            clients.append(cli)

    # 1. 目标账号自身配置的 OSS
    try:
        target_cli = run_in_user_context(
            str(target_user["id"]),
            str(target_user["username"]),
            get_object_storage,
        )
        _try_add(target_cli)
    except Exception as exc:
        logger.debug("读取待删除账号 %s 的 OSS 配置失败（已忽略）: %s", target_user["id"], exc)

    # 2. 当前操作者（通常为管理员/同环境）的 OSS
    try:
        _try_add(get_object_storage())
    except Exception:
        pass

    # 3. 主账号的 OSS（兜底共享存储桶场景）
    if str(target_user["id"]) != DEFAULT_PRIMARY_USER_ID:
        try:
            primary_cli = run_in_user_context(
                DEFAULT_PRIMARY_USER_ID,
                "primary",
                get_object_storage,
            )
            _try_add(primary_cli)
        except Exception:
            pass

    return clients


def purge_user_account(
    user_id: str,
    *,
    u_repo: Any | None = None,
    ds_repo: Any | None = None,
    pm_repo: Any | None = None,
    oss_clients: list[Any] | None = None,
    model_cache_root: Path | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """彻底删除设备账号及其全部关联数据（云端 OSS + PostgreSQL 级联 + 本地缓存 + 内存缓存）。"""
    urepo = u_repo if u_repo is not None else user_repo
    drepo = ds_repo if ds_repo is not None else dataset_repo
    prepo = pm_repo if pm_repo is not None else policy_repo

    target = urepo.get_by_id(user_id)
    if target is None:
        raise FileNotFoundError("账号不存在")

    # 1. 删库前快照该账号所有数据集的存储位置（策略模型为全局共享，删账号时不销毁共享模型）
    datasets = drepo.list_all(user_id=user_id)
    models = prepo.list_all(user_id=user_id)
    other_users = [u for u in urepo.list_users_with_stats() if str(u.get("id")) != user_id]
    preserve_shared_models = bool(other_users)

    oss_prefixes: list[str] = []
    seen_prefixes: set[str] = set()

    def _add_prefix(raw_prefix: str) -> None:
        clean = str(raw_prefix or "").strip().strip("/")
        if _is_safe_oss_prefix(clean) and clean not in seen_prefixes:
            seen_prefixes.add(clean)
            oss_prefixes.append(clean)

    # 非默认主账号拥有独立命名空间 users/{uid}/，整棵前缀全部清空（含可能残留的半截文件）
    if user_id != DEFAULT_PRIMARY_USER_ID:
        _add_prefix(f"users/{user_id}")

    local_dataset_slugs: list[str] = []
    for ds in datasets:
        backend = str(ds.get("storage_backend") or "oss")
        if backend == "oss":
            prefix = str(ds.get("storage_prefix") or "")
            if not prefix and ds.get("slug"):
                prefix = (
                    f"users/{user_id}/datasets/{ds['slug']}"
                    if user_id != DEFAULT_PRIMARY_USER_ID
                    else f"datasets/{ds['slug']}"
                )
            _add_prefix(prefix)
        elif ds.get("slug"):
            local_dataset_slugs.append(str(ds["slug"]))

    local_model_ids: list[str] = []
    if not preserve_shared_models:
        for pm in models:
            backend = str(pm.get("storage_backend") or "oss")
            if backend == "oss":
                prefix = str(pm.get("storage_prefix") or "")
                if not prefix and pm.get("id"):
                    prefix = f"models/{pm['id']}"
                _add_prefix(prefix)
            elif pm.get("id"):
                local_model_ids.append(str(pm["id"]))

    # 如果已有父前缀 users/{uid}，过滤掉其子前缀避免重复 list/delete
    root_user_prefix = f"users/{user_id}"
    if root_user_prefix in seen_prefixes:
        oss_prefixes = [
            p for p in oss_prefixes
            if p == root_user_prefix or not p.startswith(root_user_prefix + "/")
        ]

    # 2. 清理云端 OSS 全部归属对象
    clients = oss_clients if oss_clients is not None else _collect_oss_clients(target)
    oss_deleted_objects = 0
    oss_cleaned_prefixes: list[str] = []
    warnings: list[str] = []

    for cli in clients:
        for pref in oss_prefixes:
            try:
                cnt = int(cli.delete_prefix(f"{pref}/") or 0)
                oss_deleted_objects += cnt
                if pref not in oss_cleaned_prefixes:
                    oss_cleaned_prefixes.append(pref)
            except Exception as exc:
                msg = f"云端 OSS 清理前缀 {pref}/ 失败: {exc}"
                logger.warning(msg)
                warnings.append(msg)

    # 3. 留存账号存在时先将共享策略模型归属转交给留存账号，再删除用户行（ON DELETE CASCADE 自动清空其私有业务表）
    if preserve_shared_models and hasattr(prepo, "reassign_user"):
        fallback_uid = str(other_users[0]["id"])
        prepo.reassign_user(user_id, fallback_uid)
    deleted = urepo.delete_user(user_id)

    # 4. 清理本地磁盘临时缓存目录（/tmp/so101_model_cache/{uid} 及本地专属目录）
    local_dirs_removed = 0
    cache_root = model_cache_root if model_cache_root is not None else MODEL_CACHE_ROOT
    user_model_cache = Path(cache_root) / user_id
    if user_model_cache.exists():
        shutil.rmtree(user_model_cache, ignore_errors=True)
        local_dirs_removed += 1

    # 仅在本地模式目录存在时清理（常规生产模式均在云端 OSS）
    for slug in local_dataset_slugs:
        ds_dir = DATASETS_ROOT / slug
        if ds_dir.exists() and ds_dir.is_dir():
            shutil.rmtree(ds_dir, ignore_errors=True)
            local_dirs_removed += 1
        reg_file = DATASETS_ROOT / ".registry" / f"{slug}.json"
        if reg_file.exists():
            try:
                reg_file.unlink()
            except OSError:
                pass
    for mid in local_model_ids:
        m_dir = MODELS_ROOT / mid
        if m_dir.exists() and m_dir.is_dir():
            shutil.rmtree(m_dir, ignore_errors=True)
            local_dirs_removed += 1

    # 5. 驱逐该账号在内存中的标定与存储客户端缓存
    try:
        gripper_mod.evict_user_cache(user_id)
    except Exception:
        pass
    try:
        fk_mod.evict_user_cache(user_id)
    except Exception:
        pass
    try:
        invalidate_storage_client()
    except Exception:
        pass

    cleanup = {
        "db_cascaded": True,
        "datasets_removed": len(datasets),
        "models_removed": len(models),
        "oss_deleted_objects": oss_deleted_objects,
        "oss_prefixes": oss_cleaned_prefixes,
        "local_dirs_removed": local_dirs_removed,
        "warnings": warnings,
    }
    logger.info(
        "已彻底删除账号 %s (%s): db_datasets=%d db_models=%d oss_objects=%d local_dirs=%d warnings=%d",
        user_id,
        target.get("username"),
        len(datasets),
        len(models),
        oss_deleted_objects,
        local_dirs_removed,
        len(warnings),
    )
    return deleted, cleanup
