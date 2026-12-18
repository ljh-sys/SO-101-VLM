"""策略模型仓库：PostgreSQL 元数据注册 + 云端 OSS/S3 存储 + /tmp 运行期临时缓存 + .zip 上传解析。"""
from __future__ import annotations

import hashlib
import json
import logging
import re
import shutil
import stat
import tempfile
import time
import zipfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from so101.core import config
from so101.core.app_config import get_app_config
from so101.core.auth import DEFAULT_PRIMARY_USER_ID, get_current_user_id, get_current_username
from so101.repositories import PolicyRepository, UserRepository, policy_repo, user_repo
from so101.storage import ObjectStorageError, get_object_storage, load_storage_config

logger = logging.getLogger(__name__)

MODELS_ROOT = config.BACKEND_DIR / "models"
MODEL_CACHE_ROOT = Path(get_app_config().policy.tmp_cache_dir)
_MODEL_ID_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,80}$")


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S")


def _sanitize_model_id(raw: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_.-]+", "_", raw.strip()).strip("_.-")
    if not cleaned:
        cleaned = f"act_model_{int(time.time())}"
    if not cleaned[0].isalnum():
        cleaned = "m_" + cleaned
    return cleaned[:80]


def _validate_model_id(model_id: str) -> str:
    if not model_id or not _MODEL_ID_RE.fullmatch(model_id):
        raise ValueError(f"非法模型标识: {model_id!r}（仅允许字母/数字/下划线/点/短横线）")
    return model_id


def _model_oss_prefix(model_id: str) -> str:
    """所有策略模型统一存放在全局共享前缀 models/{model_id}，任意账号均可访问。"""
    return f"models/{model_id}"


def _model_cache_dir(model_id: str) -> Path:
    """全局共享运行期 /tmp 模型缓存目录，避免多账号重复下载同一份权重。"""
    return MODEL_CACHE_ROOT / "shared" / model_id


def _current_actor_access(u_repo: UserRepository | None = None) -> tuple[str, bool]:
    """返回 (current_user_id, is_admin)。"""
    uid = get_current_user_id()
    urepo = u_repo if u_repo is not None else user_repo
    is_admin = False
    try:
        user = urepo.get_by_id(uid)
        is_admin = bool(user and user.get("is_admin"))
    except Exception:
        is_admin = False
    return uid, is_admin


def _can_manage_model(meta: dict[str, Any], *, actor_uid: str, actor_is_admin: bool) -> bool:
    """仅管理员或模型上传者本人拥有删除/覆盖权限。"""
    if actor_is_admin:
        return True
    owner_uid = str(meta.get("user_id") or "")
    return bool(owner_uid and owner_uid == actor_uid)


def _format_public_model(
    item: dict[str, Any],
    *,
    bucket: str = "",
    can_delete: bool | None = None,
) -> dict[str, Any]:
    out = dict(item)
    prefix = str(out.get("storage_prefix") or _model_oss_prefix(str(out["id"])))
    if out.get("storage_backend") == "oss":
        b = bucket or str(load_storage_config().get("bucket") or "oss")
        out["path"] = f"oss://{b}/{prefix}"
    if can_delete is not None:
        out["can_delete"] = bool(can_delete)
    return out


def _inspect_local_dir(model_id: str, root: Path) -> dict[str, Any]:
    _validate_model_id(model_id)
    base = root / model_id
    if (base / "pretrained_model" / "config.json").is_file():
        pretrained = base / "pretrained_model"
    elif (base / "config.json").is_file():
        pretrained = base
    else:
        raise FileNotFoundError(f"未找到模型 {model_id} 的 config.json")

    model_root = pretrained.parent if pretrained.name == "pretrained_model" else pretrained
    cfg = json.loads((pretrained / "config.json").read_text(encoding="utf-8"))
    readme_text = ""
    for cand in (model_root / "README.txt", model_root / "README.md", pretrained / "README.md"):
        if cand.is_file():
            readme_text = cand.read_text(encoding="utf-8", errors="replace").strip()
            break

    in_feats = cfg.get("input_features") or {}
    out_feats = cfg.get("output_features") or {}
    cam_keys = [k for k, v in in_feats.items() if v.get("type") == "VISUAL"]
    cam_shape = in_feats[cam_keys[0]]["shape"] if cam_keys else None
    weights_path = pretrained / "model.safetensors"
    size_mb = round(weights_path.stat().st_size / (1024 * 1024), 1) if weights_path.is_file() else 0.0

    return {
        "id": model_id,
        "name": model_id,
        "type": str(cfg.get("type", "act")),
        "vision_backbone": str(cfg.get("vision_backbone", "resnet18")),
        "chunk_size": int(cfg.get("chunk_size", 50)),
        "n_action_steps": int(cfg.get("n_action_steps", 50)),
        "camera_keys": cam_keys,
        "image_shape": cam_shape,
        "state_dim": int((in_feats.get("observation.state") or {}).get("shape", [6])[0]),
        "action_dim": int((out_feats.get("action") or {}).get("shape", [6])[0]),
        "size_mb": size_mb,
        "storage_backend": "local",
        "path": str(pretrained),
        "readme": readme_text,
    }


def _find_pretrained_in_extracted(extract_root: Path) -> tuple[Path, str]:
    """在解压目录内自动定位包含 config.json 与 model.safetensors 的目录及 README 文本。"""
    candidates: list[Path] = []
    for cfg_file in extract_root.rglob("config.json"):
        if any(p.startswith(".") or p == "__MACOSX" for p in cfg_file.parts):
            continue
        if (cfg_file.parent / "model.safetensors").is_file():
            candidates.append(cfg_file.parent)
    if not candidates:
        raise ValueError("压缩包内未找到同时包含 config.json 与 model.safetensors 的 ACT 模型目录")
    # 优先选路径最浅的目录
    candidates.sort(key=lambda p: len(p.parts))
    pretrained = candidates[0]

    readme_text = ""
    search_dirs = [pretrained.parent, pretrained, extract_root]
    for d in search_dirs:
        for fname in ("README.txt", "README.md", "readme.txt", "readme.md"):
            cand = d / fname
            if cand.is_file():
                readme_text = cand.read_text(encoding="utf-8", errors="replace").strip()
                break
        if readme_text:
            break
    return pretrained, readme_text


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for chunk in iter(lambda: fp.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()[:16]


def upload_model_dir_to_oss(
    local_dir: Path,
    *,
    model_id: str,
    name: str | None = None,
    readme_override: str | None = None,
    repo: PolicyRepository | None = None,
    storage: Any | None = None,
    u_repo: UserRepository | None = None,
) -> dict[str, Any]:
    """校验本地模型目录、全量上传至云端 OSS，并在 PostgreSQL 注册元数据。"""
    clean_id = _validate_model_id(model_id)
    db_repo = repo if repo is not None else policy_repo
    existing = db_repo.get(clean_id)
    actor_uid, actor_is_admin = _current_actor_access(u_repo)
    if existing is not None and not _can_manage_model(existing, actor_uid=actor_uid, actor_is_admin=actor_is_admin):
        raise PermissionError("同名模型由其他账号上传，仅管理员或上传者本人可覆盖")
    pretrained, found_readme = _find_pretrained_in_extracted(local_dir)
    cfg = json.loads((pretrained / "config.json").read_text(encoding="utf-8"))
    if str(cfg.get("type", "")).lower() != "act":
        raise ValueError(f"当前仅支持 ACT 策略模型，检测到 type={cfg.get('type')!r}")

    in_feats = cfg.get("input_features") or {}
    out_feats = cfg.get("output_features") or {}
    cam_keys = [k for k, v in in_feats.items() if v.get("type") == "VISUAL"]
    if not cam_keys:
        raise ValueError("模型 config.json 未包含任何视觉输入特征 (VISUAL)")
    cam_shape = in_feats[cam_keys[0]].get("shape")
    weights_path = pretrained / "model.safetensors"
    size_mb = round(weights_path.stat().st_size / (1024 * 1024), 1)
    weights_sig = _sha256_file(weights_path)
    readme_text = readme_override if readme_override is not None else found_readme

    cli = storage if storage is not None else get_object_storage()
    if cli is None:
        raise ObjectStorageError("云端存储未启用，请先前往「设置 → 云端存储」配置并启用 OSS/S3")

    prefix = _model_oss_prefix(clean_id)
    # 先清理同 ID 旧对象，避免残留脏文件
    cli.delete_prefix(prefix)

    uploaded_files: list[str] = []
    for f in sorted(pretrained.rglob("*")):
        if not f.is_file():
            continue
        if any(p.startswith(".") or p == "__MACOSX" for p in f.relative_to(pretrained).parts):
            continue
        rel_inside = f.relative_to(pretrained).as_posix()
        oss_rel = f"{prefix}/pretrained_model/{rel_inside}"
        cli.put_file(oss_rel, f)
        uploaded_files.append(f"pretrained_model/{rel_inside}")

    if readme_text:
        cli.put_text(f"{prefix}/README.txt", readme_text)
        uploaded_files.append("README.txt")

    now = _utc_now_iso()
    record: dict[str, Any] = {
        "user_id": actor_uid,
        "uploaded_by": get_current_username(),
        "id": clean_id,
        "name": (name or "").strip() or clean_id,
        "type": str(cfg.get("type", "act")),
        "vision_backbone": str(cfg.get("vision_backbone", "resnet18")),
        "chunk_size": int(cfg.get("chunk_size", 50)),
        "n_action_steps": int(cfg.get("n_action_steps", 50)),
        "camera_keys": cam_keys,
        "image_shape": cam_shape,
        "state_dim": int((in_feats.get("observation.state") or {}).get("shape", [6])[0]),
        "action_dim": int((out_feats.get("action") or {}).get("shape", [6])[0]),
        "size_mb": size_mb,
        "storage_backend": "oss",
        "storage_prefix": prefix,
        "weights_etag": weights_sig,
        "readme": readme_text,
        "files": uploaded_files,
        "created_at": existing["created_at"] if existing else now,
        "updated_at": now,
    }
    db_repo.upsert(record)

    # 清除可能存在的旧 /tmp 缓存，确保下次加载拉取新权重
    cache_dir = _model_cache_dir(clean_id)
    if cache_dir.exists():
        shutil.rmtree(cache_dir, ignore_errors=True)

    return _format_public_model(record, bucket=cli.bucket, can_delete=True)


def upload_model_zip(
    zip_path: Path,
    *,
    filename: str = "",
    model_id: str | None = None,
    name: str | None = None,
    repo: PolicyRepository | None = None,
    storage: Any | None = None,
) -> dict[str, Any]:
    """安全解压 .zip 策略包、上传至 OSS 并注册进 PostgreSQL。"""
    if not zipfile.is_zipfile(zip_path):
        raise ValueError("上传的文件不是合法的 .zip 压缩包")

    stem = Path(filename or zip_path.name).stem
    final_id = _sanitize_model_id(model_id) if model_id and model_id.strip() else _sanitize_model_id(stem)
    max_upload_mb = max(16, int(get_app_config().policy.max_upload_mb))
    max_extracted_bytes = max_upload_mb * 2 * 1024 * 1024
    max_files = 512

    with tempfile.TemporaryDirectory(prefix="so101_model_zip_") as tmp:
        extract_root = Path(tmp)
        total_extracted = 0
        file_count = 0
        with zipfile.ZipFile(zip_path, "r") as zf:
            root_resolved = extract_root.resolve()
            for info in zf.infolist():
                if info.is_dir():
                    continue
                if stat.S_ISLNK(info.external_attr >> 16):
                    raise ValueError("压缩包包含非法符号链接条目，已拒绝解压")
                target = (extract_root / info.filename).resolve()
                try:
                    target.relative_to(root_resolved)
                except ValueError as exc:
                    raise ValueError("压缩包包含非法路径穿越条目") from exc
                if any(p == "__MACOSX" for p in Path(info.filename).parts):
                    continue
                file_count += 1
                if file_count > max_files:
                    raise ValueError(f"压缩包内文件数量超过上限 ({max_files})")
                target.parent.mkdir(parents=True, exist_ok=True)
                with zf.open(info, "r") as src, target.open("wb") as dst:
                    while True:
                        buf = src.read(1024 * 1024)
                        if not buf:
                            break
                        total_extracted += len(buf)
                        if total_extracted > max_extracted_bytes:
                            raise ValueError(
                                f"压缩包解压总大小超过上限 ({max_upload_mb * 2} MB)，已拒绝解压"
                            )
                        dst.write(buf)
        return upload_model_dir_to_oss(
            extract_root,
            model_id=final_id,
            name=name or final_id,
            repo=repo,
            storage=storage,
        )


def _dir_size_bytes(path: Path) -> int:
    total = 0
    for f in path.rglob("*"):
        if f.is_file():
            try:
                total += f.stat().st_size
            except OSError:
                pass
    return total


def _touch_cache_access(cache_root: Path) -> None:
    try:
        (cache_root / ".last_used").write_text(str(time.time()), encoding="utf-8")
    except OSError:
        pass


def _enforce_cache_quota(*, keep_dir: Path | None = None, max_cache_mb: int | None = None) -> int:
    """按最近使用时间（LRU）淘汰超出磁盘配额的 /tmp 策略模型缓存目录，返回清理目录数。"""
    limit_mb = max_cache_mb if max_cache_mb is not None else int(get_app_config().policy.max_cache_mb)
    if limit_mb <= 0 or not MODEL_CACHE_ROOT.exists():
        return 0
    limit_bytes = limit_mb * 1024 * 1024
    keep_resolved = keep_dir.resolve() if keep_dir is not None else None

    entries: list[tuple[float, int, Path]] = []
    total_bytes = 0
    for user_dir in MODEL_CACHE_ROOT.iterdir():
        if not user_dir.is_dir():
            continue
        for model_dir in user_dir.iterdir():
            if not model_dir.is_dir():
                continue
            sz = _dir_size_bytes(model_dir)
            total_bytes += sz
            marker = model_dir / ".last_used"
            try:
                atime = float(marker.read_text(encoding="utf-8").strip()) if marker.is_file() else model_dir.stat().st_mtime
            except Exception:
                atime = model_dir.stat().st_mtime
            entries.append((atime, sz, model_dir))

    if total_bytes <= limit_bytes:
        return 0

    evicted = 0
    for _, sz, model_dir in sorted(entries, key=lambda x: x[0]):
        if total_bytes <= limit_bytes:
            break
        if keep_resolved is not None and model_dir.resolve() == keep_resolved:
            continue
        shutil.rmtree(model_dir, ignore_errors=True)
        total_bytes -= sz
        evicted += 1
        logger.info("策略缓存超配额 (%d MB)，已 LRU 淘汰旧缓存: %s", limit_mb, model_dir)
    return evicted


def resolve_pretrained_dir(
    model_id: str,
    root: Path | None = None,
    *,
    repo: PolicyRepository | None = None,
    storage: Any | None = None,
) -> Path:
    """解析可供 ACTPolicyRuntime 加载的目录；云端模型自动拉取并复用 /tmp 运行期临时缓存。"""
    clean_id = _validate_model_id(model_id)
    if root is not None:
        base = Path(root) / clean_id
        if (base / "pretrained_model" / "config.json").is_file():
            return base / "pretrained_model"
        if (base / "config.json").is_file():
            return base
        raise FileNotFoundError(f"未找到模型 {clean_id} 的 config.json")

    db_repo = repo if repo is not None else policy_repo
    meta = db_repo.get(clean_id)
    if meta is None:
        raise FileNotFoundError(f"未找到已注册的策略模型: {clean_id}")

    cli = storage if storage is not None else get_object_storage()
    if cli is None:
        raise ObjectStorageError("云端存储未启用，无法加载云端模型，请先前往「设置 → 云端存储」启用")

    cache_root = _model_cache_dir(clean_id)
    pretrained_cache = cache_root / "pretrained_model"
    marker_path = cache_root / ".cache_meta.json"
    expected_etag = str(meta.get("weights_etag") or "")

    # 命中 /tmp 临时缓存且 ETag 一致时直接复用（避免重启后端重复扣下行流量）
    if marker_path.is_file() and (pretrained_cache / "config.json").is_file() and (pretrained_cache / "model.safetensors").is_file():
        try:
            marker = json.loads(marker_path.read_text(encoding="utf-8"))
            if expected_etag and marker.get("weights_etag") == expected_etag:
                _touch_cache_access(cache_root)
                return pretrained_cache
        except Exception:
            pass

    prefix = str(meta.get("storage_prefix") or _model_oss_prefix(clean_id))
    objs = cli.list_objects(prefix)
    if not objs:
        raise FileNotFoundError(f"云端存储中未找到模型文件: {prefix}")

    if cache_root.exists():
        shutil.rmtree(cache_root, ignore_errors=True)
    cache_root.mkdir(parents=True, exist_ok=True)

    for obj in objs:
        rel_path = str(obj["rel_path"])
        inner = rel_path[len(prefix) + 1 :] if rel_path.startswith(prefix + "/") else rel_path
        dest = cache_root / inner
        cli.download_file(rel_path, dest)

    if (pretrained_cache / "config.json").is_file():
        resolved = pretrained_cache
    elif (cache_root / "config.json").is_file():
        resolved = cache_root
    else:
        raise FileNotFoundError(f"云端模型 {clean_id} 缺少 config.json")

    marker_path.write_text(
        json.dumps({"model_id": clean_id, "weights_etag": expected_etag, "cached_at": _utc_now_iso()}),
        encoding="utf-8",
    )
    _touch_cache_access(cache_root)
    _enforce_cache_quota(keep_dir=cache_root)
    logger.info("已从云端拉取模型 %s 到运行期缓存 %s", clean_id, resolved)
    return resolved


def inspect_model(
    model_id: str,
    root: Path | None = None,
    *,
    repo: PolicyRepository | None = None,
    u_repo: UserRepository | None = None,
) -> dict[str, Any]:
    clean_id = _validate_model_id(model_id)
    if root is not None:
        return _inspect_local_dir(clean_id, Path(root))
    db_repo = repo if repo is not None else policy_repo
    meta = db_repo.get(clean_id)
    if meta is None:
        raise FileNotFoundError(f"未找到策略模型: {clean_id}")
    actor_uid, actor_is_admin = _current_actor_access(u_repo)
    return _format_public_model(
        meta,
        can_delete=_can_manage_model(meta, actor_uid=actor_uid, actor_is_admin=actor_is_admin),
    )


_oss_sync_last_ts = 0.0


def sync_models_from_oss(
    *,
    repo: PolicyRepository | None = None,
    storage: Any | None = None,
) -> int:
    """扫描云端共享目录 models/ 中尚未在数据库登记的 ACT 策略模型，轻量读取 config.json 后自动注册（不下载大权重）。"""
    cli = storage if storage is not None else get_object_storage()
    if cli is None:
        return 0
    db_repo = repo if repo is not None else policy_repo
    existing_ids = {str(m["id"]) for m in db_repo.list_all()}

    objs = cli.list_objects("models/")
    if not objs:
        return 0

    grouped: dict[str, dict[str, dict[str, Any]]] = {}
    for obj in objs:
        rel = str(obj.get("rel_path") or "").lstrip("/")
        parts = rel.split("/")
        if len(parts) < 3 or parts[0] != "models":
            continue
        mid = parts[1]
        if not _MODEL_ID_RE.fullmatch(mid):
            continue
        inner = "/".join(parts[2:])
        grouped.setdefault(mid, {})[inner] = obj

    registered = 0
    now = _utc_now_iso()
    for mid, files_map in sorted(grouped.items()):
        if mid in existing_ids:
            continue
        if "pretrained_model/config.json" in files_map and "pretrained_model/model.safetensors" in files_map:
            cfg_inner = "pretrained_model/config.json"
            weights_inner = "pretrained_model/model.safetensors"
        elif "config.json" in files_map and "model.safetensors" in files_map:
            cfg_inner = "config.json"
            weights_inner = "model.safetensors"
        else:
            continue
        try:
            cfg_raw = cli.get_text(f"models/{mid}/{cfg_inner}")
            cfg = json.loads(cfg_raw)
        except Exception as exc:
            logger.warning("同步云端模型 %s 读取 config.json 失败，已跳过: %s", mid, exc)
            continue
        if str(cfg.get("type", "")).lower() != "act":
            continue

        in_feats = cfg.get("input_features") or {}
        out_feats = cfg.get("output_features") or {}
        cam_keys = [k for k, v in in_feats.items() if isinstance(v, dict) and v.get("type") == "VISUAL"]
        cam_shape = in_feats[cam_keys[0]].get("shape") if cam_keys else None
        weights_meta = files_map[weights_inner]
        size_mb = round(int(weights_meta.get("size") or 0) / (1024 * 1024), 1)
        weights_etag = str(weights_meta.get("etag") or "").strip('"')[:32]

        readme_text = ""
        for rname in ("README.txt", "README.md", "pretrained_model/README.md"):
            if rname in files_map:
                try:
                    readme_text = cli.get_text(f"models/{mid}/{rname}").strip()
                except Exception:
                    readme_text = ""
                break

        record: dict[str, Any] = {
            "id": mid,
            "name": mid,
            "type": str(cfg.get("type", "act")),
            "vision_backbone": str(cfg.get("vision_backbone", "resnet18")),
            "chunk_size": int(cfg.get("chunk_size", 50)),
            "n_action_steps": int(cfg.get("n_action_steps", 50)),
            "camera_keys": cam_keys,
            "image_shape": cam_shape,
            "state_dim": int((in_feats.get("observation.state") or {}).get("shape", [6])[0]),
            "action_dim": int((out_feats.get("action") or {}).get("shape", [6])[0]),
            "size_mb": size_mb,
            "storage_backend": "oss",
            "storage_prefix": f"models/{mid}",
            "weights_etag": weights_etag,
            "readme": readme_text,
            "files": sorted(files_map.keys()),
            "created_at": now,
            "updated_at": now,
        }
        db_repo.upsert(record)
        registered += 1
        logger.info("已自动从云端同步共享策略模型: %s (%.1f MB)", mid, size_mb)
    return registered


def list_local_models(
    root: Path | None = None,
    *,
    repo: PolicyRepository | None = None,
    u_repo: UserRepository | None = None,
) -> list[dict[str, Any]]:
    """返回全局共享策略模型列表（默认读 PostgreSQL，首次为空时自动同步云端 models/ 目录；显式传 root 时扫描目录供单元测试使用）。"""
    global _oss_sync_last_ts
    if root is not None:
        base = Path(root)
        if not base.is_dir():
            return []
        items: list[dict[str, Any]] = []
        for child in sorted(base.iterdir()):
            if not child.is_dir() or child.name.startswith("."):
                continue
            try:
                items.append(_inspect_local_dir(child.name, base))
            except Exception:
                continue
        return items

    db_repo = repo if repo is not None else policy_repo
    models = db_repo.list_all()
    if repo is None and not models and (time.monotonic() - _oss_sync_last_ts) > 30.0:
        _oss_sync_last_ts = time.monotonic()
        try:
            if sync_models_from_oss(repo=db_repo) > 0:
                models = db_repo.list_all()
        except Exception as exc:
            logger.debug("自动同步云端共享模型跳过: %s", exc)
    bucket = str(load_storage_config().get("bucket") or "")
    actor_uid, actor_is_admin = _current_actor_access(u_repo)
    return [
        _format_public_model(
            m,
            bucket=bucket,
            can_delete=_can_manage_model(m, actor_uid=actor_uid, actor_is_admin=actor_is_admin),
        )
        for m in models
    ]


def delete_model(
    model_id: str,
    *,
    repo: PolicyRepository | None = None,
    storage: Any | None = None,
    u_repo: UserRepository | None = None,
) -> None:
    clean_id = _validate_model_id(model_id)
    db_repo = repo if repo is not None else policy_repo
    meta = db_repo.get(clean_id)
    if meta is None:
        raise FileNotFoundError(f"未找到策略模型: {clean_id}")
    actor_uid, actor_is_admin = _current_actor_access(u_repo)
    if not _can_manage_model(meta, actor_uid=actor_uid, actor_is_admin=actor_is_admin):
        raise PermissionError("仅管理员或上传者本人可删除该模型")
    cli = storage if storage is not None else get_object_storage()
    if cli is not None:
        prefix = str(meta.get("storage_prefix") or _model_oss_prefix(clean_id))
        cli.delete_prefix(prefix)
    db_repo.delete(clean_id)
    cache_dir = _model_cache_dir(clean_id)
    if cache_dir.exists():
        shutil.rmtree(cache_dir, ignore_errors=True)
