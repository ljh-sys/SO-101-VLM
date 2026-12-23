"""多大模型配置列表管理（自动迁移旧单配置并同步当前启用配置到 llm_* 键）。"""
from __future__ import annotations

import json
import uuid
from typing import Any

from so101.core import config
from so101.core.crypto import decrypt_secret, encrypt_secret
from so101.repositories import settings_repo

PROFILES_SETTING_KEY = "llm_profiles_json"


def _mask_key(key: str) -> str:
    k = (key or "").strip()
    if not k:
        return ""
    if len(k) <= 10:
        return k[:2] + "***" + k[-2:]
    return f"{k[:7]}...{k[-5:]}"


def _default_name(provider: str, model: str) -> str:
    p = (provider or "custom").strip()
    m = (model or "model").strip()
    return f"{p} · {m}"


def _sync_active_to_legacy(profile: dict[str, Any] | None) -> None:
    if profile is None:
        for key in config.LLM_SETTING_KEYS.values():
            settings_repo.delete(key)
        return
    settings_repo.set("llm_provider", str(profile.get("provider") or "openai"))
    settings_repo.set("llm_model", str(profile.get("model") or ""))
    settings_repo.set("llm_base_url", str(profile.get("base_url") or ""))
    settings_repo.set("llm_temperature", str(profile.get("temperature", 0.7)))
    settings_repo.set("llm_max_tokens", str(profile.get("max_tokens", 4096)))
    settings_repo.set("llm_system_prompt", str(profile.get("system_prompt") or ""))
    settings_repo.set("llm_enabled", "1" if profile.get("enabled", True) else "0")
    api_key = str(profile.get("api_key") or "").strip()
    if api_key:
        settings_repo.set("llm_api_key", encrypt_secret(api_key))
    else:
        settings_repo.delete("llm_api_key")


def _load_store() -> dict[str, Any]:
    raw = settings_repo.get(PROFILES_SETTING_KEY)
    if raw:
        try:
            data = json.loads(raw)
            if isinstance(data, dict) and isinstance(data.get("profiles"), list):
                decrypted_profiles: list[dict[str, Any]] = []
                for p in data["profiles"]:
                    if isinstance(p, dict):
                        item = dict(p)
                        item["api_key"] = decrypt_secret(str(item.get("api_key") or ""))
                        decrypted_profiles.append(item)
                return {
                    "active_id": data.get("active_id") or "",
                    "profiles": decrypted_profiles,
                }
        except Exception:
            pass

    # 首次读取：自动从旧版单模型 llm_* 键迁移
    legacy = settings_repo.get_many(tuple(config.LLM_SETTING_KEYS.values()))
    profiles: list[dict[str, Any]] = []
    active_id = ""
    if legacy.get("llm_model") or legacy.get("llm_api_key") or legacy.get("llm_base_url"):
        pid = f"llm_{uuid.uuid4().hex[:8]}"
        provider = (legacy.get("llm_provider") or config.LLM_DEFAULTS["provider"]).strip()
        model = (legacy.get("llm_model") or config.LLM_DEFAULTS["model"]).strip()
        base_url = (legacy.get("llm_base_url") or config.LLM_DEFAULTS["base_url"]).strip()
        try:
            temp = float(legacy.get("llm_temperature") or config.LLM_DEFAULTS["temperature"])
        except ValueError:
            temp = float(config.LLM_DEFAULTS["temperature"])
        try:
            max_tok = int(legacy.get("llm_max_tokens") or config.LLM_DEFAULTS["max_tokens"])
        except ValueError:
            max_tok = int(config.LLM_DEFAULTS["max_tokens"])
        profiles.append(
            {
                "id": pid,
                "name": _default_name(provider, model),
                "provider": provider,
                "model": model,
                "base_url": base_url,
                "api_key": decrypt_secret(legacy.get("llm_api_key") or ""),
                "temperature": temp,
                "max_tokens": max_tok,
                "system_prompt": legacy.get("llm_system_prompt") or "",
                "enabled": legacy.get("llm_enabled", "1") != "0",
            }
        )
        active_id = pid
        _save_store({"active_id": active_id, "profiles": profiles})
    return {"active_id": active_id, "profiles": profiles}


def _save_store(store: dict[str, Any]) -> None:
    encrypted_profiles: list[dict[str, Any]] = []
    for p in store.get("profiles") or []:
        if isinstance(p, dict):
            item = dict(p)
            item["api_key"] = encrypt_secret(str(item.get("api_key") or ""))
            encrypted_profiles.append(item)
    payload = {"active_id": store.get("active_id") or "", "profiles": encrypted_profiles}
    settings_repo.set(PROFILES_SETTING_KEY, json.dumps(payload, ensure_ascii=False))


def _public_profile(p: dict[str, Any], active_id: str) -> dict[str, Any]:
    raw_key = str(p.get("api_key") or "").strip()
    return {
        "id": p["id"],
        "name": p.get("name") or _default_name(p.get("provider", ""), p.get("model", "")),
        "provider": p.get("provider", "openai"),
        "model": p.get("model", ""),
        "base_url": p.get("base_url", ""),
        "temperature": float(p.get("temperature", 0.7)),
        "max_tokens": int(p.get("max_tokens", 4096)),
        "system_prompt": p.get("system_prompt", ""),
        "enabled": bool(p.get("enabled", True)),
        "api_key_set": bool(raw_key),
        "api_key_masked": _mask_key(raw_key),
        "is_active": p["id"] == active_id,
    }


def list_profiles() -> dict[str, Any]:
    store = _load_store()
    active_id = store["active_id"]
    profiles = store["profiles"]
    if profiles and not any(p["id"] == active_id for p in profiles):
        active_id = profiles[0]["id"]
        store["active_id"] = active_id
        _save_store(store)
        _sync_active_to_legacy(profiles[0])
    return {
        "ok": True,
        "active_id": active_id,
        "profiles": [_public_profile(p, active_id) for p in profiles],
    }


def create_profile(
    *,
    name: str,
    provider: str,
    model: str,
    base_url: str,
    api_key: str,
    temperature: float = 0.7,
    max_tokens: int = 4096,
    system_prompt: str = "",
    activate: bool = True,
) -> dict[str, Any]:
    store = _load_store()
    pid = f"llm_{uuid.uuid4().hex[:8]}"
    prov = provider.strip()
    mod = model.strip()
    prof = {
        "id": pid,
        "name": name.strip() or _default_name(prov, mod),
        "provider": prov,
        "model": mod,
        "base_url": base_url.strip(),
        "api_key": api_key.strip(),
        "temperature": float(temperature),
        "max_tokens": int(max_tokens),
        "system_prompt": system_prompt,
        "enabled": True,
    }
    store["profiles"].append(prof)
    if activate or not store["active_id"] or len(store["profiles"]) == 1:
        store["active_id"] = pid
        _sync_active_to_legacy(prof)
    _save_store(store)
    return {
        "ok": True,
        "active_id": store["active_id"],
        "profile": _public_profile(prof, store["active_id"]),
        "profiles": [_public_profile(p, store["active_id"]) for p in store["profiles"]],
    }


def update_profile(
    profile_id: str,
    *,
    name: str,
    provider: str,
    model: str,
    base_url: str,
    api_key: str,
    temperature: float = 0.7,
    max_tokens: int = 4096,
    system_prompt: str = "",
    activate: bool | None = None,
) -> dict[str, Any] | None:
    store = _load_store()
    target = None
    for p in store["profiles"]:
        if p["id"] == profile_id:
            target = p
            break
    if target is None:
        return None
    prov = provider.strip()
    mod = model.strip()
    target["name"] = name.strip() or _default_name(prov, mod)
    target["provider"] = prov
    target["model"] = mod
    target["base_url"] = base_url.strip()
    if api_key.strip():
        target["api_key"] = api_key.strip()
    target["temperature"] = float(temperature)
    target["max_tokens"] = int(max_tokens)
    target["system_prompt"] = system_prompt
    if activate is True:
        store["active_id"] = profile_id
    if store["active_id"] == profile_id:
        _sync_active_to_legacy(target)
    _save_store(store)
    return {
        "ok": True,
        "active_id": store["active_id"],
        "profile": _public_profile(target, store["active_id"]),
        "profiles": [_public_profile(p, store["active_id"]) for p in store["profiles"]],
    }


def activate_profile(profile_id: str) -> dict[str, Any] | None:
    store = _load_store()
    target = next((p for p in store["profiles"] if p["id"] == profile_id), None)
    if target is None:
        return None
    store["active_id"] = profile_id
    _save_store(store)
    _sync_active_to_legacy(target)
    return {
        "ok": True,
        "active_id": store["active_id"],
        "profiles": [_public_profile(p, store["active_id"]) for p in store["profiles"]],
    }


def _duplicate_name(base_name: str, existing_names: set[str]) -> str:
    clean = (base_name or "").strip() or "模型配置"
    candidate = f"{clean} (副本)"
    if candidate not in existing_names:
        return candidate
    idx = 2
    while True:
        candidate = f"{clean} (副本 {idx})"
        if candidate not in existing_names:
            return candidate
        idx += 1


def duplicate_profile(profile_id: str) -> dict[str, Any] | None:
    store = _load_store()
    profiles = store["profiles"]
    src_idx = next((i for i, p in enumerate(profiles) if p["id"] == profile_id), None)
    if src_idx is None:
        return None
    target = profiles[src_idx]
    existing_names = {str(p.get("name") or "").strip() for p in profiles}
    base_name = str(target.get("name") or _default_name(target.get("provider", ""), target.get("model", "")))
    cloned = {
        "id": f"llm_{uuid.uuid4().hex[:8]}",
        "name": _duplicate_name(base_name, existing_names),
        "provider": str(target.get("provider") or "openai"),
        "model": str(target.get("model") or ""),
        "base_url": str(target.get("base_url") or ""),
        "api_key": str(target.get("api_key") or ""),
        "temperature": float(target.get("temperature", 0.7)),
        "max_tokens": int(target.get("max_tokens", 4096)),
        "system_prompt": str(target.get("system_prompt") or ""),
        "enabled": bool(target.get("enabled", True)),
    }
    profiles.insert(src_idx + 1, cloned)
    _save_store(store)
    return {
        "ok": True,
        "active_id": store["active_id"],
        "profile": _public_profile(cloned, store["active_id"]),
        "profiles": [_public_profile(p, store["active_id"]) for p in profiles],
    }


def get_profile_secret(profile_id: str) -> dict[str, Any] | None:
    """内部查询完整配置（含明文 api_key），仅供后端测试连通性与拉取模型使用。"""
    if not profile_id:
        return None
    store = _load_store()
    target = next((p for p in store["profiles"] if p["id"] == profile_id), None)
    return dict(target) if target is not None else None


def delete_profile(profile_id: str) -> dict[str, Any] | None:
    store = _load_store()
    before = len(store["profiles"])
    store["profiles"] = [p for p in store["profiles"] if p["id"] != profile_id]
    if len(store["profiles"]) == before:
        return None
    if store["active_id"] == profile_id:
        if store["profiles"]:
            store["active_id"] = store["profiles"][0]["id"]
            _sync_active_to_legacy(store["profiles"][0])
        else:
            store["active_id"] = ""
            _sync_active_to_legacy(None)
    _save_store(store)
    return {
        "ok": True,
        "active_id": store["active_id"],
        "profiles": [_public_profile(p, store["active_id"]) for p in store["profiles"]],
    }
