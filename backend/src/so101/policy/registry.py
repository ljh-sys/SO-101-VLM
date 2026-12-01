"""本地策略模型仓库扫描器：自动发现 backend/models/ 下的任意 LeRobot ACT 检查点。"""
from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any

from so101 import config

MODELS_ROOT = config.BACKEND_DIR / "models"
_MODEL_ID_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,80}$")


def resolve_pretrained_dir(model_id: str, root: Path | None = None) -> Path:
    if not model_id or not _MODEL_ID_RE.fullmatch(model_id):
        raise ValueError(f"非法模型标识: {model_id!r}")
    base = (Path(root) if root is not None else MODELS_ROOT) / model_id
    if (base / "pretrained_model" / "config.json").is_file():
        return base / "pretrained_model"
    if (base / "config.json").is_file():
        return base
    raise FileNotFoundError(f"未找到模型 {model_id} 的 config.json")


def inspect_model(model_id: str, root: Path | None = None) -> dict[str, Any]:
    pretrained = resolve_pretrained_dir(model_id, root=root)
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
        "type": str(cfg.get("type", "act")),
        "vision_backbone": str(cfg.get("vision_backbone", "resnet18")),
        "chunk_size": int(cfg.get("chunk_size", 50)),
        "n_action_steps": int(cfg.get("n_action_steps", 50)),
        "camera_keys": cam_keys,
        "image_shape": cam_shape,
        "state_dim": int((in_feats.get("observation.state") or {}).get("shape", [6])[0]),
        "action_dim": int((out_feats.get("action") or {}).get("shape", [6])[0]),
        "size_mb": size_mb,
        "path": str(pretrained),
        "readme": readme_text,
    }


def list_local_models(root: Path | None = None) -> list[dict[str, Any]]:
    base = Path(root) if root is not None else MODELS_ROOT
    if not base.is_dir():
        return []
    items: list[dict[str, Any]] = []
    for child in sorted(base.iterdir()):
        if not child.is_dir() or child.name.startswith("."):
            continue
        try:
            items.append(inspect_model(child.name, root=base))
        except Exception:
            continue
    return items
