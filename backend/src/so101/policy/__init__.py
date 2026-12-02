"""本地 ACT 模仿学习策略推理与真机闭环控制模块。"""
from __future__ import annotations

from typing import TYPE_CHECKING, Any

from so101.policy.registry import MODELS_ROOT, inspect_model, list_local_models, resolve_pretrained_dir
from so101.policy.runner import ACTPolicyRunner, PolicyRunSpec, policy_runner

if TYPE_CHECKING:
    from so101.policy.act_model import ACTPolicyRuntime


def __getattr__(name: str) -> Any:
    if name == "ACTPolicyRuntime":
        from so101.policy.act_model import ACTPolicyRuntime

        return ACTPolicyRuntime
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "ACTPolicyRunner",
    "ACTPolicyRuntime",
    "MODELS_ROOT",
    "PolicyRunSpec",
    "inspect_model",
    "list_local_models",
    "policy_runner",
    "resolve_pretrained_dir",
]
