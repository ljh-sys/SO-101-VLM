"""SO-101 Agent 统一工具注册表：单点声明工具 Schema、参数校验与执行处理器。

新增动作工具只需在处理器函数上添加 `@tool_registry.register(name=..., schema=..., validator=...)`：
- `tools.py` 自动从注册表汇总工具 Schema；
- `harness.py` 自动识别新注册工具名并执行其自定义/必填字段校验；
- `dispatch.py` 通过 O(1) 查表派发执行，无需改动核心循环与巨石 if/elif 链。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

ToolReturn = tuple[dict[str, Any], float, bool, bool, bool]
ToolHandler = Callable[[Any, dict[str, Any], dict[int, int]], ToolReturn]
ToolValidator = Callable[[dict[str, Any], float | None], Any]


@dataclass(frozen=True)
class ToolSpec:
    name: str
    handler: ToolHandler
    schema: dict[str, Any] | None = None
    validator: ToolValidator | None = None
    category: str = "general"
    requires_empty_gripper: bool = False
    requires_holding: bool = False


class ToolRegistry:
    """按注册顺序维护所有 Agent 工具的声明、校验器与执行器。"""

    def __init__(self) -> None:
        self._specs: dict[str, ToolSpec] = {}
        self._schema_by_name: dict[str, dict[str, Any]] = {}

    def register_schemas(self, schemas: list[dict[str, Any]]) -> None:
        """批量加载内置 OpenAI Function Schema（保持既有工具顺序）。"""
        for item in schemas:
            fn = item.get("function") if isinstance(item, dict) else None
            name = str(fn.get("name") or "").strip() if isinstance(fn, dict) else ""
            if name:
                self._schema_by_name[name] = item

    def register(
        self,
        name: str,
        *,
        schema: dict[str, Any] | None = None,
        validator: ToolValidator | None = None,
        category: str = "general",
        requires_empty_gripper: bool = False,
        requires_holding: bool = False,
    ) -> Callable[[ToolHandler], ToolHandler]:
        """装饰器：将工具执行处理器（及可选 Schema/校验器/物理前置护栏）注册到全局表。"""
        clean_name = str(name).strip()
        if not clean_name:
            raise ValueError("工具名不能为空")

        def _decorator(fn: ToolHandler) -> ToolHandler:
            resolved_schema = schema if schema is not None else self._schema_by_name.get(clean_name)
            if resolved_schema is not None:
                self._schema_by_name[clean_name] = resolved_schema
            self._specs[clean_name] = ToolSpec(
                name=clean_name,
                handler=fn,
                schema=resolved_schema,
                validator=validator,
                category=category,
                requires_empty_gripper=requires_empty_gripper,
                requires_holding=requires_holding,
            )
            return fn

        return _decorator

    def unregister(self, name: str) -> None:
        """移除指定工具（供单测清理临时扩展工具）。"""
        self._specs.pop(name, None)
        self._schema_by_name.pop(name, None)

    def has(self, name: str) -> bool:
        return name in self._specs

    def get(self, name: str) -> ToolSpec | None:
        return self._specs.get(name)

    def get_handler(self, name: str) -> ToolHandler | None:
        spec = self._specs.get(name)
        return spec.handler if spec is not None else None

    def get_validator(self, name: str) -> ToolValidator | None:
        spec = self._specs.get(name)
        return spec.validator if spec is not None else None

    def names(self) -> set[str]:
        return set(self._specs.keys()) | set(self._schema_by_name.keys())

    def list_schemas(self) -> list[dict[str, Any]]:
        """按声明顺序返回全部带 Schema 的工具列表，供 VLM tool calling 使用。"""
        out: list[dict[str, Any]] = []
        seen: set[str] = set()
        for name, schema in self._schema_by_name.items():
            if name in seen:
                continue
            seen.add(name)
            out.append(schema)
        for name, spec in self._specs.items():
            if name not in seen and spec.schema is not None:
                seen.add(name)
                out.append(spec.schema)
        return out


tool_registry = ToolRegistry()
