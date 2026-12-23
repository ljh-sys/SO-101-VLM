"""大模型配置列表复制（duplicate_profile）单元测试。"""
from __future__ import annotations

import unittest

from so101.domain import llm_profiles


class _InMemorySettingsRepo:
    def __init__(self) -> None:
        self._data: dict[str, str] = {}

    def get(self, key: str) -> str | None:
        return self._data.get(key)

    def get_many(self, keys: tuple[str, ...]) -> dict[str, str]:
        return {k: self._data[k] for k in keys if k in self._data}

    def set(self, key: str, value: str) -> None:
        self._data[key] = value

    def delete(self, key: str) -> None:
        self._data.pop(key, None)


class TestLlmProfilesDuplicate(unittest.TestCase):
    def test_duplicate_inserts_below_clones_key_and_keeps_active(self) -> None:
        orig_repo = llm_profiles.settings_repo
        fake_repo = _InMemorySettingsRepo()
        llm_profiles.settings_repo = fake_repo
        try:
            res_a = llm_profiles.create_profile(
                name="qwen3.8-flash",
                provider="openai",
                model="qwen3.6-plus",
                base_url="https://dashscope.aliyuncs.com/compatible-mode/v1",
                api_key="sk-secret-value-12345",
                temperature=0.3,
                max_tokens=2048,
                system_prompt="test prompt",
                activate=True,
            )
            id_a = res_a["profile"]["id"]

            res_b = llm_profiles.create_profile(
                name="other-model",
                provider="openai",
                model="gpt-4o",
                base_url="https://api.openai.com/v1",
                api_key="sk-other-99999",
                activate=False,
            )
            id_b = res_b["profile"]["id"]

            # 首次复制：插入到 A 与 B 之间（index 1），保留加密 Key，不抢占当前使用
            dup1 = llm_profiles.duplicate_profile(id_a)
            assert dup1 is not None
            clone1 = dup1["profile"]
            assert clone1["name"] == "qwen3.8-flash (副本)"
            assert clone1["provider"] == "openai"
            assert clone1["model"] == "qwen3.6-plus"
            assert clone1["base_url"] == "https://dashscope.aliyuncs.com/compatible-mode/v1"
            assert clone1["temperature"] == 0.3
            assert clone1["max_tokens"] == 2048
            assert clone1["system_prompt"] == "test prompt"
            assert clone1["api_key_set"] is True
            assert "sk-secret-value-12345" not in clone1["api_key_masked"]
            assert clone1["is_active"] is False
            assert dup1["active_id"] == id_a

            ids_after_1 = [p["id"] for p in dup1["profiles"]]
            assert ids_after_1 == [id_a, clone1["id"], id_b]

            secret = llm_profiles.get_profile_secret(clone1["id"])
            assert secret is not None
            assert secret["api_key"] == "sk-secret-value-12345"

            # 再次复制：名称自动递增为 (副本 2)，仍插入到 A 正下方（index 1）
            dup2 = llm_profiles.duplicate_profile(id_a)
            assert dup2 is not None
            clone2 = dup2["profile"]
            assert clone2["name"] == "qwen3.8-flash (副本 2)"
            assert [p["id"] for p in dup2["profiles"]] == [id_a, clone2["id"], clone1["id"], id_b]
            assert dup2["active_id"] == id_a

            # 不存在的配置返回 None
            assert llm_profiles.duplicate_profile("missing") is None
        finally:
            llm_profiles.settings_repo = orig_repo


if __name__ == "__main__":
    unittest.main()
