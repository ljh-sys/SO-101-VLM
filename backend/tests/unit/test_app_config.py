"""YAML + .env 分层配置加载器单元测试。"""
from __future__ import annotations

import tempfile
from pathlib import Path

from so101.core.app_config import get_app_config, load_app_config


def test_default_repo_config_yaml_loads_cleanly() -> None:
    import yaml
    from so101.core.app_config import DEFAULT_CONFIG_YAML

    raw_yaml = yaml.safe_load(DEFAULT_CONFIG_YAML.read_text(encoding="utf-8"))
    assert set(raw_yaml.keys()) == {"app", "auth", "policy"}, (
        "config.yaml 仅保留服务端运行/安全/缓存配置，网页端可改项（storage/llm/hardware/camera/dataset）及 database 不应写入"
    )

    cfg = get_app_config()
    assert cfg.app.name == "SO-101-VLM"
    assert cfg.app.port == 8000
    assert cfg.auth.token_ttl_days == 30
    assert cfg.policy.max_upload_mb == 1024
    assert cfg.database.driver == "postgresql"


def test_yaml_database_section_is_ignored_for_security() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        yaml_path = root / "config.yaml"
        yaml_path.write_text(
            "database:\n  url: postgresql://bad:secret@1.2.3.4:5432/leak\napp:\n  port: 8001\n",
            encoding="utf-8",
        )
        cfg = load_app_config(
            config_path=yaml_path,
            local_config_path=root / "none.yaml",
            env_file=root / "none.env",
            environ={},
        )
        assert cfg.database.url == ""
        assert cfg.app.port == 8001


def test_production_database_requires_postgresql_url() -> None:
    import os
    from unittest.mock import patch

    from so101.core.app_config import AppConfig
    from so101.repositories.database import Database

    with patch.dict(os.environ, {}, clear=True), patch(
        "so101.repositories.database.get_app_config",
        return_value=AppConfig(),
    ):
        try:
            with Database(dsn="").connection():
                pass
            raise AssertionError("生产环境缺少 SO101_DATABASE_URL 时应报错")
        except RuntimeError as exc:
            assert "SO101_DATABASE_URL" in str(exc)


def test_layered_yaml_local_and_dotenv_override_precedence() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        base_yaml = root / "config.yaml"
        local_yaml = root / "config.local.yaml"
        env_file = root / ".env"

        base_yaml.write_text(
            "app:\n  name: SO-101-VLM\n  port: 8000\nauth:\n  token_ttl_days: 30\npolicy:\n  tmp_cache_dir: /tmp/base\n",
            encoding="utf-8",
        )
        local_yaml.write_text(
            "app:\n  port: 8123\npolicy:\n  tmp_cache_dir: /tmp/local\n",
            encoding="utf-8",
        )
        env_file.write_text(
            "# comment\nSO101_MODEL_CACHE_DIR='/tmp/dotenv'\nSO101_AUTH_TOKEN_TTL_DAYS=\"60\"\n",
            encoding="utf-8",
        )

        # 1. config.local.yaml 覆盖 config.yaml，.env 再覆盖 config.local.yaml
        cfg1 = load_app_config(
            config_path=base_yaml,
            local_config_path=local_yaml,
            env_file=env_file,
            environ={},
        )
        assert cfg1.app.port == 8123
        assert cfg1.policy.tmp_cache_dir == "/tmp/dotenv"
        assert cfg1.auth.token_ttl_days == 60

        # 2. 进程环境变量优先级高于 .env
        cfg2 = load_app_config(
            config_path=base_yaml,
            local_config_path=local_yaml,
            env_file=env_file,
            environ={"SO101_PORT": "9001", "SO101_MODEL_CACHE_DIR": "/tmp/env"},
        )
        assert cfg2.app.port == 9001
        assert cfg2.policy.tmp_cache_dir == "/tmp/env"
