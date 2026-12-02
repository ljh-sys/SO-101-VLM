"""YAML + .env 分层配置加载器单元测试。"""
from __future__ import annotations

import tempfile
from pathlib import Path

from so101.core.app_config import get_app_config, load_app_config


def test_default_repo_config_yaml_loads_cleanly() -> None:
    import yaml
    from so101.core.app_config import DEFAULT_CONFIG_YAML, PROJECT_ROOT

    raw_yaml = yaml.safe_load(DEFAULT_CONFIG_YAML.read_text(encoding="utf-8"))
    raw_example = yaml.safe_load((PROJECT_ROOT / "config" / "config.example.yaml").read_text(encoding="utf-8"))
    for doc in (raw_yaml, raw_example):
        assert "database" not in doc, "config.yaml 不允许包含数据库连接信息"
        assert "enabled" not in doc.get("storage", {}), "storage 不应再有开关字段"

    cfg = get_app_config()
    assert cfg.app.name == "SO-101-VLM"
    assert cfg.app.port == 8000
    assert cfg.storage.bucket == "so-101-vlm"
    assert cfg.storage.region == "cn-beijing"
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
            "app:\n  name: SO-101-VLM\n  port: 8000\nstorage:\n  bucket: base-bucket\n  region: cn-beijing\n",
            encoding="utf-8",
        )
        local_yaml.write_text(
            "app:\n  port: 8123\nstorage:\n  bucket: local-bucket\n",
            encoding="utf-8",
        )
        env_file.write_text(
            "# comment\nSO101_OSS_BUCKET='dotenv-bucket'\nSO101_OSS_ACCESS_KEY_SECRET=\"sec-123\"\n",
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
        assert cfg1.storage.bucket == "dotenv-bucket"
        assert cfg1.storage.access_key_secret == "sec-123"
        assert cfg1.storage.region == "cn-beijing"

        # 2. 进程环境变量优先级高于 .env
        cfg2 = load_app_config(
            config_path=base_yaml,
            local_config_path=local_yaml,
            env_file=env_file,
            environ={"SO101_PORT": "9001", "SO101_OSS_BUCKET": "env-bucket"},
        )
        assert cfg2.app.port == 9001
        assert cfg2.storage.bucket == "env-bucket"
