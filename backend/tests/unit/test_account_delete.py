"""测试账号彻底删除：云端 OSS 前缀清空、数据库删除、本地缓存清理、内存缓存驱逐与危险前缀拦截。"""
from __future__ import annotations

import tempfile
from pathlib import Path

from so101.core.auth import DEFAULT_PRIMARY_USER_ID
from so101.kinematics import fk as fk_mod
from so101.kinematics import gripper as gripper_mod
from so101.services.account_service import _is_safe_oss_prefix, purge_user_account


class _FakeUserRepo:
    def __init__(self, users: dict[str, dict]) -> None:
        self.users = dict(users)
        self.deleted_ids: list[str] = []

    def get_by_id(self, uid: str):
        return self.users.get(uid)

    def delete_user(self, uid: str):
        self.deleted_ids.append(uid)
        return self.users.pop(uid)


class _FakeListRepo:
    def __init__(self, items: list[dict]) -> None:
        self.items = items

    def list_all(self, *, user_id: str | None = None):
        return list(self.items)


class _FakeOSS:
    def __init__(self) -> None:
        self.endpoint = "https://oss-cn-beijing.aliyuncs.com"
        self.bucket = "so-101-vlm"
        self.prefix = ""
        self.deleted_prefixes: list[str] = []

    def delete_prefix(self, rel_prefix: str) -> int:
        self.deleted_prefixes.append(rel_prefix)
        return 12


def test_safe_oss_prefix_rejects_root_and_unsafe_paths() -> None:
    assert _is_safe_oss_prefix("") is False
    assert _is_safe_oss_prefix("/") is False
    assert _is_safe_oss_prefix("users") is False
    assert _is_safe_oss_prefix("datasets/") is False
    assert _is_safe_oss_prefix("users/u_123/../other") is False
    assert _is_safe_oss_prefix("users/u_123") is True
    assert _is_safe_oss_prefix("datasets/my_ds") is True
    assert _is_safe_oss_prefix("models/act_v1") is True


def test_purge_non_primary_user_cleans_oss_db_local_and_memory_caches() -> None:
    uid = "u_arm02_test"
    urepo = _FakeUserRepo({uid: {"id": uid, "username": "arm02"}})
    drepo = _FakeListRepo([
        {"slug": "ds1", "storage_backend": "oss", "storage_prefix": f"users/{uid}/datasets/ds1"},
    ])
    prepo = _FakeListRepo([
        {"id": "m1", "storage_backend": "oss", "storage_prefix": f"users/{uid}/models/m1"},
    ])
    oss = _FakeOSS()

    # 预置内存缓存与本地模型缓存目录
    gripper_mod._cache[uid] = {"open_tick": 2800}
    gripper_mod._tip_tf_cache[uid] = [[1.0]]
    fk_mod._joint_calib_cache[uid] = {1: (1, 0.0)}

    with tempfile.TemporaryDirectory() as tmpdir:
        user_cache = Path(tmpdir) / uid
        (user_cache / "m1").mkdir(parents=True)
        (user_cache / "m1" / "weights.pt").write_text("dummy", encoding="utf-8")

        deleted, cleanup = purge_user_account(
            uid,
            u_repo=urepo,
            ds_repo=drepo,
            pm_repo=prepo,
            oss_clients=[oss],
            model_cache_root=Path(tmpdir),
        )
        assert deleted["username"] == "arm02"
        assert urepo.deleted_ids == [uid]
        # 非主账号整棵 users/{uid}/ 前缀合并清理，不重复删子前缀
        assert oss.deleted_prefixes == [f"users/{uid}/"]
        assert cleanup["oss_deleted_objects"] == 12
        assert cleanup["local_dirs_removed"] == 1
        assert not user_cache.exists()
        assert uid not in gripper_mod._cache
        assert uid not in gripper_mod._tip_tf_cache
        assert uid not in fk_mod._joint_calib_cache


def test_purge_primary_user_deletes_explicit_dataset_and_model_prefixes_only() -> None:
    uid = DEFAULT_PRIMARY_USER_ID
    urepo = _FakeUserRepo({uid: {"id": uid, "username": "vlm123"}})
    drepo = _FakeListRepo([
        {"slug": "tennis_pick", "storage_backend": "oss", "storage_prefix": "datasets/tennis_pick"},
    ])
    prepo = _FakeListRepo([
        {"id": "act_tennis", "storage_backend": "oss", "storage_prefix": "models/act_tennis"},
    ])
    oss = _FakeOSS()
    with tempfile.TemporaryDirectory() as tmpdir:
        _, cleanup = purge_user_account(
            uid,
            u_repo=urepo,
            ds_repo=drepo,
            pm_repo=prepo,
            oss_clients=[oss],
            model_cache_root=Path(tmpdir),
        )
        assert oss.deleted_prefixes == ["datasets/tennis_pick/", "models/act_tennis/"]
        assert cleanup["oss_deleted_objects"] == 24
