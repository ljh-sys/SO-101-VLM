"""多账号鉴权（一账号一套设备）与数据隔离单元测试。"""
from __future__ import annotations

import uuid

from so101.agent.state import AgentRunState
from so101.core.auth import (
    DEFAULT_PRIMARY_USER_ID,
    LoginRateLimiter,
    create_access_token,
    hash_password,
    reset_request_user,
    set_request_user,
    verify_access_token,
    verify_password,
    verify_token_for_user,
)
from so101.core.crypto import decrypt_secret, encrypt_secret, is_encrypted_secret
from so101.dataset.store import DatasetStore
from so101.repositories.agent_repo import AgentRepository
from so101.repositories.database import Database
from so101.repositories.dataset_repo import DatasetRepository
from so101.repositories.policy_repo import PolicyRepository
from so101.repositories.settings_repo import SettingsRepository
from so101.repositories.teach_repo import TeachRepository
from so101.repositories.user_repo import UserRepository
from so101.repositories.vertical_repo import VerticalRepository
from tests.unit.test_cloud_storage import FakeS3Storage


def test_password_hash_and_signed_token() -> None:
    h = hash_password("vlm123321")
    assert verify_password("vlm123321", h)
    assert not verify_password("wrong_pwd", h)

    # 默认 30 天长登录 Token（含 token_version）
    long_tok = create_access_token("u_vlm123", "vlm123", token_version=2)
    claims = verify_access_token(long_tok)
    assert claims is not None
    assert claims["user_id"] == "u_vlm123"
    assert claims["username"] == "vlm123"
    assert claims["token_version"] == 2
    assert claims["exp"] > 0
    assert verify_access_token(long_tok + "tampered") is None

    # ttl_s=0 支持永不超时模式
    perm_tok = create_access_token("u_vlm123", "vlm123", ttl_s=0)
    perm_claims = verify_access_token(perm_tok)
    assert perm_claims is not None and perm_claims["exp"] == 0

    # 显式传入过期 TTL 时按预期拒绝
    expired_tok = create_access_token("u_vlm123", "vlm123", ttl_s=-10)
    assert verify_access_token(expired_tok) is None


def test_rate_limiter_secret_crypto_and_agent_state_isolation() -> None:
    # 1. 登录防爆破限流
    rl = LoginRateLimiter(max_attempts=3, window_s=60, lockout_s=120)
    assert rl.check("10.0.0.1", "vlm123") == (True, 0)
    assert rl.record_failure("10.0.0.1", "vlm123") == (False, 2)
    assert rl.record_failure("10.0.0.1", "vlm123") == (False, 1)
    locked, sec = rl.record_failure("10.0.0.1", "vlm123")
    assert locked is True and sec == 120
    allowed, rem = rl.check("10.0.0.1", "vlm123")
    assert allowed is False and rem > 0
    rl.record_success("10.0.0.1", "vlm123")
    assert rl.check("10.0.0.1", "vlm123") == (True, 0)

    # 2. 敏感密钥 Fernet 加密落库与明文向后兼容
    enc = encrypt_secret("sk-test-secret-999")
    assert is_encrypted_secret(enc)
    assert "sk-test-secret-999" not in enc
    assert decrypt_secret(enc) == "sk-test-secret-999"
    assert encrypt_secret(enc) == enc  # 幂等不重复加密
    assert decrypt_secret("legacy-plaintext-key") == "legacy-plaintext-key"

    # 3. AgentRunState 内存态与截图多账号隔离
    st = AgentRunState()
    st.begin("sess_a", "抓取网球", False, 30.0, owner_user_id="u_a")
    st.append_step("sess_a", {"step": 1, "tool": "move"}, images={"primary": b"jpeg_a"})
    assert st.snapshot(user_id="u_a")["session_id"] == "sess_a"
    assert st.snapshot(user_id="u_b")["session_id"] is None
    assert st.image("sess_a", 1, "primary", user_id="u_a") == b"jpeg_a"
    assert st.image("sess_a", 1, "primary", user_id="u_b") is None
    st.finish("success", "done", session_id="sess_a")
    st.clear_if_idle_for_other_user("u_b")
    assert st.image("sess_a", 1, "primary", user_id="u_a") is None


def test_multi_account_complete_device_isolation() -> None:
    db = Database(schema=f"test_auth_{uuid.uuid4().hex[:10]}")
    try:
        users = UserRepository(db)
        settings = SettingsRepository(db)
        teach = TeachRepository(db)
        vertical = VerticalRepository(db, settings)
        agent = AgentRepository(db)
        ds_repo = DatasetRepository(db)
        pol_repo = PolicyRepository(db)
        fake_s3 = FakeS3Storage("so-101-vlm")
        ds_store = DatasetStore(repo=ds_repo, storage=fake_s3)

        u1 = users.create_user(username="vlm123", password="vlm123321", device_label="1号设备")
        u2 = users.create_user(username="colleague01", password="secret123", device_label="2号设备")
        assert u1["id"] == DEFAULT_PRIMARY_USER_ID
        assert u2["id"] != u1["id"]
        assert users.authenticate("vlm123", "vlm123321") is not None
        assert users.authenticate("vlm123", "wrong") is None

        # 账号 1 写入一套完整设备数据
        t1 = set_request_user(u1["id"], u1["username"])
        try:
            settings.set("serial_port", "/dev/ttyACM0")
            teach.ensure_home([1, 2, 3, 4, 5, 6])
            teach.create_action("取网球点", {"1": 2000, "2": 1800})
            vertical.add_sample(1800, 2200, 2600, 2048)
            agent.create_session("sess_u1", "抓小球", "qwen-vl")
            ds_store.create_dataset(name="网球1号", task="抓小球", slug="tennis_demo")
            pol_repo.upsert(
                {
                    "id": "act_v1",
                    "name": "act_v1",
                    "created_at": "2026-12-02 10:00:00",
                    "updated_at": "2026-12-02 10:00:00",
                }
            )
            assert ds_store.dataset_prefix("tennis_demo") == "datasets/tennis_demo"
        finally:
            reset_request_user(t1)

        # 账号 2 完全看不到账号 1 的私有设备/数采数据，但全局共享策略模型对所有账号可见
        t2 = set_request_user(u2["id"], u2["username"])
        try:
            assert settings.get("serial_port") is None
            assert teach.list_actions() == []
            assert vertical.get_samples() == []
            assert agent.recent_sessions() == []
            assert ds_store.list_datasets() == []
            shared_models = pol_repo.list_all()
            assert len(shared_models) == 1 and shared_models[0]["id"] == "act_v1"

            settings.set("serial_port", "/dev/ttyUSB0")
            teach.ensure_home([1, 2, 3, 4, 5, 6])
            ds2 = ds_store.create_dataset(name="同事数据集", task="叠方块", slug="tennis_demo")
            assert ds2["path"].startswith(f"oss://so-101-vlm/users/{u2['id']}/datasets/tennis_demo")
        finally:
            reset_request_user(t2)

        # 回到账号 1 核对配置毫发无损
        t1_again = set_request_user(u1["id"], u1["username"])
        try:
            assert settings.get("serial_port") == "/dev/ttyACM0"
            assert len(teach.list_actions()) == 2
            assert len(ds_store.list_datasets()) == 1
            assert ds_store.get_dataset("tennis_demo")["name"] == "网球1号"
        finally:
            reset_request_user(t1_again)

        # 修改密码后 token_version 递增，旧 Token 立即失效，新 Token 正常生效
        old_tok = create_access_token(u2["id"], u2["username"], token_version=u2["token_version"])
        assert verify_token_for_user(old_tok, users, use_cache=True)[1] is not None
        new_ver = users.change_password(u2["id"], old_password="secret123", new_password="newpass456")
        assert new_ver == u2["token_version"] + 1
        assert verify_token_for_user(old_tok, users, use_cache=True)[1] is None
        new_tok = create_access_token(u2["id"], u2["username"], token_version=new_ver)
        assert verify_token_for_user(new_tok, users, use_cache=True)[1] is not None
        users.bump_token_version(u2["id"])
        assert verify_token_for_user(new_tok, users, use_cache=True)[1] is None
        assert users.authenticate("colleague01", "secret123") is None
        assert users.authenticate("colleague01", "newpass456") is not None

        # 账号管理 CRUD、关键词检索、统计汇总与级联删除验证（无管理员门槛，任意账号均可增删改查任意账号）
        listed_all = users.list_users_with_stats()
        assert len(listed_all) == 2
        by_name = {x["username"]: x for x in listed_all}
        assert by_name["vlm123"]["stats"]["actions"] == 2
        assert by_name["vlm123"]["stats"]["sessions"] == 1
        assert by_name["vlm123"]["stats"]["datasets"] == 1
        assert by_name["vlm123"]["stats"]["models"] == 1
        assert len(users.list_users_with_stats(keyword="2号设备")) == 1

        # 任意账号可修改任意设备账号的名称、备注与重置密码
        u2_updated = users.update_user_admin(
            u2["id"],
            username="arm_02",
            display_name="2号机械臂",
            device_label="实验室B区",
            new_password="resetpass789",
        )
        assert u2_updated["username"] == "arm_02"
        assert u2_updated["display_name"] == "2号机械臂"
        assert users.authenticate("arm_02", "resetpass789") is not None

        # 任意账号均可删除任意账号（含级联清除其名下数据）
        users.delete_user(u2["id"])
        assert users.get_by_id(u2["id"]) is None
        assert users.count() == 1
        users.delete_user(u1["id"])
        assert users.count() == 0
    finally:
        db.drop_schema()



def test_register_disabled_and_admin_only_user_management() -> None:
    """自助注册应被禁止；仅 is_admin=True 账号可执行账号列表、新增、修改与删除（无硬编码）。"""
    from unittest.mock import patch
    from fastapi import HTTPException, Response
    from so101.api.routers import auth as auth_router

    db = Database(schema=f"test_admin_rbac_{uuid.uuid4().hex[:8]}")
    try:
        users = UserRepository(db)
        admin_u = users.create_user(username="boss_01", password="pass123456", display_name="boss", device_label="管理端", is_admin=True)
        normal_u = users.create_user(username="worker_01", password="pass123456", display_name="worker", device_label="设备A", is_admin=False)

        with patch.object(auth_router, "user_repo", users):
            # 1. 自助注册接口固定返回 403
            try:
                auth_router.register()
                raise AssertionError("register should raise HTTPException 403")
            except HTTPException as exc_reg:
                assert exc_reg.status_code == 403

            # 2. 普通用户无法查看/新增/修改/删除/强制下线账号
            t_norm = set_request_user(normal_u["id"], normal_u["username"])
            try:
                for fn in (
                    lambda: auth_router.list_accounts(),
                    lambda: auth_router.create_account(
                        auth_router.ManageCreateUserRequest(username="new_dev", password="password123")
                    ),
                    lambda: auth_router.update_account(
                        normal_u["id"],
                        auth_router.ManageUpdateUserRequest(device_label="越权修改"),
                        request=None,  # type: ignore[arg-type]
                        response=Response(),
                    ),
                    lambda: auth_router.force_logout_account(normal_u["id"], response=Response()),
                    lambda: auth_router.delete_account(normal_u["id"], response=Response()),
                ):
                    try:
                        fn()
                        raise AssertionError("Non-admin call should raise HTTPException 403")
                    except HTTPException as exc:
                        assert exc.status_code == 403
            finally:
                reset_request_user(t_norm)

            # 3. 管理员可以查看、新增、修改任意账号
            t_adm = set_request_user(admin_u["id"], admin_u["username"])
            try:
                res_list = auth_router.list_accounts()
                assert res_list["ok"] is True
                assert res_list["total"] == 2

                res_create = auth_router.create_account(
                    auth_router.ManageCreateUserRequest(
                        username="device_02",
                        password="password123",
                        device_label="设备B",
                    )
                )
                assert res_create["ok"] is True
                created_id = res_create["user"]["id"]
                assert res_create["user"]["is_admin"] is False

                res_upd = auth_router.update_account(
                    created_id,
                    auth_router.ManageUpdateUserRequest(device_label="设备B-已修改"),
                    request=None,  # type: ignore[arg-type]
                    response=Response(),
                )
                assert res_upd["user"]["device_label"] == "设备B-已修改"
            finally:
                reset_request_user(t_adm)
    finally:
        db.drop_schema()


def test_shared_policy_model_delete_only_admin_or_uploader() -> None:
    """任意账号上传的策略模型全局可见，但仅管理员与上传者本人可以删除。"""
    from so101.policy import registry as policy_registry

    db = Database(schema=f"test_pol_perm_{uuid.uuid4().hex[:8]}")
    try:
        users = UserRepository(db)
        pol_repo = PolicyRepository(db)
        fake_s3 = FakeS3Storage("so-101-vlm")

        admin_u = users.create_user(username="adm_01", password="pass123456", is_admin=True)
        owner_u = users.create_user(username="owner_01", password="pass123456", is_admin=False)
        other_u = users.create_user(username="other_01", password="pass123456", is_admin=False)

        # owner_01 上传两个共享模型
        t_owner = set_request_user(owner_u["id"], owner_u["username"])
        try:
            for mid in ("m_self_del", "m_admin_del"):
                pol_repo.upsert({"id": mid, "name": mid, "storage_prefix": f"models/{mid}"})
                fake_s3.put_text(f"models/{mid}/pretrained_model/config.json", "{}")
            listed_owner = policy_registry.list_local_models(repo=pol_repo, u_repo=users)
            assert len(listed_owner) == 2
            assert all(m["can_delete"] is True for m in listed_owner)
            assert all(m["uploaded_by"] == "owner_01" for m in listed_owner)
        finally:
            reset_request_user(t_owner)

        # other_01 可见但无删除权限
        t_other = set_request_user(other_u["id"], other_u["username"])
        try:
            listed_other = policy_registry.list_local_models(repo=pol_repo, u_repo=users)
            assert len(listed_other) == 2
            assert all(m["can_delete"] is False for m in listed_other)
            try:
                policy_registry.delete_model("m_self_del", repo=pol_repo, storage=fake_s3, u_repo=users)
                raise AssertionError("Non-owner non-admin should be rejected")
            except PermissionError:
                pass
        finally:
            reset_request_user(t_other)

        # 上传者本人可以删除自己的模型
        t_owner2 = set_request_user(owner_u["id"], owner_u["username"])
        try:
            policy_registry.delete_model("m_self_del", repo=pol_repo, storage=fake_s3, u_repo=users)
            assert pol_repo.get("m_self_del") is None
        finally:
            reset_request_user(t_owner2)

        # 管理员可以删除其他账号上传的模型
        t_adm = set_request_user(admin_u["id"], admin_u["username"])
        try:
            listed_adm = policy_registry.list_local_models(repo=pol_repo, u_repo=users)
            assert len(listed_adm) == 1 and listed_adm[0]["can_delete"] is True
            policy_registry.delete_model("m_admin_del", repo=pol_repo, storage=fake_s3, u_repo=users)
            assert pol_repo.get("m_admin_del") is None
        finally:
            reset_request_user(t_adm)
    finally:
        db.drop_schema()
