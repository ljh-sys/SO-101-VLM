"""PostgreSQL + S3/OSS 云端存储单元测试（使用内存 FakeS3 与独立隔离测试 Schema）。"""
from __future__ import annotations

import json
import shutil
import tempfile
import uuid
import zipfile
from pathlib import Path
from typing import Any

import numpy as np
import torch
from safetensors.torch import save_file

from so101.dataset.recorder import _make_dry_run_jpeg
from so101.dataset.schema import RecordedFrame
from so101.dataset.store import DatasetStore
from so101.policy import registry as policy_registry
from so101.repositories.database import Database
from so101.repositories.dataset_repo import DatasetRepository
from so101.repositories.policy_repo import PolicyRepository
from so101.repositories.user_repo import UserRepository
from so101.storage.config import _mask_secret


class FakeS3Storage:
    """严格模拟 S3ObjectStorage 接口的内存对象存储。"""

    def __init__(self, bucket: str = "so-101-vlm") -> None:
        self.bucket = bucket
        self.objects: dict[str, bytes] = {}
        self.download_calls: int = 0

    def full_key(self, rel_path: str) -> str:
        return "/".join(p for p in str(rel_path).replace("\\", "/").split("/") if p)

    def put_bytes(self, rel_path: str, data: bytes, *, content_type: str | None = None) -> str:
        k = self.full_key(rel_path)
        self.objects[k] = bytes(data)
        return k

    def put_text(self, rel_path: str, text: str, *, content_type: str | None = None) -> str:
        return self.put_bytes(rel_path, text.encode("utf-8"), content_type=content_type)

    def put_file(self, rel_path: str, local_path: Path, *, content_type: str | None = None) -> str:
        return self.put_bytes(rel_path, Path(local_path).read_bytes(), content_type=content_type)

    def get_bytes(self, rel_path: str) -> bytes:
        k = self.full_key(rel_path)
        if k not in self.objects:
            raise FileNotFoundError(k)
        return self.objects[k]

    def get_text(self, rel_path: str) -> str:
        return self.get_bytes(rel_path).decode("utf-8")

    def download_file(self, rel_path: str, local_path: Path) -> Path:
        self.download_calls += 1
        data = self.get_bytes(rel_path)
        local_path.parent.mkdir(parents=True, exist_ok=True)
        local_path.write_bytes(data)
        return local_path

    def head(self, rel_path: str) -> dict[str, Any] | None:
        k = self.full_key(rel_path)
        if k not in self.objects:
            return None
        return {"key": k, "rel_path": k, "size": len(self.objects[k]), "etag": "fake"}

    def exists(self, rel_path: str) -> bool:
        return self.full_key(rel_path) in self.objects

    def delete(self, rel_path: str) -> None:
        self.objects.pop(self.full_key(rel_path), None)

    def copy_object(self, src_rel: str, dst_rel: str) -> str:
        data = self.get_bytes(src_rel)
        return self.put_bytes(dst_rel, data)

    def list_objects(self, rel_prefix: str = "") -> list[dict[str, Any]]:
        pref = self.full_key(rel_prefix)
        if pref and not pref.endswith("/"):
            pref += "/"
        out = []
        for k, v in sorted(self.objects.items()):
            if not pref or k.startswith(pref):
                out.append({"key": k, "rel_path": k, "size": len(v), "etag": "fake"})
        return out

    def delete_prefix(self, rel_prefix: str) -> int:
        objs = self.list_objects(rel_prefix)
        for o in objs:
            self.objects.pop(o["key"], None)
        return len(objs)

    def presign_get_url(self, rel_path: str, **kwargs: Any) -> str:
        return f"https://{self.bucket}.oss-cn-beijing.aliyuncs.com/{self.full_key(rel_path)}?signed=1"


def _make_frames(n: int = 20) -> list[RecordedFrame]:
    return [
        RecordedFrame(
            timestamp_s=i / 30.0,
            state=[float(i), -10.0, 20.0, 30.0, 0.0, 50.0],
            gripper_goal_pct=45.0,
            jpeg_bytes=_make_dry_run_jpeg(i),
        )
        for i in range(n)
    ]


def test_secret_masking() -> None:
    assert _mask_secret("") == ""
    assert _mask_secret("abcd") == "****"
    masked = _mask_secret("1234567890abcdef")
    assert masked.startswith("123") and masked.endswith("def") and "*" in masked


def test_dataset_store_postgres_plus_oss_full_lifecycle() -> None:
    db = Database(schema=f"test_ds_{uuid.uuid4().hex[:10]}")
    try:
        UserRepository(db).ensure_user(user_id="u_vlm123", username="vlm123", password="testpassword")
        repo = DatasetRepository(db)
        fake_s3 = FakeS3Storage("so-101-vlm")
        store = DatasetStore(repo=repo, storage=fake_s3)

        ds = store.create_dataset(name="云端网球", task="把小球拿起来", slug="cloud_tennis", target_episodes=10)
        assert ds["slug"] == "cloud_tennis"
        assert ds["path"] == "oss://so-101-vlm/datasets/cloud_tennis"
        assert fake_s3.exists("datasets/cloud_tennis/meta/info.json")

        ep0 = store.commit_episode("cloud_tennis", _make_frames(20), session_id="s0", steps=3, summary="ep0")
        ep1 = store.commit_episode("cloud_tennis", _make_frames(24), session_id="s1", steps=3, summary="ep1")
        assert ep0["episode_index"] == 0
        assert ep1["episode_index"] == 1

        # 视频直链 URL 校验
        vtarget = store.get_episode_video_target("cloud_tennis", 0)
        assert vtarget["mode"] == "url"
        assert vtarget["url"].startswith("https://so-101-vlm.oss-cn-beijing.aliyuncs.com/")

        # 云端读取轨迹
        traj = store.read_episode_trajectory("cloud_tennis", 1)
        assert traj["length"] == 24

        # 云端全量体检通过
        val = store.validate_dataset("cloud_tennis")
        assert val["ok"], f"unexpected issues: {val}"
        assert val["checked_episodes"] == 2
        assert val["checked_frames"] == 44

        # 导出 LeRobot v3.0 分片压缩包（验证多条拼接 MP4、分片 Parquet、tasks.parquet、episodes parquet 与 stats.json）
        import tarfile
        import pyarrow.parquet as pq

        tar_v30 = store.build_export_tar_gz("cloud_tennis", version="v3.0")
        try:
            assert tar_v30.is_file() and tar_v30.stat().st_size > 1024
            with tempfile.TemporaryDirectory() as ext_dir:
                with tarfile.open(tar_v30, "r:gz") as tf:
                    tf.extractall(ext_dir)
                root_v30 = Path(ext_dir) / "cloud_tennis"
                info_v30 = json.loads((root_v30 / "meta/info.json").read_text(encoding="utf-8"))
                assert info_v30["codebase_version"] == "v3.0"
                assert info_v30["total_episodes"] == 2
                assert info_v30["total_frames"] == 44
                assert info_v30["data_path"] == "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
                assert info_v30["video_path"] == "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"

                stats_v30 = json.loads((root_v30 / "meta/stats.json").read_text(encoding="utf-8"))
                assert stats_v30["action"]["count"] == [44]
                assert stats_v30["observation.state"]["count"] == [44]
                assert "observation.images.wrist" in stats_v30

                tasks_tbl = pq.read_table(root_v30 / "meta/tasks.parquet")
                assert tasks_tbl.column("task_index").to_pylist() == [0]
                assert tasks_tbl.column("task").to_pylist() == ["把小球拿起来"]
                assert b"pandas" in (tasks_tbl.schema.metadata or {})

                ep_tbl = pq.read_table(root_v30 / "meta/episodes/chunk-000/file-000.parquet")
                assert ep_tbl.num_rows == 2
                assert ep_tbl.column("dataset_from_index").to_pylist() == [0, 20]
                assert ep_tbl.column("dataset_to_index").to_pylist() == [20, 44]
                from_ts = ep_tbl.column("videos/observation.images.wrist/from_timestamp").to_pylist()
                to_ts = ep_tbl.column("videos/observation.images.wrist/to_timestamp").to_pylist()
                assert from_ts[0] == 0.0 and to_ts[0] > 0.0
                assert abs(from_ts[1] - to_ts[0]) < 1e-5
                assert to_ts[1] > from_ts[1]

                data_tbl = pq.read_table(root_v30 / "data/chunk-000/file-000.parquet")
                assert data_tbl.num_rows == 44
                assert data_tbl.column("index").to_pylist() == list(range(44))

                vid_v30 = root_v30 / "videos/observation.images.wrist/chunk-000/file-000.mp4"
                assert vid_v30.is_file() and vid_v30.stat().st_size > 1024
        finally:
            tar_v30.unlink(missing_ok=True)

        # 删除第 0 条后自动重排并保持云端体检通过
        after_del = store.delete_episode("cloud_tennis", 0)
        assert after_del["total_episodes"] == 1
        assert after_del["total_frames"] == 24
        val2 = store.validate_dataset("cloud_tennis")
        assert val2["ok"], f"unexpected issues after delete: {val2}"

        # 导出压缩包包含标准 LeRobot v2.1 结构
        tar_path = store.build_export_tar_gz("cloud_tennis", version="v2.1")
        try:
            assert tar_path.is_file() and tar_path.stat().st_size > 1024
        finally:
            tar_path.unlink(missing_ok=True)

        # 删除整个数据集会同时清空 PostgreSQL 与 OSS 前缀
        store.delete_dataset("cloud_tennis")
        assert store.list_datasets() == []
        assert fake_s3.list_objects("datasets/cloud_tennis") == []
    finally:
        db.drop_schema()


def test_policy_registry_oss_zip_upload_and_tmp_cache() -> None:
    db = Database(schema=f"test_pol_{uuid.uuid4().hex[:10]}")
    UserRepository(db).ensure_user(user_id="u_vlm123", username="vlm123", password="testpassword")
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        repo = PolicyRepository(db)
        fake_s3 = FakeS3Storage("so-101-vlm")

        # 构造最小合法 ACT .zip 压缩包
        pkg_dir = tmp_path / "pkg" / "pretrained_model"
        pkg_dir.mkdir(parents=True)
        cfg = {
            "type": "act",
            "vision_backbone": "resnet18",
            "chunk_size": 25,
            "n_action_steps": 25,
            "input_features": {
                "observation.state": {"type": "STATE", "shape": [6]},
                "observation.images.wrist": {"type": "VISUAL", "shape": [3, 224, 224]},
            },
            "output_features": {"action": {"type": "ACTION", "shape": [6]}},
        }
        (pkg_dir / "config.json").write_text(json.dumps(cfg), encoding="utf-8")
        save_file({"dummy": torch.zeros(2, 2)}, str(pkg_dir / "model.safetensors"))
        (tmp_path / "pkg" / "README.txt").write_text("Test ACT Model", encoding="utf-8")

        zip_path = tmp_path / "sample_act.zip"
        with zipfile.ZipFile(zip_path, "w") as zf:
            for f in (tmp_path / "pkg").rglob("*"):
                if f.is_file():
                    zf.write(f, arcname=f.relative_to(tmp_path / "pkg").as_posix())

        model_id = "unit_test_cloud_act"
        cache_dir = policy_registry.MODEL_CACHE_ROOT / model_id
        shutil.rmtree(cache_dir, ignore_errors=True)
        try:
            meta = policy_registry.upload_model_zip(
                zip_path,
                filename="sample_act.zip",
                model_id=model_id,
                repo=repo,
                storage=fake_s3,
            )
            assert meta["id"] == model_id
            assert meta["path"] == f"oss://so-101-vlm/models/{model_id}"
            assert fake_s3.exists(f"models/{model_id}/pretrained_model/model.safetensors")

            listed = policy_registry.list_local_models(repo=repo)
            assert len(listed) == 1 and listed[0]["id"] == model_id

            # 首次加载从 OSS 拉取到 /tmp 缓存
            d1 = policy_registry.resolve_pretrained_dir(model_id, repo=repo, storage=fake_s3)
            assert (d1 / "config.json").is_file()
            calls_after_first = fake_s3.download_calls
            assert calls_after_first >= 2

            # 二次加载命中 /tmp 缓存，零重复下载
            d2 = policy_registry.resolve_pretrained_dir(model_id, repo=repo, storage=fake_s3)
            assert d2 == d1
            assert fake_s3.download_calls == calls_after_first

            # 删除模型会同步清理 PostgreSQL、OSS 与 /tmp 缓存
            policy_registry.delete_model(model_id, repo=repo, storage=fake_s3)
            assert policy_registry.list_local_models(repo=repo) == []
            assert fake_s3.list_objects(f"models/{model_id}") == []
            assert not cache_dir.exists()
        finally:
            shutil.rmtree(cache_dir, ignore_errors=True)
            db.drop_schema()
