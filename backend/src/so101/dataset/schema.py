"""LeRobot Dataset v2.1 规范定义与 SO-101 关节状态/动作换算。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from so101 import kinematics
from so101.core import config
from so101.domain.servo import POSITION_CENTER, POSITION_MAX, POSITION_MIN

LEROBOT_CODEBASE_VERSION = "v2.1"
ROBOT_TYPE = "so101"
DEFAULT_FPS = 30
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
IMAGE_CHANNELS = 3
CHUNKS_SIZE = 1000
CAMERA_KEY = "observation.images.wrist"
RAW_VIDEO_KEY = "raw"
GLOBAL_VIDEO_DIR = "global"
GLOBAL_VIDEO_FILENAME = "overview.mp4"
DEPTH_CAMERA_KEY = "observation.images.wrist_depth"
DATASET_SCENE_TAGS: tuple[str, ...] = ("工业", "农业", "家庭服务")


def normalize_scene_tag(tag: str | None) -> str:
    """校验并规范化数据集单选场景标签（允许空字符串表示未设置）。"""
    if tag is None:
        return ""
    cleaned = str(tag).strip()
    if not cleaned:
        return ""
    if cleaned not in DATASET_SCENE_TAGS:
        allowed = " / ".join(DATASET_SCENE_TAGS)
        raise ValueError(f"不支持的场景标签: {cleaned!r}（仅支持：{allowed}）")
    return cleaned
JOINT_NAMES: list[str] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

DATASETS_ROOT = config.BACKEND_DIR / "datasets"
REGISTRY_ROOT = DATASETS_ROOT / ".registry"


@dataclass
class RecordedFrame:
    """单帧同步采集样本（统一 30Hz 网格）。"""

    timestamp_s: float
    state: list[float]  # 6D: J1..J5 deg, J6 gripper_pct [0..100]
    gripper_goal_pct: float | None  # 夹爪下发目标开度 [0..100]，用于保留夹紧过冲力
    jpeg_bytes: bytes
    depth_jpeg_bytes: bytes | None = None  # 可选：配对深度相机对齐伪彩深度帧


def ticks_to_state_vec(ticks: dict[int, int]) -> list[float]:
    """将 6 轴舵机刻度转换为 LeRobot SO-101 标准 6 维向量：J1..J5 标定角度(deg)，J6 夹爪开度(0..100%)。"""
    vec: list[float] = []
    for sid in range(1, 6):
        deg = kinematics.joint_tick_to_deg(sid, int(ticks.get(sid, POSITION_CENTER)))
        vec.append(round(float(deg), 4))
    g_tick = int(ticks.get(6, kinematics.gripper_open_tick()))
    g_pct = kinematics.gripper_tick_to_pct(g_tick)
    vec.append(round(float(g_pct), 4))
    return vec


def gripper_pct_to_tick(pct: float) -> int:
    """将夹爪开度百分比 [0..100] 反算为舵机刻度。"""
    clamped = max(0.0, min(100.0, float(pct)))
    open_t = kinematics.gripper_open_tick()
    close_t = kinematics.gripper_close_tick()
    raw = close_t + (open_t - close_t) * (clamped / 100.0)
    return max(POSITION_MIN, min(POSITION_MAX, int(round(raw))))


def state_vec_to_ticks(vec: list[float]) -> dict[int, int]:
    """将 6 维 LeRobot 向量反算为舵机刻度（用于开环真机 Replay 验收）。"""
    if len(vec) != 6:
        raise ValueError(f"期望 6 维关节向量，实际收到 {len(vec)} 维")
    ticks: dict[int, int] = {}
    for sid in range(1, 6):
        ticks[sid] = kinematics.joint_deg_to_tick(sid, float(vec[sid - 1]))
    ticks[6] = gripper_pct_to_tick(float(vec[5]))
    return ticks


def compute_actions(
    states: list[list[float]],
    gripper_goals_pct: list[float | None],
) -> list[list[float]]:
    """构造适合 ACT 训练的 30Hz 动作序列。

    - J1..J5（机械臂 5 轴）：采用下一步平滑位置 state[t+1]，匹配 STS3215 内部 1kHz 平滑曲线，
      避免下发远端路点造成的单帧大阶跃。
    - J6（夹爪）：若当前存在低于实测开度的闭合/持物指令（压紧过冲），保留实际闭合目标，
      防止 ACT 仅学到接触表面而夹不紧物体；其余时段用平滑下一步 state[t+1][5]。
    """
    n = len(states)
    if n == 0:
        return []
    actions: list[list[float]] = []
    for i in range(n):
        nxt = states[i + 1] if i + 1 < n else states[i]
        act = [float(nxt[j]) for j in range(5)]
        g_cur = float(states[i][5])
        g_nxt = float(nxt[5])
        g_goal = gripper_goals_pct[i] if i < len(gripper_goals_pct) else None
        if g_goal is not None and g_goal < (g_cur - 1.5):
            # 闭合施力或持物泄压阶段：保留向下压紧目标（不高于下一步实测开度）
            g_act = min(g_nxt, float(g_goal))
        else:
            g_act = g_nxt
        act.append(round(max(0.0, min(100.0, g_act)), 4))
        actions.append(act)
    return actions


def build_lerobot_info(
    *,
    total_episodes: int,
    total_frames: int,
    total_tasks: int = 1,
    fps: int = DEFAULT_FPS,
    width: int = IMAGE_WIDTH,
    height: int = IMAGE_HEIGHT,
    include_depth: bool = False,
) -> dict[str, Any]:
    """生成严格符合 LeRobot Dataset v2.1 规范的 meta/info.json（支持可选腕部深度图轨道）。"""
    total_chunks = max(1, (max(total_episodes, 1) - 1) // CHUNKS_SIZE + 1) if total_episodes > 0 else 0
    return {
        "codebase_version": LEROBOT_CODEBASE_VERSION,
        "robot_type": ROBOT_TYPE,
        "total_episodes": int(total_episodes),
        "total_frames": int(total_frames),
        "total_tasks": int(total_tasks),
        "total_videos": int(total_episodes),
        "total_chunks": int(total_chunks),
        "chunks_size": CHUNKS_SIZE,
        "fps": int(fps),
        "splits": {"train": f"0:{int(total_episodes)}"},
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
        "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
        "features": {
            "observation.state": {
                "dtype": "float32",
                "shape": [6],
                "names": list(JOINT_NAMES),
            },
            "action": {
                "dtype": "float32",
                "shape": [6],
                "names": list(JOINT_NAMES),
            },
            CAMERA_KEY: {
                "dtype": "video",
                "shape": [int(height), int(width), IMAGE_CHANNELS],
                "names": ["height", "width", "channels"],
                "info": {
                    "video.fps": float(fps),
                    "video.height": int(height),
                    "video.width": int(width),
                    "video.channels": IMAGE_CHANNELS,
                    "video.codec": "h264",
                    "video.pix_fmt": "yuv420p",
                    "video.is_depth_map": False,
                    "has_audio": False,
                },
            },
            **(
                {
                    DEPTH_CAMERA_KEY: {
                        "dtype": "video",
                        "shape": [int(height), int(width), IMAGE_CHANNELS],
                        "names": ["height", "width", "channels"],
                        "info": {
                            "video.fps": float(fps),
                            "video.height": int(height),
                            "video.width": int(width),
                            "video.channels": IMAGE_CHANNELS,
                            "video.codec": "h264",
                            "video.pix_fmt": "yuv420p",
                            "video.is_depth_map": True,
                            "has_audio": False,
                        },
                    }
                }
                if include_depth
                else {}
            ),
            "timestamp": {"dtype": "float32", "shape": [1], "names": None},
            "frame_index": {"dtype": "int64", "shape": [1], "names": None},
            "episode_index": {"dtype": "int64", "shape": [1], "names": None},
            "index": {"dtype": "int64", "shape": [1], "names": None},
            "task_index": {"dtype": "int64", "shape": [1], "names": None},
        },
    }
