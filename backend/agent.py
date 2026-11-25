"""Closed-loop Multimodal Embodied Agent for SO-101 Robotic Arm.

Synthesizes best practices from `yfbase/robot-agent` and `timzwu/robotics (06_general_llm)`:
1. True Closed-Loop Multi-Turn Execution:
   Observe fresh image + real URDF FK pose -> LLM issues ONE tool call ->
   Execute safely with LEAD_TICKS clamp & stall/holding feedback -> Re-observe fresh image.
2. Dual-Mode Tool Calling + JSON Fallback:
   Supports OpenAI `tools` (`move_to`, `move_relative`, `open_gripper`, `close_gripper`, `done`)
   with automatic structured-JSON fallback for proxies/models that emit JSON text.
3. Image History Pruning (`yfbase/robot-agent`):
   Retains only the 2 most recent camera images in active LLM context to keep latency low.
4. Physical Holding & Collision Feedback (`timzwu/06_general_llm`):
   Detects empty closure vs. object clamped (`holding=True/False`) and table/obstacle blocks (`blocked`).
5. Conflict-Free Shared Camera Capture (`camera_hub`) & `--dry-run` simulation support.
"""
from __future__ import annotations

import base64
import copy
import json
import logging
import math
import threading
import time
import urllib.error
import urllib.request
import uuid
from typing import Any, Callable

from fastapi import APIRouter, HTTPException
from fastapi.responses import Response
from pydantic import BaseModel, Field

import kinematics
import teach
from camera_hub import camera_hub
from servo_bus import POSITION_CENTER, ServoBus, ServoError

logger = logging.getLogger(__name__)

_agent_lock = threading.RLock()
_agent_running = False
_abort_requested = False

# Live background closed-loop session state
_run_state: dict[str, Any] = {
    "session_id": None,
    "running": False,
    "status": "idle",        # idle | running | success | failed | aborted | error
    "instruction": "",
    "dry_run": False,
    "step_count": 0,
    "max_steps": 15,
    "motion_s": 0.0,
    "max_motion_s": 45.0,
    "started_at": 0.0,
    "elapsed_s": 0.0,
    "summary": "",
    "error": "",
    "steps": [],             # list of step dicts for live UI rendering
}
_run_thread: threading.Thread | None = None
_session_images: dict[str, dict[int, bytes]] = {}


class AgentRunRequest(BaseModel):
    instruction: str = Field(..., min_length=1, max_length=600)
    max_steps: int = Field(15, ge=1, le=30)
    max_motion_s: float = Field(45.0, ge=5.0, le=120.0)
    dry_run: bool = False
    auto_cruise: bool = True
    camera_view: str = Field("front_facing", max_length=40)


class ManualCommandRequest(BaseModel):
    action: str = Field(..., min_length=1, max_length=20)
    value_mm: float = Field(20.0, ge=0.0, le=120.0)


class CruiseDescendRequest(BaseModel):
    cruise_z: float | None = None


AGENT_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "move_to",
            "description": (
                "Move the fingertip center point to an absolute pose (x_mm, y_mm, z_mm) in the robot base frame. "
                "+X is forward away from the arm base; +Y is the arm's own LEFT (-Y is arm's RIGHT); +Z is UP in base frame "
                "(can be negative below chassis deck; follow calibrated cruise_z in prompt and visually judge target descent/lift depth). "
                "5th axis wrist_roll is locked at 0 deg. Use pitch_deg=90 to point straight down. Returns achieved pose, unreachable, and blocked flags."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "x_mm": {"type": "number", "description": "Forward distance from base in mm (90..325)."},
                    "y_mm": {"type": "number", "description": "Lateral offset in mm (+Y is arm's LEFT, -Y is arm's RIGHT; -240..240)."},
                    "z_mm": {"type": "number", "description": "Height Z in robot base frame in mm (-160..260). Can be negative when arm sits on a chassis above tabletop."},
                    "pitch_deg": {"type": "number", "description": "Finger pitch below horizontal (90 = straight down, 45 = forward-down)."},
                    "why": {"type": "string", "description": "Brief reasoning for this move."},
                },
                "required": ["x_mm", "y_mm", "z_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "move_relative",
            "description": (
                "Move the fingertip straight along one Cartesian direction by distance_mm while preserving wrist pitch. "
                "Ideal for visual servoing alignment and controlled descent/lift."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "direction": {
                        "type": "string",
                        "enum": ["forward", "backward", "left", "right", "up", "down"],
                        "description": "forward(+X), backward(-X), left(+Y arm's left), right(-Y arm's right), up(+Z), down(-Z).",
                    },
                    "distance_mm": {"type": "number", "description": "Step distance in mm (5..120). Use larger steps when far, 10..20mm when fine-aligning."},
                    "why": {"type": "string", "description": "Brief reasoning for this step."},
                },
                "required": ["direction", "distance_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "open_gripper",
            "description": "Open the gripper jaws fully (100% open). Always open before descending onto an object.",
            "parameters": {
                "type": "object",
                "properties": {
                    "why": {"type": "string", "description": "Brief reason."},
                },
                "required": ["why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "close_gripper",
            "description": (
                "Close the gripper jaws to grasp an object and wait for physical contact/settle. "
                "Returns holding=true if jaws clamped onto an object (stopped > 10% open), or holding=false if jaws closed on empty air!"
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "why": {"type": "string", "description": "Brief reason."},
                },
                "required": ["why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "move_joints",
            "description": (
                "Directly command individual joint angles (degrees) or gripper_pct (0..100). Omitted joints stay unchanged. "
                "Useful when IK reaches edge limits or swinging shoulder_pan. 5th axis wrist_roll is locked at 0 deg (2048 tick) and cannot rotate."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "shoulder_pan": {"type": "number", "description": "Base pan deg [-105..105] (- is arm left +Y, + is arm right -Y)."},
                    "shoulder_lift": {"type": "number", "description": "Shoulder pitch deg [-95..88]."},
                    "elbow_flex": {"type": "number", "description": "Elbow flex deg [-92..95]."},
                    "wrist_flex": {"type": "number", "description": "Wrist pitch deg [-98..102]."},
                    "gripper_pct": {"type": "number", "description": "Optional jaw opening 0 (closed) .. 100 (open)."},
                    "why": {"type": "string", "description": "Brief reason."},
                },
                "required": ["why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "park_out_of_view",
            "description": (
                "Lift slightly if low and swing the arm aside out of the camera center view so you can inspect the tabletop clearly without arm occlusion."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "why": {"type": "string", "description": "Brief reason."},
                },
                "required": ["why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "done",
            "description": "Finish the task once visually verified (e.g. object picked up cleanly or placed at target), or stop if impossible.",
            "parameters": {
                "type": "object",
                "properties": {
                    "success": {"type": "boolean", "description": "True if the task succeeded, false if aborted/impossible."},
                    "summary": {"type": "string", "description": "Final summary of what happened."},
                },
                "required": ["success", "summary"],
            },
        },
    },
]


def _get_llm_config() -> dict[str, str]:
    conn = teach._db()
    with teach._conn_lock:
        rows = conn.execute(
            "SELECT key, value FROM settings WHERE key IN "
            "('llm_api_key', 'llm_base_url', 'llm_model', 'llm_provider', 'llm_system_prompt')"
        ).fetchall()
    cfg = {r["key"]: r["value"] for r in rows}
    if not cfg.get("llm_api_key"):
        raise HTTPException(status_code=400, detail="未配置大模型 API Key，请先到「设置」页面配置")
    return cfg


def _build_chat_endpoint(raw_base: str) -> str:
    base = (raw_base or "https://api.openai.com/v1").strip().rstrip("/")
    if base.endswith("/chat/completions"):
        return base
    if not base.endswith("/v1"):
        base += "/v1"
    return f"{base}/chat/completions"


def _placeholder_jpeg() -> bytes:
    return (
        b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00H\x00H\x00\x00\xff\xdb"
        b"\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n\x0c\x14\r\x0c"
        b"\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d\x1a\x1c\x1c $.' \",#\x1c\x1c"
        b"(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00"
        b"\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00\x00\x00\x00\x00\x00"
        b"\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08\t\n\x0b\xff\xda\x00\x08\x01\x01\x00\x00"
        b"?\x00\xbf\x00\xff\xd9"
    )


def capture_fresh_frame(
    after_seq: int = 0, timeout_s: float = 3.0, allow_placeholder: bool = False
) -> bytes:
    """Grab a fresh JPEG frame via CameraHub without interrupting browser streams."""
    try:
        return camera_hub.capture_fresh_jpeg(after_seq=after_seq, timeout_s=timeout_s)
    except Exception as exc:
        if allow_placeholder:
            logger.warning("Dry-Run 模式下相机不可用 (%s)，使用占位图", exc)
            return _placeholder_jpeg()
        raise RuntimeError(f"相机采集失败，已安全中止（避免盲目动作）: {exc}") from exc


def _prune_message_images(messages: list[dict[str, Any]], keep_last: int = 2) -> list[dict[str, Any]]:
    """Keep only the `keep_last` most recent user turns' images to prevent context bloat."""
    pruned = copy.deepcopy(messages)
    image_msg_indices: list[int] = []
    for idx, msg in enumerate(pruned):
        content = msg.get("content")
        if isinstance(content, list) and any(
            isinstance(part, dict) and part.get("type") == "image_url" for part in content
        ):
            image_msg_indices.append(idx)

    if len(image_msg_indices) <= keep_last:
        return pruned

    to_strip = set(image_msg_indices[:-keep_last])
    for idx in to_strip:
        new_parts = []
        for part in pruned[idx]["content"]:
            if isinstance(part, dict) and part.get("type") == "image_url":
                new_parts.append({"type": "text", "text": "[历史相机图像已压缩省略]"})
            else:
                new_parts.append(part)
        pruned[idx]["content"] = new_parts
    return pruned


_CAMERA_VIEW_HINTS: dict[str, str] = {
    "front_facing": (
        "【相机视角方位：正前对拍视角（相机置于桌子前方，正对机械臂底座回望）】\n"
        "- 机械臂底座位于画面深处；桌面物体位于底座前方桌面上（可能高于或低于底座原点 Z=0）。\n"
        "- 左右映射：画面**右侧** = 机械臂自身左侧 **+Y (left)**；画面**左侧** = 机械臂自身右侧 **-Y (right)**。\n"
        "- 前后深度映射：物体在画面中越靠下/越大（越贴近镜头）= 越靠前 **+X (forward)**；越往底座方向缩小 = 越靠后 **-X (backward)**。\n"
        "- 低空深度判别：先对齐左右再贴近目标上方做中低空复核——若爪尖在目标后方或被目标挡住，说明需 `forward`；若爪子垂在目标前方挡住了目标，说明过头需 `backward`。"
    ),
    "top_down_base_bottom": (
        "【相机视角方位：正上方俯视（底座在画面下边缘）】\n"
        "- 画面上方 = +X (forward)，画面下方 = -X (backward)\n"
        "- 画面左侧 = +Y (left)，画面右侧 = -Y (right)\n"
        "- 使夹爪黑影/中心投影在二维平面与目标中心重合，降到低空复核后再垂直下探。"
    ),
    "top_down_base_top": (
        "【相机视角方位：正上方俯视（底座在画面上边缘）】\n"
        "- 画面下方 = +X (forward)，画面上方 = -X (backward)\n"
        "- 画面右侧 = +Y (left)，画面左侧 = -Y (right)"
    ),
    "side_left": (
        "【相机视角方位：机械臂左侧旁视（从底座左侧看过去）】\n"
        "- 画面右/左对应前后 X 轴：靠近底座端为 -X，远离底座端为 +X；垂直上下对应 Z 轴。\n"
        "- 从该视角可清晰确认高度 Z，先对齐 X 与 Z 再确认横向 Y。"
    ),
    "side_right": (
        "【相机视角方位：机械臂右侧旁视（从底座右侧看过去）】\n"
        "- 远离底座端为 +X，靠近底座端为 -X；垂直上下对应 Z 轴。"
    ),
}


def _build_system_prompt(
    instruction: str,
    cruise_z: float,
    grasp_z: float,
    max_steps: int,
    camera_view: str = "front_facing",
    dry_run: bool = False,
) -> str:
    view_hint = _CAMERA_VIEW_HINTS.get(camera_view, _CAMERA_VIEW_HINTS["front_facing"])
    safe_clear_z = round(min(kinematics.Z_MAX_MM, max(cruise_z, grasp_z + 50.0)), 1)
    dry_note = (
        "\n【当前为 Dry-Run 仿真试跑模式】相机图像不会随虚拟机械臂移动而改变，请主要依据工具返回的 achieved 坐标和 holding 状态模拟完成全流程。"
        if dry_run
        else "\n【实机闭环要求】每次移动后你都会收到全新实拍画面！必须在画面中亲眼看到夹爪已经对准并把目标真正抓起离开桌面，配合 holding=true，才能调用 done(success=true)。"
    )
    return f"""你是 SO-101 五轴机械臂的闭环视觉控制大脑，通过实时相机画面与运动学/关节工具自主完成桌面操作任务。

【用户任务】
"{instruction}"

【物理坐标系与机械臂标定参数（单位：mm / deg，URDF 实测）】
- 机械臂底座原点位于安装基面 (Z = 0)；若底座架设在小车/增高台上，桌面与物体实际位于 **负 Z 区域**（请以用户实测标定高度为准，绝不假定 Z=0 才是桌面）。
- +X：机械臂正前方，推荐区间 [100, 290] mm；+Y：机械臂自身左侧，-Y：自身右侧，区间 [-220, 220] mm。
- +Z：垂直向上，安全区间 [-160, 220] mm；可达水平半径 R = sqrt(X^2 + Y^2) ∈ [90, 310] mm。
- 俯仰角 pitch_deg：90° = 指尖竖直朝下（默认），较小角度 = 前斜向下；roll_deg 控制两指张合朝向（0° 沿前后方向张合，±90° 沿左右方向张合）。
- **用户实机标定参考高度**：
  - 巡航/净空安全高度：`cruise_z = {cruise_z:.1f} mm`（安全越障越球净空高度 `Z ≥ {safe_clear_z:.1f} mm`，且夹爪在相机视野内）
  - 桌面抓取参考深度：`grasp_z = {grasp_z:.1f} mm`

{view_hint}

【易滚动目标（如网球）防碰与追抓规则】
1. **目标是活的（非固定，一碰就滚），严禁低空横扫**：
   - 球体受轻触即会在光滑桌面滚动！所有水平对准（`forward / backward / left / right`）必须在 **`Z ≥ {safe_clear_z:.1f} mm`（球冠上方安全净空）** 完成，切忌在贴近球体高度侧移把球扫滚；
   - 每次动作后**绝不沿用记忆里的旧坐标**，必须以最新画面重新确认球体当前位置。
2. **全张开纯垂降 -> 落位即抓**：
   - 先确认 `open_gripper` 100% 张开（避免半合指尖顶到球顶将球弹飞）；
   - 在 `{safe_clear_z:.1f} mm` 高度确认夹爪中心正对目标后，**保持 X/Y 不变纯粹垂直下探**至 `Z ≈ {grasp_z:.1f} mm`（`pitch_deg=90`）；
   - 到位后立即调用 `close_gripper()`，不要在桌面低空反复横移试探。
3. **无力传感器闭爪持物与脱靶重追**：
   - `close_gripper()` 后：`holding = true`（开度 > 10%）表示已夹住物体，请垂直上提（如 `move_relative("up", 60)`）并在下一帧目视确认离桌后再 `done(success=true)`；
   - `holding = false` 表示抓空或球已滚偏！严禁低空盲抓或直接结束，请立刻 `open_gripper()` -> 垂直升回 `{safe_clear_z:.1f} mm`（被遮挡则 `park_out_of_view()` 让开）-> 重新看图追对球体当前新位置。
4. **工具反馈（`achieved` 与 `joints_deg`）**：思考时间不计入运动预算；若 `blocked=true` 或 `position_mismatch_mm` 较大，说明遇到阻挡或限位，请先抬高并更换策略。
5. **禁止长篇推导与步数约束**：严禁在输出或思考中进行相机焦距/三角函数长篇推演或大段英文自言自语；请直接观察画面相对位置果断决策，`why` 用 1 句简明中文（40 字以内），每轮仅调用 **1 个工具**，总步数上限 {max_steps} 步。{dry_note}
"""


_TRANSIENT_HTTP_CODES = {429, 500, 502, 503, 504}
_TRANSIENT_MARKERS = ("rpm", "rate", "timeout", "temporarily", "overloaded", "thinking")


def _extract_json_fallback(text: str) -> tuple[str, dict[str, Any]] | None:
    """Parse fallback JSON action if a model outputs JSON text instead of OpenAI tool_calls."""
    clean = text.strip()
    if "```json" in clean:
        clean = clean.split("```json")[1].split("```")[0].strip()
    elif "```" in clean:
        clean = clean.split("```")[1].split("```")[0].strip()
    start = clean.find("{")
    end = clean.rfind("}")
    if start == -1 or end == -1 or end <= start:
        return None
    try:
        obj = json.loads(clean[start : end + 1])
    except json.JSONDecodeError:
        return None
    if not isinstance(obj, dict):
        return None
    if isinstance(obj.get("tool"), str):
        args = obj.get("args") or obj.get("arguments") or {}
        if isinstance(args, dict):
            return obj["tool"].strip(), args
    if isinstance(obj.get("name"), str) and isinstance(obj.get("arguments"), dict):
        return obj["name"].strip(), obj["arguments"]
    return None


def _call_llm_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
) -> dict[str, Any]:
    """Call OpenAI-compatible Chat Completions endpoint with tool definitions, image pruning & backoff retry."""
    endpoint = _build_chat_endpoint(cfg.get("llm_base_url", ""))
    pruned_messages = _prune_message_images(messages, keep_last=2)

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "messages": pruned_messages,
        "tools": AGENT_TOOLS,
        "tool_choice": "auto",
        "temperature": 0.2,
        "max_tokens": 4096,
    }

    t0 = time.monotonic()
    last_err: Exception | None = None
    data: dict[str, Any] | None = None
    backoff_delays = (0.8, 1.8, 3.2)

    for attempt in range(len(backoff_delays) + 1):
        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {cfg['llm_api_key']}",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=45) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            break
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            # Retry without `tools` if endpoint rejects `tools` parameter
            if "tools" in payload and exc.code in (400, 422) and "tool" in body.lower():
                payload.pop("tools", None)
                payload.pop("tool_choice", None)
                last_err = exc
                continue
            body_l = body.lower()
            is_transient = exc.code in _TRANSIENT_HTTP_CODES or any(m in body_l for m in _TRANSIENT_MARKERS)
            if is_transient and attempt < len(backoff_delays):
                last_err = exc
                time.sleep(backoff_delays[attempt])
                continue
            raise RuntimeError(f"大模型 API 请求失败 HTTP {exc.code}: {body[:300]}") from exc
        except Exception as exc:
            last_err = exc
            if attempt < len(backoff_delays):
                time.sleep(backoff_delays[attempt])
                continue

    if data is None:
        raise RuntimeError(f"大模型 API 请求异常: {last_err}")

    latency_ms = int((time.monotonic() - t0) * 1000)
    choice = (data.get("choices") or [{}])[0]
    message = choice.get("message") or {}
    content = (message.get("content") or "").strip()
    reasoning = (message.get("reasoning_content") or "").strip()
    tool_calls = message.get("tool_calls") or []

    if tool_calls:
        tc = tool_calls[0]
        fn = tc.get("function") or {}
        tool_name = str(fn.get("name", "")).strip()
        raw_args = fn.get("arguments", "{}")
        try:
            args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
        except json.JSONDecodeError:
            args = {}
        return {
            "latency_ms": latency_ms,
            "assistant_message": message,
            "tool_call_id": tc.get("id") or f"call_{uuid.uuid4().hex[:8]}",
            "has_native_tool_call": True,
            "tool_name": tool_name,
            "tool_args": args,
            "thought": args.get("why") or reasoning or content or f"调用 {tool_name}",
        }

    # Text fallback: try structured JSON extraction
    parsed = _extract_json_fallback(content)
    if parsed is not None:
        tool_name, args = parsed
        return {
            "latency_ms": latency_ms,
            "assistant_message": {"role": "assistant", "content": content},
            "tool_call_id": None,
            "has_native_tool_call": False,
            "tool_name": tool_name,
            "tool_args": args,
            "thought": args.get("why") or reasoning or content,
        }

    return {
        "latency_ms": latency_ms,
        "assistant_message": {"role": "assistant", "content": content},
        "tool_call_id": None,
        "has_native_tool_call": False,
        "tool_name": "",
        "tool_args": {},
        "thought": reasoning or content or "模型未返回有效工具调用",
    }


class _DryRunBus:
    """In-memory virtual SO-101 arm for offline Dry-Run loop testing without touching motors."""

    def __init__(self, initial_ticks: dict[int, int] | None = None) -> None:
        self.ticks = dict(initial_ticks or kinematics.SAFE_HOME_TICKS)
        self.holding_sim = False

    def snapshot_ticks(self) -> dict[int, int]:
        return dict(self.ticks)

    def move_to_ticks(self, target_ticks: dict[int, int]) -> kinematics.MotionResult:
        time.sleep(0.15)
        for sid in range(1, 7):
            if sid in target_ticks:
                self.ticks[sid] = int(target_ticks[sid])
        return kinematics.MotionResult(
            achieved_ticks=dict(self.ticks),
            achieved_pose=kinematics.fk_ticks(self.ticks),
            elapsed_s=0.15,
            blocked=False,
            aborted=False,
        )

    def gripper(self, open_gripper: bool) -> dict[str, Any]:
        time.sleep(0.1)
        pose = kinematics.fk_ticks(self.ticks)
        if open_gripper:
            self.ticks[6] = kinematics.GRIPPER_OPEN
            self.holding_sim = False
            return {
                "open": True,
                "gripper_tick": kinematics.GRIPPER_OPEN,
                "gripper_pct": 100.0,
                "holding": False,
                "load": 0,
                "elapsed_s": 0.1,
            }
        # In dry-run, simulate object held if near table grasp zone
        near_table = -10.0 <= pose["z_mm"] <= 35.0
        if near_table:
            sim_tick = 2160
            self.holding_sim = True
        else:
            sim_tick = kinematics.GRIPPER_CLOSE
            self.holding_sim = False
        self.ticks[6] = sim_tick
        return {
            "open": False,
            "gripper_tick": sim_tick,
            "gripper_pct": kinematics.gripper_tick_to_pct(sim_tick),
            "holding": self.holding_sim,
            "load": 180 if self.holding_sim else 20,
            "elapsed_s": 0.1,
        }


def _safe_move_to_preset(
    bus: ServoBus,
    start_ticks: dict[int, int],
    preset_ticks: dict[int, int],
    abort_fn: Callable[[], bool] | None = None,
    timeout_s: float = 5.5,
) -> tuple[bool, kinematics.MotionResult]:
    """Lift clear of chassis/table if Z < 35mm, then move safely to a preset tick pose."""
    ticks = dict(start_ticks)
    if all(abs(ticks.get(sid, 0) - preset_ticks[sid]) <= 22 for sid in range(1, 7)):
        return True, kinematics.MotionResult(
            achieved_ticks=ticks,
            achieved_pose=kinematics.fk_ticks(ticks),
            elapsed_s=0.0,
            blocked=False,
            aborted=False,
        )

    bus.sync_set_torque([1, 2, 3, 4, 5, 6], True)
    pose = kinematics.fk_ticks(ticks)
    if pose["z_mm"] < 35.0:
        lift_z = min(95.0, max(55.0, pose["z_mm"] + 65.0))
        sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
            pose["x_mm"], pose["y_mm"], lift_z, preferred_pitch_deg=85.0, roll_deg=0.0, seed_ticks=ticks
        )
        if sol_up is not None:
            mr_lift = kinematics.execute_safe_trajectory(
                bus,
                ticks,
                {**sol_up, 6: ticks.get(6, kinematics.GRIPPER_OPEN)},
                timeout_s=3.0,
                keep_vertical=False,
                abort_fn=abort_fn,
            )
            ticks = mr_lift.achieved_ticks

    mr = kinematics.execute_safe_trajectory(
        bus, ticks, preset_ticks, timeout_s=timeout_s, keep_vertical=False, abort_fn=abort_fn
    )
    return False, mr


def create_router(
    get_bus: Callable[[], ServoBus],
    get_ids: Callable[[], list[int]],
    get_servos: Callable[[], dict[str, Any]],
) -> APIRouter:
    router = APIRouter(prefix="/api/agent", tags=["agent"])

    def _get_current_ticks() -> dict[int, int]:
        servos = get_servos()
        ids = get_ids()
        ticks: dict[int, int] = {}
        for sid in ids:
            s = servos.get(str(sid), {})
            pos = s.get("position")
            if pos is not None:
                ticks[sid] = pos
        if not ticks:
            raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认连接正常")
        return ticks

    def _get_heights() -> tuple[float, float, float]:
        cruise_raw = teach.get_setting("cruise_height_z")
        grasp_raw = teach.get_setting("grasp_height_z")
        step_raw = teach.get_setting("step_size_mm")
        cruise_z = float(cruise_raw) if cruise_raw is not None else kinematics.DEFAULT_CRUISE_Z
        grasp_z = float(grasp_raw) if grasp_raw is not None else kinematics.DEFAULT_GRASP_Z
        step_mm = float(step_raw) if step_raw is not None else kinematics.DEFAULT_STEP_MM
        return cruise_z, grasp_z, step_mm

    def _append_step(session_id: str, step_record: dict[str, Any], img_bytes: bytes | None = None) -> None:
        idx = int(step_record["step"])
        if img_bytes is not None:
            _session_images.setdefault(session_id, {})[idx] = img_bytes
        with _agent_lock:
            _run_state["steps"].append(step_record)
            _run_state["step_count"] = idx
            _run_state["elapsed_s"] = round(time.monotonic() - _run_state["started_at"], 1)

    def _run_closed_loop_worker(session_id: str, req: AgentRunRequest, cfg: dict[str, str]) -> None:
        global _agent_running, _abort_requested
        cruise_z, grasp_z, _ = _get_heights()
        dry_arm: _DryRunBus | None = None
        bus: ServoBus | None = None
        final_status = "failed"
        final_summary = "未完成任务"

        try:
            if req.dry_run:
                try:
                    init_ticks = _get_current_ticks()
                except HTTPException:
                    init_ticks = dict(kinematics.SAFE_HOME_TICKS)
                dry_arm = _DryRunBus(init_ticks)
            else:
                bus = get_bus()
                init_ticks = _get_current_ticks()

            def read_ticks_now() -> dict[int, int]:
                if dry_arm is not None:
                    return dry_arm.snapshot_ticks()
                assert bus is not None
                return kinematics._read_arm_ticks(bus, init_ticks)

            close_commanded = False

            def execute_tool(tool_name: str, args: dict[str, Any], curr_ticks: dict[int, int]) -> tuple[dict[str, Any], float, bool, bool, bool]:
                """Execute one physical/virtual tool call.

                Returns (tool_output_dict, motion_elapsed_s, is_done, done_success, holding).
                """
                nonlocal close_commanded
                curr_pose = kinematics.fk_ticks(curr_ticks)
                if tool_name == "done":
                    ok = bool(args.get("success", False))
                    summary = str(args.get("summary") or ("任务已完成" if ok else "任务停止"))
                    return {"ok": True, "done": True, "success": ok, "summary": summary}, 0.0, True, ok, False

                if tool_name == "open_gripper":
                    close_commanded = False
                    res = dry_arm.gripper(True) if dry_arm is not None else kinematics.execute_gripper(bus, open_gripper=True, abort_fn=lambda: _abort_requested)  # type: ignore[arg-type]
                    new_ticks = read_ticks_now()
                    return {
                        "achieved": kinematics.fk_ticks(new_ticks),
                        "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
                        **res,
                    }, float(res["elapsed_s"]), False, False, False

                if tool_name == "close_gripper":
                    close_commanded = True
                    res = dry_arm.gripper(False) if dry_arm is not None else kinematics.execute_gripper(bus, open_gripper=False, abort_fn=lambda: _abort_requested)  # type: ignore[arg-type]
                    new_ticks = read_ticks_now()
                    return {
                        "achieved": kinematics.fk_ticks(new_ticks),
                        "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
                        **res,
                    }, float(res["elapsed_s"]), False, False, bool(res["holding"])

                if tool_name == "park_out_of_view":
                    if dry_arm is not None:
                        mr = dry_arm.move_to_ticks(kinematics.PARK_OUT_OF_VIEW_TICKS)
                    else:
                        assert bus is not None
                        _, mr = _safe_move_to_preset(
                            bus, curr_ticks, kinematics.PARK_OUT_OF_VIEW_TICKS, abort_fn=lambda: _abort_requested
                        )
                    return {
                        "parked": True,
                        "blocked": mr.blocked,
                        "aborted": mr.aborted,
                        "achieved": mr.achieved_pose,
                        "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
                    }, mr.elapsed_s, False, False, False

                safe_clear_z = min(kinematics.Z_MAX_MM, max(cruise_z, grasp_z + 48.0))

                def run_ticks(src_ticks: dict[int, int], dst_ticks: dict[int, int]) -> kinematics.MotionResult:
                    if dry_arm is not None:
                        return dry_arm.move_to_ticks(dst_ticks)
                    assert bus is not None
                    return kinematics.execute_safe_trajectory(
                        bus,
                        src_ticks,
                        dst_ticks,
                        timeout_s=4.5,
                        keep_vertical=False,
                        abort_fn=lambda: _abort_requested,
                    )

                target_xyz_meta: dict[str, float] | None = None
                ik_err = 0.0
                safety_note = ""
                total_elapsed = 0.0

                if tool_name == "move_joints":
                    joint_map = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll"}
                    updates = {sid: float(args[k]) for sid, k in joint_map.items() if args.get(k) is not None}
                    grip_pct = float(args["gripper_pct"]) if args.get("gripper_pct") is not None else None
                    if not updates and grip_pct is None:
                        return {"error": "move_joints 至少需指定一个关节角度或 gripper_pct", "achieved": curr_pose}, 0.0, False, False, False
                    target_ticks = kinematics.clamp_joint_targets(updates, grip_pct, curr_ticks)
                    if grip_pct is not None:
                        close_commanded = grip_pct < 60.0
                    mr = run_ticks(curr_ticks, target_ticks)
                    total_elapsed = mr.elapsed_s
                else:
                    # Compute target coordinates for move_to / move_relative
                    if tool_name == "move_to":
                        tx = float(args.get("x_mm", curr_pose["x_mm"]))
                        ty = float(args.get("y_mm", curr_pose["y_mm"]))
                        tz = float(args.get("z_mm", curr_pose["z_mm"]))
                        pitch = float(args.get("pitch_deg", 90.0))
                        roll = float(args.get("roll_deg", 0.0))
                    elif tool_name == "move_relative":
                        direction = str(args.get("direction", "")).strip().lower()
                        dist = max(5.0, min(120.0, float(args.get("distance_mm", 20.0))))
                        tx, ty = curr_pose["x_mm"], curr_pose["y_mm"]
                        tz = max(kinematics.Z_FLOOR_MM, curr_pose["z_mm"])
                        pitch = 90.0 if curr_pose["pitch_deg"] > 65.0 else curr_pose["pitch_deg"]
                        roll = curr_pose["roll_deg"]
                        if direction in ("forward", "向前"):
                            tx += dist
                        elif direction in ("backward", "向后"):
                            tx -= dist
                        elif direction in ("left", "向左"):
                            ty += dist
                        elif direction in ("right", "向右"):
                            ty -= dist
                        elif direction in ("up", "向上", "抬起"):
                            tz += dist
                        elif direction in ("down", "向下", "下探"):
                            tz -= dist
                        else:
                            return {"error": f"不支持的移动方向: {direction}", "achieved": curr_pose}, 0.0, False, False, False
                    else:
                        return {"error": f"未知工具: {tool_name}", "achieved": curr_pose}, 0.0, False, False, False

                    xy_dist = math.hypot(tx - curr_pose["x_mm"], ty - curr_pose["y_mm"])
                    low_zone_z = safe_clear_z - 5.0
                    # Prevent diagonal or low horizontal sweeps from knocking a rolling ball off position
                    if not close_commanded and xy_dist > 15.0 and (curr_pose["z_mm"] < low_zone_z or tz < low_zone_z):
                        step_ticks = dict(curr_ticks)
                        if curr_pose["z_mm"] < low_zone_z:
                            sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
                                curr_pose["x_mm"], curr_pose["y_mm"], safe_clear_z, pitch, roll, step_ticks
                            )
                            if sol_up is not None:
                                up_target = {**step_ticks, **sol_up, 6: kinematics.GRIPPER_OPEN}
                                mr_up = run_ticks(step_ticks, up_target)
                                total_elapsed += mr_up.elapsed_s
                                step_ticks = mr_up.achieved_ticks
                        # Keep lateral adjustment above ball crown if model used sideways move_relative while low
                        travel_z = safe_clear_z if (tool_name == "move_relative" or tz >= low_zone_z) else tz
                        if tool_name == "move_relative" and tz < low_zone_z:
                            tz = safe_clear_z
                            safety_note = f"为防低空横扫撞滚球体，已先抬升至安全净空高度 Z={safe_clear_z:.1f}mm 再平移，请观察新画面后垂直下探"
                        if tz < low_zone_z:
                            # First translate horizontally at safe_clear_z, then plunge vertically to tz
                            sol_xy, _, msg_xy = kinematics.solve_ik_flexible_pitch(tx, ty, safe_clear_z, pitch, roll, step_ticks)
                            if sol_xy is not None:
                                mr_xy = run_ticks(step_ticks, {**step_ticks, **sol_xy, 6: kinematics.GRIPPER_OPEN})
                                total_elapsed += mr_xy.elapsed_s
                                step_ticks = mr_xy.achieved_ticks
                        sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                            tx, ty, travel_z if tz >= low_zone_z else tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=step_ticks
                        )
                        if sol is None:
                            cur_after = kinematics.fk_ticks(step_ticks)
                            return {
                                "unreachable": True,
                                "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                                "achieved": cur_after,
                            }, round(total_elapsed, 2), False, False, False
                        target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
                        target_ticks = {**step_ticks, **sol, 6: kinematics.GRIPPER_OPEN}
                        mr = run_ticks(step_ticks, target_ticks)
                        total_elapsed += mr.elapsed_s
                    else:
                        sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                            tx, ty, tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=curr_ticks
                        )
                        if sol is None:
                            return {
                                "unreachable": True,
                                "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                                "achieved": curr_pose,
                            }, 0.0, False, False, False

                        target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
                        target_ticks = dict(curr_ticks)
                        target_ticks.update(sol)
                        # Auto-open jaws when plunging toward ball grasp zone so half-closed jaws don't pop the ball
                        if not close_commanded and tz <= grasp_z + 25.0:
                            target_ticks[6] = kinematics.GRIPPER_OPEN
                        mr = run_ticks(curr_ticks, target_ticks)
                        total_elapsed = mr.elapsed_s

                holding_now = (
                    close_commanded
                    and kinematics.GRIPPER_HOLD_MIN <= mr.achieved_ticks.get(6, kinematics.GRIPPER_OPEN) <= kinematics.GRIPPER_HOLD_MAX
                )
                ap = mr.achieved_pose
                mismatch_mm = (
                    round(
                        math.sqrt(
                            (ap["x_mm"] - target_xyz_meta["x_mm"]) ** 2
                            + (ap["y_mm"] - target_xyz_meta["y_mm"]) ** 2
                            + (ap["z_mm"] - target_xyz_meta["z_mm"]) ** 2
                        ),
                        1,
                    )
                    if target_xyz_meta is not None
                    else 0.0
                )
                out: dict[str, Any] = {
                    "unreachable": False,
                    "blocked": mr.blocked,
                    "aborted": mr.aborted,
                    "ik_error_mm": ik_err,
                    "position_mismatch_mm": mismatch_mm,
                    "achieved": ap,
                    "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
                    "holding": holding_now,
                }
                if target_xyz_meta is not None:
                    out["target"] = target_xyz_meta
                if safety_note:
                    out["safety_note"] = safety_note
                return out, round(total_elapsed, 2), False, False, holding_now

            # Optional pre-step: move cleanly to cruise hover if requested
            if req.auto_cruise:
                c_ticks = read_ticks_now()
                target_c, _ = kinematics.adjust_to_cruise_height(c_ticks, cruise_z)
                if dry_arm is not None:
                    dry_arm.move_to_ticks(target_c)
                elif bus is not None:
                    kinematics.execute_safe_trajectory(
                        bus, c_ticks, target_c, timeout_s=3.5, abort_fn=lambda: _abort_requested
                    )
                    time.sleep(0.15)

            system_prompt = _build_system_prompt(
                req.instruction,
                cruise_z,
                grasp_z,
                req.max_steps,
                camera_view=req.camera_view,
                dry_run=req.dry_run,
            )
            messages: list[dict[str, Any]] = [{"role": "system", "content": system_prompt}]

            step_idx = 0
            last_seq = camera_hub.current_seq()
            no_tool_strikes = 0
            last_motion_alert = ""

            while step_idx < req.max_steps:
                if _abort_requested:
                    final_status = "aborted"
                    final_summary = "用户主动触发急停中断"
                    break

                with _agent_lock:
                    motion_used = float(_run_state["motion_s"])
                if motion_used >= req.max_motion_s:
                    final_status = "failed"
                    final_summary = f"达到总运动时间预算上限 ({req.max_motion_s:.0f}s)"
                    break

                # Wait for a fresh frame captured AFTER the previous move finished (never feed fake image on real hardware)
                img_bytes = capture_fresh_frame(
                    after_seq=last_seq if step_idx > 0 else 0,
                    timeout_s=2.5,
                    allow_placeholder=req.dry_run,
                )
                last_seq = camera_hub.current_seq()
                b64_img = base64.b64encode(img_bytes).decode("utf-8")

                curr_ticks = read_ticks_now()
                curr_pose = kinematics.fk_ticks(curr_ticks)
                curr_joints = kinematics.joints_deg_from_ticks(curr_ticks)
                holding_est = (
                    close_commanded
                    and kinematics.GRIPPER_HOLD_MIN <= curr_ticks.get(6, kinematics.GRIPPER_OPEN) <= kinematics.GRIPPER_HOLD_MAX
                )
                alert_line = f"- {last_motion_alert}\n" if last_motion_alert else ""
                state_text = (
                    f"第 {step_idx + 1}/{req.max_steps} 步观测：\n"
                    f"- 当前指尖位姿：{json.dumps(curr_pose, ensure_ascii=False)}\n"
                    f"- 当前关节角度：{json.dumps(curr_joints, ensure_ascii=False)}\n"
                    f"- 夹爪估计持物：{holding_est} (开度 {curr_pose['gripper_pct']}%)\n"
                    f"- 剩余运动时间预算：{max(0.0, req.max_motion_s - motion_used):.1f}s\n"
                    f"{alert_line}"
                    "请结合最新画面与状态，调用 1 个最合适的控制工具。"
                )
                last_motion_alert = ""

                messages.append(
                    {
                        "role": "user",
                        "content": [
                            {"type": "text", "text": state_text},
                            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64_img}"}},
                        ],
                    }
                )

                llm_res = _call_llm_step(cfg, messages)
                # Silent single recovery if model spent tokens on prose instead of emitting a tool call
                if not llm_res["tool_name"] and not _abort_requested:
                    nudge_msgs = messages + [
                        {
                            "role": "user",
                            "content": "不要输出大段文字分析或公式推导，请立即调用 1 个最合适的工具（move_relative / move_to / open_gripper / close_gripper / park_out_of_view / done）。",
                        }
                    ]
                    retry_res = _call_llm_step(cfg, nudge_msgs)
                    if retry_res["tool_name"]:
                        llm_res = retry_res

                step_idx += 1
                tool_name = llm_res["tool_name"]
                tool_args = llm_res["tool_args"]
                thought = llm_res["thought"]
                latency_ms = llm_res["latency_ms"]

                if _abort_requested:
                    final_status = "aborted"
                    final_summary = "模型推理期间收到急停指令"
                    break

                if not tool_name:
                    no_tool_strikes += 1
                    # Keep history free of huge truncated prose to avoid derailing the next turn
                    messages.append({"role": "assistant", "content": "（上一轮仅输出文本未触发工具）"})
                    messages.append(
                        {
                            "role": "user",
                            "content": "请务必直接调用 1 个工具（如 move_relative / move_to / open_gripper / close_gripper / done），不要再输出纯文本。",
                        }
                    )
                    _append_step(
                        session_id,
                        {
                            "step": step_idx,
                            "tool": "no_tool",
                            "args": {},
                            "thought": thought,
                            "result": {"error": "未输出工具调用"},
                            "xyz": {"x": curr_pose["x_mm"], "y": curr_pose["y_mm"], "z": curr_pose["z_mm"]},
                            "holding": holding_est,
                            "blocked": False,
                            "latency_ms": latency_ms,
                            "image_url": f"/api/agent/step_image/{session_id}/{step_idx}",
                        },
                        img_bytes,
                    )
                    if no_tool_strikes >= 3:
                        final_status = "failed"
                        final_summary = "大模型连续 3 次未返回有效工具调用"
                        break
                    continue

                no_tool_strikes = 0
                tool_out, move_s, is_done, done_ok, holding_now = execute_tool(tool_name, tool_args, curr_ticks)

                if tool_name == "close_gripper" and not holding_now:
                    last_motion_alert = (
                        "【抓空重追提醒】上步闭爪未夹住（holding=false），易滚物体可能已被轻碰并滚离原位！"
                        "请先张开夹爪并升回安全净空高度，依据本次最新画面重新确定物体当前新位置。"
                    )
                elif tool_out.get("blocked"):
                    last_motion_alert = (
                        "【阻挡告警】上步运动受阻（blocked=true），物体可能被碰滚移位或触底，请先抬高并以最新画面重新定位。"
                    )

                with _agent_lock:
                    _run_state["motion_s"] = round(float(_run_state["motion_s"]) + move_s, 2)

                after_pose = tool_out.get("achieved") or kinematics.fk_ticks(read_ticks_now())
                blocked_flag = bool(tool_out.get("blocked", False))

                step_record = {
                    "step": step_idx,
                    "tool": tool_name,
                    "args": tool_args,
                    "thought": thought,
                    "result": tool_out,
                    "xyz": {
                        "x": after_pose.get("x_mm", 0.0),
                        "y": after_pose.get("y_mm", 0.0),
                        "z": after_pose.get("z_mm", 0.0),
                    },
                    "holding": holding_now,
                    "blocked": blocked_flag,
                    "latency_ms": latency_ms,
                    "move_s": move_s,
                    "image_url": f"/api/agent/step_image/{session_id}/{step_idx}",
                }
                _append_step(session_id, step_record, img_bytes)

                try:
                    teach.add_agent_step(
                        session_id=session_id,
                        step_index=step_idx,
                        tool_name=tool_name,
                        tool_args_json=json.dumps(tool_args, ensure_ascii=False),
                        thought=thought,
                        result_json=json.dumps(tool_out, ensure_ascii=False),
                        tcp_xyz=(
                            float(step_record["xyz"]["x"]),
                            float(step_record["xyz"]["y"]),
                            float(step_record["xyz"]["z"]),
                        ),
                        holding=holding_now,
                        blocked=blocked_flag,
                        latency_ms=latency_ms,
                    )
                except Exception as exc:
                    logger.warning("记录 agent_step 失败: %s", exc)

                if is_done:
                    final_status = "success" if done_ok else "failed"
                    final_summary = str(tool_out.get("summary", ""))
                    break

                # Feed tool execution output back into LLM conversation
                if llm_res["has_native_tool_call"]:
                    messages.append(llm_res["assistant_message"])
                    messages.append(
                        {
                            "role": "tool",
                            "tool_call_id": llm_res["tool_call_id"],
                            "content": json.dumps(tool_out, ensure_ascii=False),
                        }
                    )
                else:
                    messages.append(llm_res["assistant_message"])
                    messages.append(
                        {
                            "role": "user",
                            "content": f"工具 `{tool_name}` 执行结果: {json.dumps(tool_out, ensure_ascii=False)}",
                        }
                    )

            else:
                final_status = "failed"
                final_summary = f"达到最大步数限制 ({req.max_steps} 步) 未结束"

        except Exception as exc:
            logger.exception("Agent 闭环执行异常")
            final_status = "error"
            final_summary = f"执行异常: {exc}"
            with _agent_lock:
                _run_state["error"] = str(exc)
        finally:
            try:
                teach.finish_agent_session(
                    session_id, final_status, final_summary, int(_run_state["step_count"])
                )
            except Exception:
                pass
            with _agent_lock:
                _run_state["running"] = False
                _run_state["status"] = final_status
                _run_state["summary"] = final_summary
                _run_state["elapsed_s"] = round(time.monotonic() - _run_state["started_at"], 1)
                _agent_running = False

    @router.get("/state")
    def get_agent_state() -> dict[str, Any]:
        ticks = _get_current_ticks()
        pose = kinematics.fk_ticks(ticks)
        cruise_z, grasp_z, step_mm = _get_heights()
        g_tick = ticks.get(6, kinematics.GRIPPER_OPEN)
        g_pct = kinematics.gripper_tick_to_pct(g_tick)
        return {
            "running": _agent_running,
            "servos": ticks,
            "cartesian": {"x": pose["x_mm"], "y": pose["y_mm"], "z": pose["z_mm"]},
            "pose": pose,
            "cruise_height_z": cruise_z,
            "grasp_height_z": grasp_z,
            "step_size_mm": step_mm,
            "at_cruise_height": abs(pose["z_mm"] - cruise_z) <= 8.0,
            "gripper_open": g_pct >= 60.0,
            "holding": kinematics.GRIPPER_HOLD_MIN <= g_tick <= kinematics.GRIPPER_HOLD_MAX,
        }

    @router.post("/run")
    def start_closed_loop_run(req: AgentRunRequest) -> dict[str, Any]:
        global _agent_running, _abort_requested, _run_thread
        cfg = _get_llm_config()
        if not req.dry_run:
            # Verify serial connection & live servo ticks before spawning background thread
            get_bus()
            _get_current_ticks()

        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在运行闭环任务中，请先停止或等待完成")
            _agent_running = True
            _abort_requested = False

            session_id = uuid.uuid4().hex[:12]
            _session_images[session_id] = {}
            # Keep memory bounded: discard image caches older than 5 sessions
            while len(_session_images) > 5:
                oldest = next(iter(_session_images))
                if oldest != session_id:
                    _session_images.pop(oldest, None)

            _run_state.update(
                {
                    "session_id": session_id,
                    "running": True,
                    "status": "running",
                    "instruction": req.instruction,
                    "dry_run": req.dry_run,
                    "step_count": 0,
                    "max_steps": req.max_steps,
                    "motion_s": 0.0,
                    "max_motion_s": req.max_motion_s,
                    "started_at": time.monotonic(),
                    "elapsed_s": 0.0,
                    "summary": "",
                    "error": "",
                    "steps": [],
                }
            )

        teach.create_agent_session(session_id, req.instruction, cfg["llm_model"], dry_run=req.dry_run)
        _run_thread = threading.Thread(
            target=_run_closed_loop_worker,
            args=(session_id, req, cfg),
            daemon=True,
        )
        _run_thread.start()
        return {"ok": True, "session_id": session_id}

    @router.get("/run/status")
    def get_run_status() -> dict[str, Any]:
        with _agent_lock:
            snapshot = copy.deepcopy(_run_state)
            if snapshot["running"] and snapshot["started_at"]:
                snapshot["elapsed_s"] = round(time.monotonic() - snapshot["started_at"], 1)
            return snapshot

    @router.get("/step_image/{session_id}/{step_idx}")
    def get_step_image(session_id: str, step_idx: int) -> Response:
        img = _session_images.get(session_id, {}).get(step_idx)
        if img is None:
            raise HTTPException(status_code=404, detail="该步图像已过期或不存在")
        return Response(content=img, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @router.get("/sessions")
    def list_sessions() -> dict[str, Any]:
        return {"ok": True, "sessions": teach.get_recent_agent_sessions(12)}

    @router.get("/sessions/{session_id}")
    def get_session_detail(session_id: str) -> dict[str, Any]:
        detail = teach.get_agent_session_detail(session_id)
        if detail is None:
            raise HTTPException(status_code=404, detail="未找到该会话记录")
        return {"ok": True, **detail}

    @router.post("/stop")
    def stop_agent() -> dict[str, Any]:
        global _abort_requested, _agent_running
        _abort_requested = True
        _agent_running = False
        with _agent_lock:
            _run_state["running"] = False
            if _run_state["status"] == "running":
                _run_state["status"] = "aborted"
                _run_state["summary"] = "收到急停指令，已中断"
        return {"ok": True, "message": "已下发急停中断信号"}

    def _run_preset_motion(preset_ticks: dict[int, int], already_msg: str, ok_msg: str, warn_prefix: str) -> dict[str, Any]:
        global _agent_running, _abort_requested
        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在运行中")
            _agent_running = True
            _abort_requested = False
        try:
            bus = get_bus()
            ticks = _get_current_ticks()
            already, mr = _safe_move_to_preset(bus, ticks, preset_ticks, abort_fn=lambda: _abort_requested)
            if already:
                return {"ok": True, "already_home": True, "blocked": False, "message": already_msg, "pose": mr.achieved_pose}
            final_err = max(abs(mr.achieved_ticks[sid] - preset_ticks[sid]) for sid in range(1, 7))
            blocked = mr.blocked or final_err > 45
            return {
                "ok": True,
                "already_home": False,
                "blocked": blocked,
                "elapsed_s": mr.elapsed_s,
                "message": ok_msg if not blocked else f"{warn_prefix}偏差 {final_err} ticks",
                "pose": mr.achieved_pose,
            }
        finally:
            _agent_running = False

    @router.post("/reset")
    def safe_reset_arm() -> dict[str, Any]:
        """Safely clear low obstacles then move directly to fixed SAFE_HOME_TICKS."""
        return _run_preset_motion(
            kinematics.SAFE_HOME_TICKS, "机械臂已位于固定安全归位点", "机械臂已到达固定安全归位点", "归位"
        )

    @router.post("/park")
    def park_arm_out_of_view() -> dict[str, Any]:
        """Lift cleanly and swing the arm aside out of camera center view."""
        return _run_preset_motion(
            kinematics.PARK_OUT_OF_VIEW_TICKS, "机械臂已处于让开视野位置", "机械臂已侧移让开相机视野", "让位"
        )

    @router.post("/cruise_descend")
    def descend_to_cruise(req: CruiseDescendRequest | None = None) -> dict[str, Any]:
        """Move arm smoothly to taught cruise height with vertical gripper."""
        global _agent_running, _abort_requested
        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在运行中")
            _agent_running = True
            _abort_requested = False
        try:
            bus = get_bus()
            ticks = _get_current_ticks()
            taught_cruise_z, _, _ = _get_heights()
            cruise_z = req.cruise_z if (req and req.cruise_z is not None) else taught_cruise_z
            target_ticks, new_xyz = kinematics.adjust_to_cruise_height(ticks, cruise_z)
            mr = kinematics.execute_safe_trajectory(
                bus, ticks, target_ticks, timeout_s=3.5, keep_vertical=False, abort_fn=lambda: _abort_requested
            )
            return {
                "ok": True,
                "cruise_height_z": cruise_z,
                "new_xyz": {
                    "x": mr.achieved_pose["x_mm"],
                    "y": mr.achieved_pose["y_mm"],
                    "z": mr.achieved_pose["z_mm"],
                },
                "blocked": mr.blocked,
                "target_servos": mr.achieved_ticks,
            }
        finally:
            _agent_running = False

    @router.post("/manual_command")
    def execute_manual_command(req: ManualCommandRequest) -> dict[str, Any]:
        global _agent_running, _abort_requested
        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在运行中，请先等待或停止")
            _agent_running = True
            _abort_requested = False

        try:
            bus = get_bus()
            ticks = _get_current_ticks()
            current_xyz = kinematics.estimate_cartesian_position(ticks)
            cruise_z, grasp_z, _ = _get_heights()
            action_clean = req.action.strip().lower()

            # Direct gripper commands use physical holding detection
            if action_clean in ("闭爪", "抓爪", "抓取", "close", "grip"):
                gres = kinematics.execute_gripper(bus, open_gripper=False)
                new_xyz = kinematics.estimate_cartesian_position(_get_current_ticks())
                msg = "闭合夹爪：检测到已稳稳夹持物体" if gres["holding"] else "闭合夹爪完成（未检测到夹持物体）"
                return {
                    "ok": True,
                    "description": msg,
                    "action": req.action,
                    "value_mm": 0,
                    "holding": gres["holding"],
                    "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                    "after": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                }

            if action_clean in ("张爪", "松爪", "open", "release"):
                kinematics.execute_gripper(bus, open_gripper=True)
                new_xyz = kinematics.estimate_cartesian_position(_get_current_ticks())
                return {
                    "ok": True,
                    "description": "张开末端夹爪",
                    "action": req.action,
                    "value_mm": 0,
                    "holding": False,
                    "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                    "after": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                }

            target_ticks, _, desc = kinematics.parse_and_apply_command(
                req.action, req.value_mm, ticks, cruise_z=cruise_z, grasp_z=grasp_z
            )
            if target_ticks is None:
                raise HTTPException(status_code=400, detail=desc)

            mr = kinematics.execute_safe_trajectory(
                bus, ticks, target_ticks, timeout_s=2.5, keep_vertical=False, abort_fn=lambda: _abort_requested
            )
            return {
                "ok": True,
                "description": desc + (" (遇到阻挡)" if mr.blocked else ""),
                "action": req.action,
                "value_mm": req.value_mm,
                "elapsed_s": mr.elapsed_s,
                "blocked": mr.blocked,
                "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                "after": {
                    "x": mr.achieved_pose["x_mm"],
                    "y": mr.achieved_pose["y_mm"],
                    "z": mr.achieved_pose["z_mm"],
                },
                "target_servos": mr.achieved_ticks,
            }
        finally:
            _agent_running = False

    return router
