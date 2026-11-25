"""LLM Agent orchestration module for SO-101 robotic arm.

Implements the user's 2D Two-Point Visual Servoing Architecture:
1. Translates 3D visual perception into a 2D plane with two points:
   - Point A: Target Object (物品点 A)
   - Point B: Gripper TCP (夹爪点 B)
2. LLM acts purely as the brain with ZERO numerical calculation/math.
   Issues pure 2-word commands: 向前, 向后, 向左, 向右, 下探, 闭爪, 抬起, 张爪, 完成.
3. Automatically descends to taught cruise height (Z_cruise) before planar servoing.
4. Maintains Joint 5 locked at 2048 and Joint 4 vertical downwards at all times.
5. On Point A & B coincidence: issues 下探 -> 闭爪 -> 抬起.
"""
from __future__ import annotations

import base64
import json
import logging
import sqlite3
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Callable

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

import kinematics
import teach
from servo_bus import ServoBus

logger = logging.getLogger(__name__)

DB_PATH = Path(__file__).resolve().parent / "database" / "teach.db"

_agent_lock = threading.RLock()
_agent_running = False
_abort_requested = False


class AgentInstructionRequest(BaseModel):
    instruction: str = Field(..., min_length=1, max_length=500)
    auto_execute: bool = True


class ManualCommandRequest(BaseModel):
    action: str = Field(..., min_length=1, max_length=20)
    value_mm: float = Field(20.0, ge=0.0, le=60.0)


class CruiseDescendRequest(BaseModel):
    cruise_z: float | None = None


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


def capture_stream_frame(timeout_s: float = 4.0) -> bytes:
    """Fetch current JPEG frame from local MJPEG camera stream."""
    url = "http://127.0.0.1:8000/api/camera/stream?rotate=0"
    req = urllib.request.Request(url)
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as stream:
            buf = b""
            for _ in range(60):
                chunk = stream.read(4096)
                if not chunk:
                    break
                buf += chunk
                start = buf.find(b"\xff\xd8")
                end = buf.find(b"\xff\xd9", start)
                if start != -1 and end != -1:
                    return buf[start : end + 2]
    except Exception as exc:
        logger.warning("抓取相机流失败: %s", exc)

    # Fallback placeholder 1x1 black JPEG if camera is unavailable
    return (
        b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00H\x00H\x00\x00\xff\xdb"
        b"\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n\x0c\x14\r\x0c"
        b"\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d\x1a\x1c\x1c $.' \",#\x1c\x1c"
        b"(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00"
        b"\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00\x00\x00\x00\x00\x00"
        b"\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08\t\n\x0b\xff\xda\x00\x08\x01\x01\x00\x00"
        b"?\x00\xbf\x00\xff\xd9"
    )


def call_multimodal_llm_twoword(
    instruction: str,
    image_bytes: bytes,
    cartesian_pos: tuple[float, float, float],
    servos: dict[int, int],
    cruise_z: float,
    grasp_z: float,
) -> dict[str, Any]:
    """Query multimodal LLM for pure 2-word actions based on 2D two-point alignment."""
    cfg = _get_llm_config()
    b64_image = base64.b64encode(image_bytes).decode("utf-8")
    x, y, z = cartesian_pos
    gripper_state = "张开" if servos.get(6, 2700) > 2300 else "闭合"

    prompt = f"""你是一个智能机械臂视觉控制系统的大脑。
你正在通过摄像头观察工作台平面。

【核心理念与控制规则】
1. 将视野视为一个二维平面直角坐标系，不考虑高度（高度已由系统固定在巡航高度，末端始终保持垂直向下）。
2. 平面上有两个关键点：
   - 【点 A】目标物品（例如桌面上的球体或物品）
   - 【点 B】机械臂末端夹爪（俯视视点下的夹爪中心投影）
3. 你的任务是充当纯决策大脑，【不进行任何数值计算或毫米测量】，只根据点 A 与点 B 的相对方位，发出纯 2 字原子指令，使点 B 与点 A 在平面上重合。
4. 当点 A 与点 B 视觉重合后，下发【下探】指令；到位后下发【闭爪】指令抓牢物品；最后下发【抬起】指令拿取。

【当前工作状态】
- 用户指令任务："{instruction}"
- 末端当前平面参考位姿：X={x:.1f}mm, Y={y:.1f}mm, 当前高度 Z={z:.1f}mm (示教巡航高度: {cruise_z:.1f}mm)
- 夹爪状态：{gripper_state}

【严格限制的可用 2 字指令集合】
- 向前：夹爪向前方靠近物品
- 向后：夹爪向后方移动
- 向左：夹爪向左方靠近物品
- 向右：夹爪向右方靠近物品
- 下探：两点已在平面重合！机械臂自动张开夹爪并垂直下探至抓取高度
- 闭爪：机械臂夹爪闭合抓紧目标物品
- 抬起：机械臂垂直向上抬起拿起物品
- 张爪：张开夹爪释放物品
- 完成：抓取搬运任务全部完成

【输出格式要求】
请直接返回纯 JSON 对象（不要包裹多余解说）：
{{
  "thought": "简短分析点A(物品)与点B(夹爪)在平面上的相对位置及对准决策",
  "target_point": "物品点A的具体描述，例如黄色网球",
  "gripper_point": "夹爪点B的位置描述",
  "coincided": true/false (两点在平面上是否已重合),
  "commands": ["向右", "向前"] 或者是 ["下探"] 或者是 ["闭爪", "抬起"]
}}
"""

    base_url = cfg["llm_base_url"].rstrip("/")
    if not base_url.endswith("/v1"):
        base_url += "/v1"
    endpoint = f"{base_url}/chat/completions"

    payload = {
        "model": cfg["llm_model"],
        "messages": [
            {
                "role": "system",
                "content": cfg.get("llm_system_prompt")
                or "你是一个专业的机械臂视觉与运动控制专家。",
            },
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/jpeg;base64,{b64_image}"},
                    },
                ],
            },
        ],
        "temperature": 0.2,
        "max_tokens": 4000,
    }

    req = urllib.request.Request(
        endpoint,
        data=json.dumps(payload).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {cfg['llm_api_key']}",
        },
    )

    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=35) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        raise HTTPException(
            status_code=502, detail=f"大模型 API 请求失败 HTTP {exc.code}: {body}"
        ) from exc
    except Exception as exc:
        raise HTTPException(status_code=502, detail=f"大模型 API 网络异常: {exc}") from exc

    latency_ms = int((time.time() - t0) * 1000)
    choice = data.get("choices", [{}])[0]
    message = choice.get("message", {})
    raw_content = message.get("content", "").strip()
    reasoning = message.get("reasoning_content", "")

    clean_json = raw_content
    if "```json" in clean_json:
        clean_json = clean_json.split("```json")[1].split("```")[0].strip()
    elif "```" in clean_json:
        clean_json = clean_json.split("```")[1].split("```")[0].strip()

    try:
        parsed = json.loads(clean_json)
    except json.JSONDecodeError:
        parsed = {
            "thought": reasoning or raw_content,
            "target_point": "未识别",
            "gripper_point": "未识别",
            "coincided": False,
            "commands": [],
        }

    # Normalize commands to list of strings
    raw_cmds = parsed.get("commands", [])
    clean_cmds = []
    for item in raw_cmds:
        if isinstance(item, str):
            clean_cmds.append(item.strip())
        elif isinstance(item, dict) and "action" in item:
            clean_cmds.append(str(item["action"]).strip())
    parsed["commands"] = clean_cmds

    parsed["latency_ms"] = latency_ms
    if reasoning and not parsed.get("thought"):
        parsed["thought"] = reasoning
    return parsed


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

    @router.get("/state")
    def get_agent_state() -> dict[str, Any]:
        global _agent_running
        ticks = _get_current_ticks()
        xyz = kinematics.estimate_cartesian_position(ticks)
        cruise_z, grasp_z, step_mm = _get_heights()
        return {
            "running": _agent_running,
            "servos": ticks,
            "cartesian": {"x": xyz[0], "y": xyz[1], "z": xyz[2]},
            "cruise_height_z": cruise_z,
            "grasp_height_z": grasp_z,
            "step_size_mm": step_mm,
            "at_cruise_height": abs(xyz[2] - cruise_z) <= 5.0,
            "gripper_open": ticks.get(6, 2700) > 2300,
        }

    @router.post("/stop")
    def stop_agent() -> dict[str, Any]:
        global _abort_requested, _agent_running
        _abort_requested = True
        _agent_running = False
        return {"ok": True, "message": "已下发急停中断信号"}

    @router.post("/cruise_descend")
    def descend_to_cruise(req: CruiseDescendRequest | None = None) -> dict[str, Any]:
        """Descend/move arm to taught cruise height with vertical gripper."""
        global _agent_running
        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在运行中")
            _agent_running = True
        try:
            bus = get_bus()
            ticks = _get_current_ticks()
            taught_cruise_z, _, _ = _get_heights()
            cruise_z = req.cruise_z if (req and req.cruise_z is not None) else taught_cruise_z
            target_ticks, new_xyz = kinematics.adjust_to_cruise_height(ticks, cruise_z)
            kinematics.execute_smooth_trajectory(
                bus, ticks, target_ticks, duration_s=1.0, substeps=20, keep_vertical=True
            )
            return {
                "ok": True,
                "cruise_height_z": cruise_z,
                "new_xyz": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                "target_servos": target_ticks,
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

            target_ticks, new_xyz, desc = kinematics.parse_and_apply_command(
                req.action, req.value_mm, ticks, cruise_z=cruise_z, grasp_z=grasp_z
            )
            if target_ticks is None:
                raise HTTPException(status_code=400, detail=desc)

            kinematics.execute_smooth_trajectory(
                bus, ticks, target_ticks, duration_s=0.6, substeps=12
            )
            return {
                "ok": True,
                "description": desc,
                "action": req.action,
                "value_mm": req.value_mm,
                "before": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                "after": {"x": new_xyz[0], "y": new_xyz[1], "z": new_xyz[2]},
                "target_servos": target_ticks,
            }
        finally:
            _agent_running = False

    @router.post("/infer_and_execute")
    def infer_and_execute(req: AgentInstructionRequest) -> dict[str, Any]:
        global _agent_running, _abort_requested
        with _agent_lock:
            if _agent_running:
                raise HTTPException(status_code=409, detail="智能体正在执行上一条任务")
            _agent_running = True
            _abort_requested = False

        try:
            bus = get_bus()
            ticks = _get_current_ticks()
            current_xyz = kinematics.estimate_cartesian_position(ticks)
            cruise_z, grasp_z, step_mm = _get_heights()

            # Constraint 2: On command start, immediately descend to taught cruise height if needed
            auto_descended = False
            if abs(current_xyz[2] - cruise_z) > 6.0:
                logger.info("当前高度 Z=%.1f 与巡航高度 Z=%.1f 不一致，执行下降至巡航高度", current_xyz[2], cruise_z)
                target_ticks, cruise_xyz = kinematics.adjust_to_cruise_height(ticks, cruise_z)
                kinematics.execute_smooth_trajectory(
                    bus, ticks, target_ticks, duration_s=0.8, substeps=16
                )
                ticks = target_ticks
                current_xyz = cruise_xyz
                auto_descended = True
                time.sleep(0.3)

            # 1. Grab camera frame
            image_bytes = capture_stream_frame(timeout_s=3.0)

            # 2. Query Multimodal LLM (Pure 2-word commands)
            plan = call_multimodal_llm_twoword(
                req.instruction, image_bytes, current_xyz, ticks, cruise_z, grasp_z
            )
            commands = plan.get("commands", [])

            execution_log = []
            if auto_descended:
                execution_log.append(
                    {
                        "step": 0,
                        "status": "success",
                        "desc": f"自动下降至示教巡航高度 ({cruise_z:.1f} mm)",
                        "action": "巡航下探",
                        "xyz": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                    }
                )

            curr_ticks = dict(ticks)
            curr_xyz = current_xyz

            # 3. Execute actions if auto_execute is True
            if req.auto_execute and commands:
                for idx, action in enumerate(commands):
                    if _abort_requested:
                        execution_log.append({"step": idx + 1, "status": "aborted", "desc": "急停中断"})
                        break

                    target_ticks, new_xyz, desc = kinematics.parse_and_apply_command(
                        action, step_mm, curr_ticks, cruise_z=cruise_z, grasp_z=grasp_z
                    )
                    if target_ticks is None:
                        execution_log.append(
                            {"step": idx + 1, "status": "failed", "desc": desc, "action": action}
                        )
                        break

                    # Smooth trajectory
                    kinematics.execute_smooth_trajectory(
                        bus, curr_ticks, target_ticks, duration_s=0.7, substeps=14
                    )
                    curr_ticks = target_ticks
                    curr_xyz = new_xyz

                    execution_log.append(
                        {
                            "step": idx + 1,
                            "status": "success",
                            "desc": desc,
                            "action": action,
                            "xyz": {"x": curr_xyz[0], "y": curr_xyz[1], "z": curr_xyz[2]},
                        }
                    )
                    time.sleep(0.3)

            final_ticks = _get_current_ticks()
            final_xyz = kinematics.estimate_cartesian_position(final_ticks)

            return {
                "ok": True,
                "thought": plan.get("thought", ""),
                "target_point": plan.get("target_point", ""),
                "gripper_point": plan.get("gripper_point", ""),
                "coincided": plan.get("coincided", False),
                "commands": commands,
                "executed": req.auto_execute,
                "latency_ms": plan.get("latency_ms", 0),
                "execution_log": execution_log,
                "initial_xyz": {"x": current_xyz[0], "y": current_xyz[1], "z": current_xyz[2]},
                "final_xyz": {"x": final_xyz[0], "y": final_xyz[1], "z": final_xyz[2]},
                "final_servos": final_ticks,
            }
        finally:
            _agent_running = False

    return router
