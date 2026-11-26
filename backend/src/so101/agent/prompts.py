"""提示词构造与图像历史裁剪。"""
from __future__ import annotations

import copy
import json
from typing import Any

from so101 import kinematics
from so101.domain.servo import DEFAULT_CRUISE_Z, DEFAULT_GRASP_Z

CAMERA_VIEW_HINTS: dict[str, str] = {
    "wrist_eye_in_hand": (
        "【相机视角方位：单腕部第一视角（Eye-in-Hand，安装在夹爪上方随末端同步移动）】\n"
        "- 建议策略：先在高位空爪时同时定位目标（如网球）与目的地（如纸杯），再下降对齐抓取，避免抓球后遮挡视野找不到目的地。\n"
        "- 悬停对准：在目标上方约 10~12 cm 处使目标位于画面中心偏下（双爪之间），然后垂直下降并闭合夹爪。\n"
        "- 侧向抓取：抓取直径约 6.3cm 的网球或避让杯壁时，可在 `move_to` 或 `pick_and_place_xy` 中传 `roll_deg=-90` 将第 5 轴旋转 90°。\n"
        "- 标定扫描：若当前画面看不到网球或纸杯，优先调用 `scan_tabletop` 回到标定扫描位并直接获取物体在机械臂底座坐标系下的精确 `(x_mm, y_mm)`。"
    ),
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


def prune_message_images(messages: list[dict[str, Any]], keep_last: int = 2) -> list[dict[str, Any]]:
    """只保留最近 keep_last 轮图像。"""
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


def _as_float(value: Any) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return 0.0


def format_step_history(steps: list[dict[str, Any]], limit: int = 6) -> str:
    """把最近步骤压缩成可读上下文。"""
    if not steps:
        return "（尚无历史步骤）"
    lines: list[str] = []
    for step in steps[-limit:]:
        result = step.get("result") or {}
        xyz = step.get("xyz") or {}
        flags: list[str] = []
        if step.get("holding"):
            flags.append("holding=true")
        if result.get("blocked"):
            flags.append("blocked=true")
        if result.get("unreachable"):
            flags.append("unreachable=true")
        if result.get("error"):
            flags.append(f"error={result['error']}")
        args = json.dumps(step.get("args") or {}, ensure_ascii=False)
        line = (
            f"  - 第{step.get('step')}步 {step.get('tool')} {args} "
            f"→ xyz=({_as_float(xyz.get('x')):.1f}, {_as_float(xyz.get('y')):.1f}, {_as_float(xyz.get('z')):.1f})"
        )
        if flags:
            line += " " + " ".join(flags)
        lines.append(line)
    return "\n".join(lines)


def build_system_prompt(
    instruction: str,
    camera_view: str = "front_facing",
    dry_run: bool = False,
    secondary_camera: bool = False,
    camera2_view: str = "side_right",
    camera_rotation: int = 0,
    camera2_rotation: int = 0,
    cruise_z_mm: float | None = None,
    grasp_z_mm: float | None = None,
) -> str:
    cruise_z = float(cruise_z_mm) if cruise_z_mm is not None else DEFAULT_CRUISE_Z
    grasp_z = float(grasp_z_mm) if grasp_z_mm is not None else DEFAULT_GRASP_Z
    view_hint = CAMERA_VIEW_HINTS.get(camera_view, CAMERA_VIEW_HINTS["front_facing"])
    multi_view = ""
    if secondary_camera:
        view2 = CAMERA_VIEW_HINTS.get(camera2_view, "")
        multi_view = (
            "\n【多视角输入】每轮会收到 2 张图像：第 1 张为主相机，第 2 张为第二相机。"
            "主视角负责水平对准，第二视角负责校验深度与高度；两视角冲突时以主视角为准。\n"
            f"{view2}\n"
        )
    rotation_note = ""
    if camera_rotation == 180:
        rotation_note += (
            "\n【主相机画面已旋转 180°】视角描述中的左右与前后方向需要反转：\n"
            "- 画面左侧 = 机械臂自身左侧 +Y (left)，画面右侧 = 机械臂自身右侧 -Y (right)\n"
            "- 画面上方 = 机械臂前方 +X (forward)，画面下方 = 机械臂后方 -X (backward)\n"
        )
    elif camera_rotation in (90, 270):
        rotation_note += f"\n【主相机画面旋转 {camera_rotation}°，左右/前后映射已交换，请以实际画面方向为准】\n"
    if secondary_camera and camera2_rotation == 180:
        rotation_note += "\n【第二相机画面已旋转 180°，前后与高度方向相反】\n"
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
- **固定安全高度**：
  - 安全净空高度：`Z ≥ {safe_clear_z:.1f} mm`（越障/越球时保持，且夹爪在相机视野内）
  - 桌面抓取参考深度：`Z ≈ {grasp_z:.1f} mm`

{view_hint}
{multi_view}
{rotation_note}
【执行上下文要求】
- 每轮观测都会附带你本次执行的历史步骤摘要（工具、参数、结果、持物与阻挡状态）。
- 决策前必须先回顾历史：上一步是否抓空、是否受阻、是否重复了无效动作。
- 禁止在同一位置重复相同的失败动作；连续两次失败必须换策略。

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
5. **禁止长篇推导与步数约束**：严禁在输出或思考中进行相机焦距/三角函数长篇推演或大段英文自言自语；请直接观察画面相对位置果断决策，`why` 用 1 句简明中文（40 字以内），每轮仅调用 **1 个工具**。{dry_note}
"""
