"""提示词构造与图像历史裁剪。"""
from __future__ import annotations

import copy
from typing import Any

from so101 import kinematics

CAMERA_VIEW_HINTS: dict[str, str] = {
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


def build_system_prompt(
    instruction: str,
    cruise_z: float,
    grasp_z: float,
    max_steps: int,
    camera_view: str = "front_facing",
    dry_run: bool = False,
) -> str:
    view_hint = CAMERA_VIEW_HINTS.get(camera_view, CAMERA_VIEW_HINTS["front_facing"])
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
