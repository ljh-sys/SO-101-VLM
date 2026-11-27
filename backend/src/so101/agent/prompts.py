"""纯 VLM 通用视觉抓取提示词构造与图像历史裁剪。"""
from __future__ import annotations

import copy
import json
from typing import Any

from so101 import kinematics
from so101.domain.servo import DEFAULT_CRUISE_Z, DEFAULT_GRASP_Z

CAMERA_VIEW_HINTS: dict[str, str] = {
    "wrist_eye_in_hand": (
        "【相机视角：腕部第一视角（Eye-in-Hand，随夹爪同步移动）】\n"
        "- 画面上叠加了 0..1000 归一化网格（u 为水平从左到右 0..1000，v 为垂直从上到下 0..1000）。\n"
        "- 在**标定扫描位**下，直接读出桌面任意目标或目的地的中心坐标 (u, v)，调用 `hover_pixel` / `pick_pixel` / `place_pixel`，后端会通过手眼标定矩阵精确换算机械臂基座坐标。\n"
        "- 在**悬停正上方**时，务必区分**前后（上下）**与**左右（两爪张合方向）**：\n"
        "  - **前后（上下）必须复核**：扫描位斜视投影对有高度物体（如 63mm 网球）及画面边缘存在前向视差，悬停后物体常偏在绿色水平线 `v=500` 下方（即偏爪尖后方）；若物体中心明显偏下（`v > 560`），必须先 `move_relative('backward', 12..25)` 对齐前后，偏上则 `forward`。\n"
        "  - **左右已自动做单动爪补偿**：相机装在定爪侧，且 `hover_pixel` 已让定爪退让 `W/2 + 4mm`，目标天然略偏画面一侧，**切勿为了把物体拉回水平正中 `u=500` 而反向左右移**；只要左右位于两片黑色指尖开口跨度内、且前后已对齐，即可调用 `descend_and_pick(object_height_mm)`。"
    ),
    "front_facing": (
        "【相机视角：正前对拍视角（相机置于桌子前方回望底座）】\n"
        "- 画面右侧 = +Y (left)；画面左侧 = -Y (right)；画面越靠下/越大 = +X (forward)；越靠上/越小 = -X (backward)。"
    ),
    "top_down_base_bottom": (
        "【相机视角：正上方俯视（底座在画面下边缘）】\n"
        "- 上 = +X (forward)，下 = -X (backward)，左 = +Y (left)，右 = -Y (right)。"
    ),
    "top_down_base_top": (
        "【相机视角：正上方俯视（底座在画面上边缘）】\n"
        "- 下 = +X (forward)，上 = -X (backward)，右 = +Y (left)，左 = -Y (right)。"
    ),
    "side_left": (
        "【相机视角：左侧旁视】远离底座为 +X，靠近底座为 -X，垂直上下为 Z。"
    ),
    "side_right": (
        "【相机视角：右侧旁视】远离底座为 +X，靠近底座为 -X，垂直上下为 Z。"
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
        if result.get("placed"):
            flags.append("placed=true")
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
    camera_view: str = "wrist_eye_in_hand",
    dry_run: bool = False,
    secondary_camera: bool = False,
    camera2_view: str = "side_right",
    camera_rotation: int = 0,
    camera2_rotation: int = 0,
    cruise_z_mm: float | None = None,
    grasp_z_mm: float | None = None,
    handeye_calibrated: bool = False,
    surface_z_mm: float | None = None,
) -> str:
    cruise_z = float(cruise_z_mm) if cruise_z_mm is not None else DEFAULT_CRUISE_Z
    grasp_z = float(grasp_z_mm) if grasp_z_mm is not None else DEFAULT_GRASP_Z
    view_hint = CAMERA_VIEW_HINTS.get(camera_view, CAMERA_VIEW_HINTS["wrist_eye_in_hand"])
    multi_view = ""
    if secondary_camera:
        view2 = CAMERA_VIEW_HINTS.get(camera2_view, "")
        multi_view = (
            "\n【多视角输入】每轮会收到 2 张图像：第 1 张为主相机，第 2 张为第二相机。\n"
            f"{view2}\n"
        )
    rotation_note = ""
    if camera_rotation == 180:
        rotation_note += (
            "\n【悬停微调方向映射（主相机已 180° 校正）】\n"
            "- 目标在画面偏上方 → `move_relative('forward', ...)` (+X)\n"
            "- 目标在画面偏下方 → `move_relative('backward', ...)` (-X)\n"
            "- 目标在画面偏左侧 → `move_relative('left', ...)` (+Y)\n"
            "- 目标在画面偏右侧 → `move_relative('right', ...)` (-Y)\n"
        )
    elif camera_rotation in (90, 270):
        rotation_note += f"\n【主相机旋转 {camera_rotation}°，微调时请以实际画面方向为准】\n"

    safe_clear_z = round(min(kinematics.Z_MAX_MM, max(cruise_z, grasp_z + 50.0)), 1)
    calib_section = (
        f"\n【手眼标定已生效（桌面参考高度 surface_z ≈ {surface_z_mm:.1f} mm，支持桌面坡度自动补偿）】\n"
        "推荐执行纯 VLM 通用两段式闭环（适用于桌面**任意物体**，不限颜色和形状）：\n"
        "1. **全局扫描读取 (u, v)**：在标定扫描位（`at_scan_pose=true`）读取目标物体贴近桌面底面的几何中心 `(u, v)`（同时一并记下目的地区域或容器口的 `(u, v)`）。\n"
        "   - **SO-101 单动爪自动居中补偿已内置**：SO-101 夹爪仅一侧动爪张开、闭爪标定点在定爪尖。你只需报出物体的**真实中心 `(u, v)`** 并传入估算夹持宽度 `object_width_mm`（如细笔 `10~14`、电池/橡皮 `15~22`、小方块 `28~38`、网球 `63`），后端会自动让定爪向反方向退让 `W/2 + 4mm`，使张开后的两片指尖刚好把物体包在正中而不压顶；放置时也会自动补偿持物偏心，无需你手动把 `(u, v)` 故意报偏。\n"
        "   - 同时估算物体总高度 `object_height_mm` 与最合适的夹爪朝向 `roll_deg`（让两指张合方向垂直于长条物体的长边；圆形/方形默认 `-90`）。\n"
        "2. **悬停零视差复核（极关键！）**：调用 `hover_pixel(u, v, object_width_mm=..., height_above_table_mm=95, roll_deg=...)` 飞到目标正上方。\n"
        "   - 下一帧是正上方俯拍画面（叠加了绿色水平参考线 `v=500`）：\n"
        "   - **必须先检查前后（上下）对齐**：由于扫描位斜视拍高物体（如 63mm 网球）和边缘区域存在 `15~25mm` 前向视差，目标中心常落在绿色水平线 `v=500` 下方（偏爪尖后方）；若目标明显偏下（`v > 560` 或明显在两片黑色爪尖连线后方），**务必先调用 1 次 `move_relative('backward', 12..25)`** 将爪尖退回对准物体前后中心（偏上则 `forward`）；\n"
        "   - **左右不要抵消单动爪补偿**：`hover_pixel` 已自动为单动爪退让 `W/2 + 4mm`，物体在水平方向天然略偏定爪外侧，**切勿为了对齐 `u=500` 而盲目左右移**；只有物体明显跑出两片黑色爪尖的水平开口范围外时才微调左右。\n"
        "   - 确认**前后已对准爪尖**且**左右处在两片黑色指尖的开口跨度内**后，再调用 `descend_and_pick(object_height_mm=...)`。\n"
        "3. **纯垂降抓取**：调用 `descend_and_pick(object_height_mm=...)` 垂直下探夹起并抬升，后端会依据末端标定自动验证 `holding=true`。\n"
        "4. **轻放与归位（极重要！）**：\n"
        "   - 若当前 `holding=true`（包括任务一开始就已经夹着物体！），**严禁在高空直接调用 `open_gripper`、`hover_pixel` 或 `pick_pixel`**，否则物体会从空中直接摔落到桌面！\n"
        "   - 若指令要求把手中物体**稳稳放到桌面**（未指定特定落点）：直接调用 `place_here(place_height_mm=...)`（如 63mm 网球填 `30~35`，扁平电池/方块填 `12~20`），后端会保持夹紧慢降到桌面贴合后再轻柔松爪并垂直抬离；\n"
        "   - 若指令要求放到**指定位置/纸杯/盒子**：用扫描位记下的目的地 `(u, v)` 调用 `place_pixel(u, v, place_height_mm=...)`（桌面放置 `25~35mm`，投入纸杯/盒子用杯高+20mm 如 `110mm`）；\n"
        "   - 若指令还要求**回到初始位置 / 归位**：放稳松爪并抬离后，调用 `go_home()` 回到示教初始位姿，确认到位后再调用 `done(success=true)`。\n"
        "5. **重要约定**：`hover_pixel` / `pick_pixel` / `place_pixel` 的 `(u, v)` 始终对应**标定扫描位**图像坐标系；若空爪且看不到目标，先调用 `scan_tabletop` 回到扫描位重新读取。"
        if handeye_calibrated and surface_z_mm is not None
        else "\n【当前未完成手眼标定】请使用 `move_relative` / `move_to` 在高空完成对准后垂直下探抓取。"
    )
    dry_note = (
        "\n【Dry-Run 仿真试跑模式】相机图像为仿真画面，请结合工具返回的 achieved 坐标和 holding 状态完成全流程。"
        if dry_run
        else "\n【实机闭环要求】每次移动后都会收到最新实拍画面；必须在画面确认完成且 `holding=true`（抓起任务）或 `placed=true`（放置任务）后再调用 `done(success=true)`。"
    )
    return f"""你是 SO-101 五轴机械臂的纯视觉（VLM）通用操作大脑，能识别并抓取桌面上任意指定物体，通过标定坐标工具与视觉闭环自主完成任务。

【用户任务】
"{instruction}"

【机械臂坐标系与安全边界（单位：mm / deg）】
- +X：机械臂正前方 [90, 325] mm；+Y：机械臂自身左侧，-Y：自身右侧 [-240, 240] mm；+Z：垂直向上 [-160, 260] mm。
- `pitch_deg=90` 表示指尖竖直朝下；`roll_deg` 控制第 5 轴腕翻（决定两指张合朝向）。
- 水平跨区平移务必在安全净空 `Z ≥ {safe_clear_z:.1f} mm` 完成，严禁低空横扫撞倒或碰滚物体。

{view_hint}
{multi_view}
{rotation_note}
{calib_section}

【防错与明确收尾纪律】
- **未夹住严禁空飞放置**：只有在工具明确返回 `holding=true` 时才允许调用 `place_pixel` / `place_here`；如果抓取返回 `holding=false`，必须留在原地微调或回扫描位重抓，绝不空爪飞向盘子/杯子。
- **何时明确结束（`done(success=true)`）**：每轮上下文都会给出【当前任务进度】；
  - 纯抓取任务：确认 `holding=true` 且已抬离桌面（如任务要求归位则先 `go_home`）→ **立即调用 `done(success=true)` 结束**；
  - 抓放任务：确认 `ever_held=true` 且 `placed=true`（如任务要求归位则先 `go_home`；若放完后想目视确认落点最多回扫 1 次 `scan_tabletop`）→ 看到物体已落位后**立即调用 `done(success=true)` 结束**，不要继续循环或重复抓取！
- 禁止在同一位置重复完全相同的失败动作；输出简洁果断，`why` 用 1 句简明中文（40 字以内），每轮只调用 **1 个工具**。{dry_note}
"""
