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
        "- **【立体物体/高容器 3D 视差自动校正！】** 手眼单应性矩阵标定在桌面平面 (`Z=0`) 上，扫描位相机斜视高容器（如杯子/盒子）时内底容易被杯壁遮挡且反光难辨，**无需猜测被遮挡的底部位置**：读取高容器/放置目标时，直接读取**最清晰、无遮挡的顶部开口（杯口/盒口）椭圆正中心 `(place_u, place_v)`**，并如实估算该开口距桌面的高度 **`place_target_height_mm`**（桌面/薄垫/浅盘填 `0`，纸杯/马克杯约 `80~95`，矮碗约 `45~60`）；后端会自动沿相机光心 3D 射线将顶部开口精准反投回容器真实的中心轴 `(X, Y)`（同时保留底部与桌面接触处的中心语义：桌面平放填 `place_target_height_mm=0` 即可）！\n"
        "- 在**悬停正上方**时（`hover_pixel` 已自动完成 3D 视差校正与单动爪退让补偿），**默认直接调用 `descend_and_pick(object_height_mm)`，不要做多余微调**：\n"
        "  - **普通/扁平/宽大/非滚动目标**（纸巾包、盒子、块状物、工具等）：只要物体主体位于两片黑色指尖开口跨度内且定爪未直接压顶，**禁止多余微调，直接下抓**。\n"
        "  - **易滚动/小尺寸/高精度目标**（如圆球、细柱）：保留悬停目视校验，仅当物体明显偏出两爪尖前后连线或左侧定爪尖将直接砸压顶部/边缘时，才允许调用 **最多 1 次** `move_relative`（`10..20mm`）纠偏，纠偏后立即调用 `descend_and_pick`。\n"
        "  - **单动爪偏右与固定爪红线禁区（极重要！）**：`hover_pixel` 已自动将左侧定爪向左退让，因此在正上方悬停画面中，**完全对准两爪正中的物体天然会落在 `u ≈ 550..690`**——**严禁因看到物体在 `u≈580..680` 而调用 `move_relative('right', ...)` 强行拉回 `u=500`**！若画面出现 `u=520` 红色虚线（无 3D 锁定时显示），红线及其左侧为左侧固定爪下探撞击禁区：只要目标中心压在红线附近或左侧（`u ≤ 540`），**必须让机械臂向左退让（如 `move_relative('left', 15..20)`，严禁写反成 `'right'`，机械臂右移会把定爪直接撞进物体！）**；若画面无红线（3D 已锁定安全外缘），直接调用 `descend_and_pick` 严禁多余微调；当工作区外沿 `pitch < 85°` 时，镜头略前倾会让正下方物体在画面中自然偏下（`v ≈ 520..660` 均属正常对准），切勿机械对照 `v=500` 盲目 `backward`。"
    ),
}


def prune_message_images(
    messages: list[dict[str, Any]],
    keep_last: int = 2,
    *,
    keep_first: bool = False,
) -> list[dict[str, Any]]:
    """只保留最近 keep_last 轮图像；抓放任务可设 keep_first=True 永久保留第 1 帧空爪无遮挡扫描图。"""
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

    keep_indices = set(image_msg_indices[-keep_last:])
    if keep_first and image_msg_indices:
        keep_indices.add(image_msg_indices[0])
    to_strip = [idx for idx in image_msg_indices if idx not in keep_indices]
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
    subtask_note: str = "",
    depth_available: bool = False,
) -> str:
    cruise_z = float(cruise_z_mm) if cruise_z_mm is not None else DEFAULT_CRUISE_Z
    grasp_z = float(grasp_z_mm) if grasp_z_mm is not None else DEFAULT_GRASP_Z
    view_hint = CAMERA_VIEW_HINTS["wrist_eye_in_hand"]
    rotation_note = ""
    if camera_rotation == 180:
        rotation_note += (
            "\n【悬停微调方向映射（腕部相机已 180° 校正）】\n"
            "- 目标在画面偏上方 → `move_relative('forward', ...)` (+X)\n"
            "- 目标在画面偏下方 → `move_relative('backward', ...)` (-X)\n"
            "- 目标在画面偏左侧 → `move_relative('left', ...)` (+Y)\n"
            "- 目标在画面偏右侧 → `move_relative('right', ...)` (-Y)\n"
        )
    elif camera_rotation in (90, 270):
        rotation_note += f"\n【腕部相机旋转 {camera_rotation}°，微调时请以实际画面方向为准】\n"

    safe_clear_z = round(min(kinematics.Z_MAX_MM, max(cruise_z, grasp_z + 50.0)), 1)
    max_x_reach = kinematics.max_horizontal_reach_mm(surface_z_mm)
    calib_section = (
        f"\n【手眼标定已生效（桌面参考高度 surface_z ≈ {surface_z_mm:.1f} mm，支持桌面坡度自动补偿）】\n"
        "推荐执行纯 VLM 通用两段式闭环（适用于桌面**任意物体**，不限颜色和形状）：\n"
        "1. **全局扫描读取 (u, v)（空爪预定位放置目标！）**：在标定扫描位（`at_scan_pose=true`、空爪无遮挡）同时读取目标物体中心 `(u, v)` 与放置目的地的清晰中心 `(place_u, place_v)`，并一并传入 `place_target_height_mm`：\n"
        "   - 若目的地为**敞口高容器（杯子/盒/碗/桶等）**：直接读取**最清晰无遮挡的顶部开口（杯口/盒口）椭圆正中心 `(place_u, place_v)`**，并填入估算的容器开口高度 `place_target_height_mm`（如纸杯约 `85`，马克杯约 `95`，碗约 `50`），后端自动执行精确 3D 射线视差投影！\n"
        "   - 若目的地为**桌面/垫子/薄盘**：读取目标位置贴桌面中心 `(place_u, place_v)`，并填 `place_target_height_mm=0`。\n"
        "   - 调用 `hover_pixel` 时一并传入 `place_u, place_v, place_target_height_mm` 交给后端持久化记忆并并行精读。\n"
        "   - **通用重心抓点与单动爪补偿**：SO-101 夹爪仅右侧动爪张开、左侧定爪固定。对称物体报几何中心 `(u, v)`；若物体**头重脚轻、带柄或一端尖细**（如带柄工具、勺子、带叶蒂尖头水果），`(u, v)` 应直接报**偏重/较宽主体处的平衡抓点**（避开细杆/叶蒂/尖端），`object_width_mm` 报该抓点处的局部夹持宽度，并置 `off_center_grasp=true`（后端会锁定该抓点与局部宽度，不被整物几何质心拉偏）；同时报出网格像素跨度 **`span_u` 与 `span_v`** 及 `object_height_mm`。\n"
        "   - **【通用零猜测尺寸实测（适用于任意未知物体！）】** 切勿凭物体名称脑补尺寸（例如把圣女果/小积木/瓶盖错估成 55~60mm）！调用 `hover_pixel` 时**务必同时传入从网格直读的 `span_u` 与 `span_v`**（如左缘 250 到右缘 315 则 `span_u=65`），后端会直接用标定单应矩阵换算出该物体的真实物理毫米尺寸并自适应收窄预张口度与抓深（悬停净空 `height_above_table_mm` 对小物体建议 `60~75`）。\n"
        "   - **通用自动找角（长条物自动垂直抓 + 对齐长容器长边放，无必要时不转腕！）**：\n"
        "     - **圆形、方形、杯子或无明显长短边物体**：**不要传** `axis_u1..v2` 或 `place_axis_u1..v2`，也不要改动 `roll_deg`（保持默认 `0` / 标定安全腕角直接抓取，不浪费时间转腕）。\n"
        "     - **明显长条形或长方形物体**（笔、遥控器、牙刷、螺丝刀、工具、长纸巾包、长条盒、横放瓶子等）：在调用 `hover_pixel` 时，`(u, v)` 报目标**平衡抓点/重心**，`object_width_mm` 报**该抓点处短边宽度**，并传入扫描图中物体长轴首尾两点 `axis_u1, axis_v1, axis_u2, axis_v2`；**无需自己心算 `roll_deg`**，后端会按手眼标定与运动学自动求出精确垂直夹角并完成单动爪退让（若原本朝向已接近默认角，后端也会自动免转腕）！\n"
        "     - **长条物体放入长条容器/长槽时**（如将笔/工具放入长方形盒/托盘/笔盒）：一并在 `hover_pixel`（或 `place_pixel`）中传入目标容器开口长轴首尾两点 `place_axis_u1, place_axis_v1, place_axis_u2, place_axis_v2`，后端会在高空自动解算并旋转腕角，使物体长边精确对齐容器长边再垂直放入（圆杯/方盒或非长条物勿传）。\n"
        "2. **悬停快速复核与直抓（少微调、快收敛！）**：调用 `hover_pixel(u, v, object_width_mm=..., object_height_mm=..., height_above_table_mm=..., roll_deg=...)` 飞到目标正上方（悬停高度应高于物体顶部留出安全净空）。\n"
        "   - 下一帧是正上方俯拍画面，`hover_pixel` 已内置 3D 视差校正与单动爪外侧退让，**默认直接调用 `descend_and_pick(object_height_mm=...)`**：\n"
        "   - **普通/宽大/非滚动目标**（纸巾包、盒子、块状物等）：只要目标主体落在两片黑色爪尖开口跨度内且左侧定爪未压在硬边缘顶部，**直接下抓，不要微调**。\n"
        "   - **通用悬停核验（含红线防撞）**：`hover_pixel` 已完成单动爪左侧退让，**对准正中时物体在悬停图天然位于 `u ≈ 550..690`（偏右属完全居中，严禁右移拉回 `u=500`！）**；若画面无红线（3D 已锁定安全外缘），**直接 `descend_and_pick` 禁止多余微调**；仅当无 3D 锁定且出现以下明显偏位时才允许纠偏——① **目标中心压在 `u=520` 红色虚线附近或其左侧（`u ≤ 540`）**：必须让机械臂向画面左方向退让 1 次 `move_relative`（`15..20mm`，**严禁写反成向右移撞进物体！**）；② 明显偏出两爪前后连线（平直悬停 `pitch≥85°` 时 `v > 610` 或 `v < 390`；外沿前倾 `pitch<85°` 时仅 `v > 670` 或 `v < 410` 才算明显偏位）。**悬停纠偏最多 1 次（严格按实时画面方向映射），完成后立即 `descend_and_pick`**！\n"
        "3. **纯垂降抓取（支持抓放无缝接力！）**：调用 `descend_and_pick(object_height_mm=...)` 垂直下探夹起并抬升，后端会依据末端标定自动验证 `holding=true`；若是**抓放任务且已在第 1 步预记了 `(place_u, place_v)`**，建议在调用 `descend_and_pick` 时一并传入 `place_height_mm`（注意 `place_height_mm` 指**指尖**距桌面高度，被夹物体底端还会下探约半个物体高度！放桌面按物体半高估算；投入高容器时务必估为**容器口沿高度 + 被夹物体半高/净空**，让物体底端刚好高于杯口自由落入，绝不要把指尖降到杯口以下把杯子压翻！），一旦实测抓稳 `holding=true`，后端将直接复用后台已精读好的放置点坐标无缝接力完成投放，省去一次停顿与推理！（若未夹住会自动中止接力并停在原地重抓。）\n"
        "4. **轻放与归位（极重要！）**：\n"
        "   - 若当前 `holding=true`（包括任务一开始就已经夹着物体！），**严禁在高空直接调用 `open_gripper`、`hover_pixel` 或 `pick_pixel`**，否则物体会从空中直接摔落到桌面！\n"
        "   - 若指令要求把手中物体**稳稳放到桌面**（未指定特定落点）：直接调用 `place_here(place_height_mm=...)`（按被夹物体实际半高估算，使物体底面轻触桌面），后端会保持夹紧慢降到桌面贴合后再轻柔松爪并垂直抬离；\n"
        "   - 若指令要求放到**指定位置/容器**：**严禁在持物状态下调用 `scan_tabletop` 回扫描位重读目标**（被夹物体挡在镜头前易造成遮挡）；上下文中已永久保留**第 1 步空爪无遮挡扫描位原图**及预记录坐标，直接从中读取目的地清晰中心 `(u, v)`（高容器读顶部开口椭圆正中心并填 `place_target_height_mm`，桌面/薄盘填 `0`）并调用 `place_pixel(u, v, place_target_height_mm=..., place_height_mm=...)`（放桌面按物体半高估算，投入容器按容器口沿高度 + 安全净空估算）；\n"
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
    depth_section = (
        "\n【D405 双目深度 3D 感知已启用】\n"
        "- 扫描位与悬停位后端会自动结合深度点云实测目标真实高度/宽度、高容器顶部口沿高度、细长物体主轴抓取角 `roll_deg` 与桌面 2.5D 障碍走廊高度。\n"
        "- 你只需快速从网格直读目标中心 `(u, v)` 与目的地中心 `(place_u, place_v)`，无需反复验算尺寸；后端会自动实测并校准 3D 高度与口沿。\n"
        "- 抓放任务在首步调用 `hover_pixel` 时，建议一并传入 `place_u, place_v, place_target_height_mm, place_height_mm`：当 D405 悬停 3D 高置信锁定时，后端会自动无缝完成垂降抓取与接力投放；若 3D 未锁定或遇盲区会自动停在悬停位交给你目视复核，此时再调用 `descend_and_pick` 即可。"
        if depth_available and handeye_calibrated and surface_z_mm is not None
        else ""
    )
    subtask_block = f"\n\n{subtask_note.strip()}" if subtask_note and subtask_note.strip() else ""
    return f"""你是 SO-101 五轴机械臂的纯视觉（VLM）通用操作大脑，能识别并抓取桌面上任意指定物体，通过标定坐标工具与视觉闭环自主完成任务。

【机械臂坐标系与安全边界（单位：mm / deg）】
- +X：机械臂正前方，桌面高度水平最远可达约 {max_x_reach:.0f} mm（受肩部三维球形包络约束，高度升高时水平最远距离自然收缩）；+Y：机械臂自身左侧，-Y：自身右侧 [-240, 240] mm；+Z：垂直向上 [-160, 260] mm。
- `pitch_deg=90` 表示指尖竖直朝下；`roll_deg` 控制第 5 轴腕翻（决定两指张合朝向）。
- 水平跨区平移务必在安全净空 `Z ≥ {safe_clear_z:.1f} mm` 完成，严禁低空横扫撞倒或碰滚物体。

{view_hint}
{rotation_note}
{calib_section}{depth_section}

【防错与明确收尾纪律】
- **未夹住严禁空飞放置**：只有在工具明确返回 `holding=true` 时才允许调用 `place_pixel` / `place_here`；如果抓取返回 `holding=false`，必须留在原地微调或回扫描位重抓，绝不空爪飞向盘子/杯子。
- **何时明确结束（`done(success=true)`）**：每轮上下文都会给出【当前任务进度】；
  - 纯抓取任务：确认 `holding=true` 且已抬离桌面（如任务要求归位则先 `go_home`）→ **立即调用 `done(success=true)` 结束**；
  - 抓放任务：确认 `ever_held=true` 且 `placed=true`（如任务要求归位则先 `go_home`；若放完后想目视确认落点最多回扫 1 次 `scan_tabletop`）→ 看到物体已落位后**立即调用 `done(success=true)` 结束**，不要继续循环或重复抓取！
- 禁止在同一位置重复完全相同的失败动作；**严禁长篇英文/中文自我纠结**，直接果断调用 **1 个工具**，`why` 字段**必填**且用 1 句简明中文（25 字以内）。{dry_note}

【用户任务】
"{instruction}"{subtask_block}
"""
