"""提供给纯 VLM 的通用视觉抓取工具定义。"""
from __future__ import annotations

from typing import Any

AGENT_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "scan_tabletop",
            "description": (
                "Move the arm to the calibrated high scan pose to get a clear full-tabletop view with the 0..1000 coordinate grid. "
                "Only call this when NOT at scan pose (at_scan_pose=false) or after a missed grasp; when the current frame is already at scan pose (at_scan_pose=true), skip scan_tabletop and call hover_pixel / pick_pixel directly."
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
            "name": "hover_pixel",
            "description": (
                "RECOMMENDED FIRST STEP FOR ACCURATE GRASPING OF ANY OBJECT: "
                "Convert the object's grasp point normalized coordinates (u, v) in [0..1000] from the calibrated scan-pose image into exact robot base (x, y). "
                "The backend AUTOMATICALLY compensates for SO-101's single-moving-jaw asymmetric gripper using object_width_mm (shifting the fixed jaw back by W/2+4mm so the open jaws bracket the grasp point dead-center!). "
                "For symmetric objects report the true geometric center (u, v); for top-heavy, tapered, or handled objects (e.g., screwdriver, spoon, fruit with stem/tip), report the balanced grasp point near the heavier/wider body with local cross-section object_width_mm and set off_center_grasp=true. "
                "When a paired depth camera is online, backend automatically refines 3D height/width, hover clearance, corridor obstacle avoidance, and close-range 3D centroid/PCA roll."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Horizontal coordinate in [0..1000] of the grasp point from the scan-pose grid image (geometric center for symmetric objects; balanced heavier/wider body point for top-heavy/tapered objects)."},
                    "v": {"type": "number", "description": "Vertical coordinate in [0..1000] of the grasp point from the scan-pose grid image."},
                    "object_width_mm": {
                        "type": "number",
                        "description": "Estimated local grasp width between the two jaws at (u, v) in mm (DO NOT overestimate small objects: cherry tomato/grape/cap/small block ~18-30mm, pen ~10mm, tennis ball/orange ~65-75mm; for elongated or tapered objects report the local cross-section width at the grasp point). Used for automatic SO-101 single-moving-jaw centering.",
                    },
                    "object_height_mm": {
                        "type": "number",
                        "description": "Estimated total height of the object in mm (cherry tomato/small block ~18-30mm, pen ~10mm, tennis ball/orange ~65-75mm). Used for 3D camera-ray height parallax correction and safe grasp depth; overestimating small objects causes grasping too high above them.",
                    },
                    "span_u": {
                        "type": "number",
                        "description": "RECOMMENDED for universal size accuracy on ANY object: the object's horizontal visual span (u_right - u_left) in [0..1000] grid units read directly from the scan image. Backend uses the calibrated hand-eye homography to compute the object's exact physical width in mm!",
                    },
                    "span_v": {
                        "type": "number",
                        "description": "Optional vertical visual span (v_bottom - v_top) in [0..1000] grid units read from the scan image. Combined with span_u to verify physical object size via homography.",
                    },
                    "height_above_table_mm": {"type": "number", "description": "Hover clearance above tabletop in mm (choose safely above the object's top)."},
                    "roll_deg": {"type": "number", "description": "Optional 5th axis wrist_roll angle in degrees (default 0 or calibrated record_roll_deg). Leave omitted if axis_u1..v2 are provided or if object is round/square."},
                    "axis_u1": {"type": "number", "description": "ONLY for clearly elongated/long objects (pen, remote, toothbrush, tool, rectangular box/pack): [0..1000] u of one end of the long axis in the scan image. Omit for round/square objects."},
                    "axis_v1": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] v of the first end of the long axis. Omit for round/square objects."},
                    "axis_u2": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] u of the opposite end of the long axis. Backend automatically solves the exact perpendicular wrist roll_deg!"},
                    "axis_v2": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] v of the opposite end of the long axis."},
                    "off_center_grasp": {
                        "type": "boolean",
                        "description": "Set true ONLY when (u, v) intentionally targets a non-geometric balanced/heavier grasp point (e.g., screwdriver handle/CoM, wider body of a tapered fruit away from stem/tip) so backend preserves that local grasp point and local width instead of pulling toward the whole-object geometric centroid. Omit/false for symmetric objects.",
                    },
                    "place_u": {"type": "number", "description": "Optional [0..1000] horizontal coordinate of the placement target's clear visible TOP OPENING / surface center (for cups/boxes/bowls read the sharp unoccluded top rim center; backend applies exact 3D camera-ray parallax correction using place_target_height_mm)."},
                    "place_v": {"type": "number", "description": "Optional [0..1000] vertical coordinate of the placement target's clear visible TOP OPENING / surface center observed in the scan image."},
                    "place_axis_u1": {"type": "number", "description": "ONLY when placing an elongated object into an elongated container/slot (e.g., pen into pencil case/long tray): [0..1000] u of one end of the container's long opening axis in the scan image. Backend automatically aligns the held object's long axis with the container's long axis! Omit for round/square containers or non-elongated objects."},
                    "place_axis_v1": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] v of the first end of the container's long axis."},
                    "place_axis_u2": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] u of the opposite end of the container's long axis."},
                    "place_axis_v2": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] v of the opposite end of the container's long axis."},
                    "place_target_height_mm": {
                        "type": "number",
                        "description": "Height above tabletop (mm) of the feature measured at (place_u, place_v): 0 for a flat tabletop/mat/plate, or estimated container rim height above tabletop (e.g. ~80-95 for a paper cup/mug, ~45-60 for a bowl). Used for exact 3D camera-ray parallax projection.",
                    },
                    "place_height_mm": {
                        "type": "number",
                        "description": "Optional fingertip release height above tabletop in mm for pick-and-place tasks: when paired depth camera locks target in 3D at hover, backend automatically descends, grasps, and chains placement in one seamless shot.",
                    },
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["u", "v", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "descend_and_pick",
            "description": (
                "Keep the current hover (x, y) exact, ensure gripper is open, descend straight down to grasp the object at its estimated height above the calibrated tabletop, "
                "close the gripper with calibrated holding detection, and lift vertically. "
                "Call this right after hover_pixel (and optional move_relative fine alignment) once the object sits cleanly centered between the jaws; when hover 3D servo refinement is locked, call directly without extra move_relative. "
                "For pick-and-place tasks where a destination (place_u, place_v) was already memorized in hover_pixel, you MAY pass `place_height_mm` to seamlessly chain placement right after a verified grasp (skipping an extra round-trip; if the grasp misses, placement is automatically skipped)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "object_height_mm": {
                        "type": "number",
                        "description": "Estimated total height of the target object in mm based on visual observation. Controls safe grasp depth.",
                    },
                    "roll_deg": {
                        "type": "number",
                        "description": "Optional override for 5th axis wrist_roll deg (omit to keep current wrist roll).",
                    },
                    "place_height_mm": {
                        "type": "number",
                        "description": "Optional fingertip release height above tabletop in mm to immediately chain placement to the memorized (place_u, place_v) once grasp is verified holding=true. Remember the held object protrudes ~half its height below the fingertips: for tabletop use object half-height; for containers use container rim height + held-object half-height clearance so the object drops cleanly from just above the rim without crushing/tipping the container!",
                    },
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["object_height_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "pick_pixel",
            "description": (
                "One-shot pick for any flat/clear object at normalized scan-pose center coordinates (u, v) in [0..1000] "
                "(automatically compensates SO-101 single-moving-jaw asymmetry using object_width_mm). "
                "Automatically uses paired depth 3D height/width and 2.5D corridor avoidance when available. "
                "For tall, rolling, or small/precise objects, prefer the 2-stage hover_pixel -> descend_and_pick workflow."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Horizontal coordinate in [0..1000] of object center from the scan-pose grid image."},
                    "v": {"type": "number", "description": "Vertical coordinate in [0..1000] of object center from the scan-pose grid image."},
                    "object_height_mm": {"type": "number", "description": "Estimated object height in mm."},
                    "object_width_mm": {"type": "number", "description": "Estimated grasp width between jaws in mm."},
                    "roll_deg": {"type": "number", "description": "Optional 5th axis wrist_roll deg (default 0 or calibrated record_roll_deg). Leave omitted if axis_u1..v2 are provided or object is round/square."},
                    "axis_u1": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] u of one end of the long axis in the scan image. Omit for round/square objects."},
                    "axis_v1": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] v of the first end of the long axis."},
                    "axis_u2": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] u of the opposite end of the long axis."},
                    "axis_v2": {"type": "number", "description": "ONLY for clearly elongated objects: [0..1000] v of the opposite end of the long axis."},
                    "off_center_grasp": {
                        "type": "boolean",
                        "description": "Set true ONLY when (u, v) intentionally targets a non-geometric balanced/heavier grasp point so backend preserves the local grasp point and local width.",
                    },
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["u", "v", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "place_pixel",
            "description": (
                "Place/drop the currently held object onto a specific destination (table spot, cup, box, plate) given its normalized coordinates (u, v) in [0..1000] "
                "remembered from the scan-pose image: lift safely -> transit above destination -> lower to place_height_mm above tabletop -> open gripper -> retreat up."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Destination horizontal coordinate in [0..1000] of the clear visible TOP OPENING / placement surface center (for cups/boxes/bowls read the sharp unoccluded top rim center, and provide place_target_height_mm so the backend projects it accurately via 3D camera-ray parallax)."},
                    "v": {"type": "number", "description": "Destination vertical coordinate in [0..1000] of the clear visible TOP OPENING / placement surface center observed in the scan image."},
                    "place_target_height_mm": {
                        "type": "number",
                        "description": "Height above tabletop (mm) of the measured feature at (u, v): 0 for a flat tabletop/mat/plate, or estimated container rim height above tabletop (e.g. ~80-95 for a paper cup/mug, ~45-60 for a bowl). Used for exact 3D parallax correction and rim-clearance safety.",
                    },
                    "place_height_mm": {
                        "type": "number",
                        "description": "Fingertip release height above tabletop in mm (remember held object hangs ~half its height below fingertips: use object half-height for tabletop, or container rim height + held-object half-height clearance for dropping into a container without tipping it).",
                    },
                    "place_axis_u1": {"type": "number", "description": "ONLY when placing an elongated held object into an elongated container/slot: [0..1000] u of one end of the container's long axis in the scan image. Backend automatically rotates wrist roll to align the held object's long edge with the container's long edge!"},
                    "place_axis_v1": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] v of the first end of the container's long axis."},
                    "place_axis_u2": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] u of the opposite end of the container's long axis."},
                    "place_axis_v2": {"type": "number", "description": "ONLY for elongated-object -> elongated-container placement: [0..1000] v of the opposite end of the container's long axis."},
                    "roll_deg": {"type": "number", "description": "Optional explicit 5th axis wrist_roll angle in degrees for placement (omit when using place_axis_u1..v2 or keeping current orientation)."},
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["u", "v", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "place_here",
            "description": (
                "GENTLY place the currently held object straight down onto the tabletop directly below the gripper: "
                "keeps gripper CLOSED while smoothly lowering vertically until the object rests on the tabletop (local_table_z + place_height_mm), "
                "THEN opens the gripper gently, THEN lifts straight up clear of the object. "
                "ALWAYS use this instead of open_gripper when asked to gently put down / place a held object onto the table!"
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "place_height_mm": {
                        "type": "number",
                        "description": "Fingertip release height above calibrated tabletop in mm (estimate from held object's half-height so its bottom rests gently on the table).",
                    },
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "go_home",
            "description": (
                "Safely lift if low and smoothly return the arm to its saved initial/home pose (示教初始位置). "
                "Call this whenever the user asks to return to the initial/home position after placing or finishing an action."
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
            "name": "move_relative",
            "description": (
                "Move the fingertip straight along one Cartesian direction by distance_mm while preserving wrist pitch and roll. "
                "Ideal for fine visual alignment while hovering directly above an object (typical step 8..25mm)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "direction": {
                        "type": "string",
                        "enum": ["forward", "backward", "left", "right", "up", "down"],
                        "description": "forward(+X), backward(-X), left(+Y arm's left), right(-Y arm's right), up(+Z), down(-Z).",
                    },
                    "distance_mm": {"type": "number", "description": "Step distance in mm (5..120). Use 8..20mm when fine-aligning overhead."},
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["direction", "distance_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "move_to",
            "description": (
                "Move the fingertip center point to an absolute pose (x_mm, y_mm, z_mm) in the robot base frame. "
                "+X is forward; +Y is arm's LEFT (-Y is RIGHT); +Z is UP."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "x_mm": {"type": "number", "description": "Forward distance from base in mm (typically 90..405 depending on Z height within the 3D spherical workspace)."},
                    "y_mm": {"type": "number", "description": "Lateral offset in mm (-240..240)."},
                    "z_mm": {"type": "number", "description": "Height Z in robot base frame in mm (-160..260)."},
                    "pitch_deg": {"type": "number", "description": "Finger pitch below horizontal (90 = straight down)."},
                    "roll_deg": {"type": "number", "description": "Optional 5th axis wrist_roll deg (default keeps current roll or 0)."},
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["x_mm", "y_mm", "z_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "pick_xy",
            "description": "Pick an object at explicit robot base center coordinates (pick_x_mm, pick_y_mm) in mm (auto single-jaw compensation).",
            "parameters": {
                "type": "object",
                "properties": {
                    "pick_x_mm": {"type": "number", "description": "Target center X in robot base frame (mm)."},
                    "pick_y_mm": {"type": "number", "description": "Target center Y in robot base frame (mm)."},
                    "object_height_mm": {"type": "number", "description": "Estimated object height in mm (default 25)."},
                    "object_width_mm": {"type": "number", "description": "Estimated grasp width in mm (default 25)."},
                    "roll_deg": {"type": "number", "description": "Optional 5th axis wrist_roll deg (default 0 or calibrated record_roll_deg)."},
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["pick_x_mm", "pick_y_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "pick_and_place_xy",
            "description": "Execute a full pick-and-place sequence using explicit robot base center coordinates (mm) with auto single-jaw compensation.",
            "parameters": {
                "type": "object",
                "properties": {
                    "pick_x_mm": {"type": "number", "description": "Target X in robot base frame (mm)."},
                    "pick_y_mm": {"type": "number", "description": "Target Y in robot base frame (mm)."},
                    "place_x_mm": {"type": "number", "description": "Destination X in robot base frame (mm)."},
                    "place_y_mm": {"type": "number", "description": "Destination Y in robot base frame (mm)."},
                    "object_height_mm": {"type": "number", "description": "Estimated picked object height in mm (default 25)."},
                    "object_width_mm": {"type": "number", "description": "Estimated grasp width in mm (default 25)."},
                    "place_height_mm": {"type": "number", "description": "Release height above tabletop in mm (estimate from object/container height)."},
                    "roll_deg": {"type": "number", "description": "Optional 5th axis wrist_roll deg (default 0 or calibrated record_roll_deg)."},
                    "why": {"type": "string", "description": "Brief reasoning."},
                },
                "required": ["pick_x_mm", "pick_y_mm", "place_x_mm", "place_y_mm", "why"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "open_gripper",
            "description": "Open the gripper jaws fully (100% open).",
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
                "Close the gripper jaws to grasp an object and check calibrated holding state. "
                "Returns holding=true if an object is firmly clamped, or holding=false if empty."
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
            "description": "Directly command individual joint angles (degrees) or gripper_pct (0..100). Omitted joints stay unchanged.",
            "parameters": {
                "type": "object",
                "properties": {
                    "shoulder_pan": {"type": "number", "description": "Base pan deg [-105..105]."},
                    "shoulder_lift": {"type": "number", "description": "Shoulder pitch deg [-95..88]."},
                    "elbow_flex": {"type": "number", "description": "Elbow flex deg [-92..95]."},
                    "wrist_flex": {"type": "number", "description": "Wrist pitch deg [-98..102]."},
                    "wrist_roll": {"type": "number", "description": "Wrist roll deg [-150..150]."},
                    "gripper_pct": {"type": "number", "description": "Optional jaw opening 0..100."},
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
            "description": "Swing the arm aside to clear the tabletop view.",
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
            "description": "Finish the task once visually verified (e.g. object picked up cleanly or placed at destination), or stop if impossible.",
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

from so101.agent.tool_registry import tool_registry  # noqa: E402

tool_registry.register_schemas(AGENT_TOOLS)


def get_agent_tools() -> list[dict[str, Any]]:
    """返回全部可用工具的 OpenAI Function Schema（内置工具 + 注册表动态扩展工具）。"""
    return tool_registry.list_schemas()
