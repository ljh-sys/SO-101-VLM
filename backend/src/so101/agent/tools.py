"""提供给模型的工具定义。"""
from __future__ import annotations

from typing import Any

AGENT_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "move_to",
            "description": (
                "Move the fingertip center point to an absolute pose (x_mm, y_mm, z_mm) in the robot base frame. "
                "+X is forward away from the arm base; +Y is the arm's own LEFT (-Y is arm's RIGHT); +Z is UP in base frame "
                "(can be negative below chassis deck; follow the fixed safety height in prompt and visually judge target descent/lift depth). "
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
