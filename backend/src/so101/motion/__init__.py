"""运动执行：闭环轨迹、夹爪、预设与指令解析。"""
from so101.motion.commands import parse_and_apply_command
from so101.motion.gripper import execute_gripper
from so101.motion.presets import adjust_to_cruise_height, safe_move_to_preset
from so101.motion.trajectory import execute_safe_trajectory, execute_smooth_trajectory, read_arm_ticks, read_arm_state

__all__ = [
    "adjust_to_cruise_height",
    "execute_gripper",
    "execute_safe_trajectory",
    "execute_smooth_trajectory",
    "parse_and_apply_command",
    "read_arm_ticks",
    "read_arm_state",
    "safe_move_to_preset",
]
