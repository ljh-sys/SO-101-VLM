"""舵机刻度、物理限位与安全位姿。"""
from __future__ import annotations

POSITION_MIN = 0
POSITION_MAX = 4095
POSITION_CENTER = 2048
GOAL_SPEED_MAX = 4095

TICKS_PER_DEG = 4096.0 / 360.0
DEG_PER_TICK = 360.0 / 4096.0

# 关节角度安全范围（URDF 限位，保持肘部朝上）
JOINT_LIMITS_DEG: tuple[tuple[float, float], ...] = (
    (-105.0, 105.0),   # J1 底座旋转
    (-95.0, 88.0),     # J2 肩部俯仰（<=88 避免肘部反折）
    (-92.0, 95.0),     # J3 肘部弯曲
    (-98.0, 102.0),    # J4 腕部俯仰
    (-150.0, 150.0),   # J5 腕部旋转
)

# 基坐标系工作空间（mm），允许负 Z
X_MIN_MM, X_MAX_MM = 90.0, 325.0
Y_MIN_MM, Y_MAX_MM = -240.0, 240.0
Z_FLOOR_MM, Z_MAX_MM = -160.0, 260.0
MAX_STEP_MM = 120.0

# 夹爪标定：机械限位约 1434（闭合）与 2886（张开），两端各留余量
GRIPPER_OPEN = 2850     # 100% 张开
GRIPPER_CLOSE = 1450    # 0% 闭合
GRIPPER_HOLD_MIN = 1535 # 空闭到底约 1450，夹住物体时停得更高
GRIPPER_HOLD_MAX = 2730 # 高于此值视为基本未夹住

# 闭环运动参数
CLAMP_TICKS = 60          # 每拍最小步长（约 5.3 度）
LEAD_TICKS = 720          # 允许领先实际位置的最大刻度（约 63 度，避免常规抬升/平移中途被 25Hz 重复刷写打断舵机内部 S 曲线）
CONTROL_HZ = 25.0

# 默认高度与步长（存云端 PostgreSQL）
DEFAULT_CRUISE_Z = 70.0
DEFAULT_GRASP_Z = 12.0
DEFAULT_STEP_MM = 20.0

# 安全归位姿态（190, 0, 75mm，pitch=90）
SAFE_HOME_TICKS: dict[int, int] = {
    1: 2048,
    2: 1852,
    3: 2261,
    4: 3054,
    5: 2048,
    6: GRIPPER_OPEN,
}

# 侧移让开相机视野的姿态（X=119.4, Y=-139.7, Z=61.9mm）
PARK_OUT_OF_VIEW_TICKS: dict[int, int] = {
    1: 2731,
    2: 1593,
    3: 2560,
    4: 2788,
    5: 2048,
    6: GRIPPER_OPEN,
}
