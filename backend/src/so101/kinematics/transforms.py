"""4x4 齐次变换与 URDF 静态链。"""
from __future__ import annotations

import math

# URDF 关节原点（米）与 RPY（弧度）
_JOINTS_URDF: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),      # J1 底座旋转
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),               # J2 肩部俯仰
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),     # J3 肘部弯曲
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),      # J4 腕部俯仰
    ((5.55112e-17, -0.0611, 0.0181), (-1.5708717, 1.5221168, -0.0000781)),      # J5 腕部旋转（0°=定爪在左+Y、动爪在右-Y）
)
_FIXED_TIP_XYZ = (-0.0079, -0.000218121, -0.0981274)
_FIXED_TIP_RPY = (0.0, 3.14159, 0.0)


def rot_x(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[1.0, 0.0, 0.0, 0.0], [0.0, c, -s, 0.0], [0.0, s, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def rot_y(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def rot_z(a: float) -> list[list[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def matmul(A: list[list[float]], B: list[list[float]]) -> list[list[float]]:
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> list[list[float]]:
    T = matmul(rot_z(rpy[2]), matmul(rot_y(rpy[1]), rot_x(rpy[0])))
    T[0][3], T[1][3], T[2][3] = xyz[0], xyz[1], xyz[2]
    return T


STATIC_TFS = [transform(xyz, rpy) for xyz, rpy in _JOINTS_URDF]
TIP_TF = transform(_FIXED_TIP_XYZ, _FIXED_TIP_RPY)
