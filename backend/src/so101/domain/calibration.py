"""垂直腕部回归拟合。"""
from __future__ import annotations


def fit_vertical_model(samples: list[tuple[int, int, int]]) -> tuple[float, float, float, float]:
    """最小二乘拟合 t4 = a*t2 + b*t3 + c。"""
    n = len(samples)
    if n < 3:
        return -0.3824, -0.8076, 5441.0, 0.0

    sum_x1 = sum(s[0] for s in samples)
    sum_x2 = sum(s[1] for s in samples)
    sum_y = sum(s[2] for s in samples)

    sum_x1_sq = sum(s[0] ** 2 for s in samples)
    sum_x2_sq = sum(s[1] ** 2 for s in samples)
    sum_x1_x2 = sum(s[0] * s[1] for s in samples)

    sum_x1_y = sum(s[0] * s[2] for s in samples)
    sum_x2_y = sum(s[1] * s[2] for s in samples)

    def det3(m: list[list[float]]) -> float:
        return (
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        )

    M = [
        [float(sum_x1_sq), float(sum_x1_x2), float(sum_x1)],
        [float(sum_x1_x2), float(sum_x2_sq), float(sum_x2)],
        [float(sum_x1), float(sum_x2), float(n)],
    ]
    det_M = det3(M)
    if abs(det_M) < 1e-5:
        return -0.3824, -0.8076, 5441.0, 0.0

    rhs = [float(sum_x1_y), float(sum_x2_y), float(sum_y)]

    Ma = [list(r) for r in M]
    for i in range(3):
        Ma[i][0] = rhs[i]
    Mb = [list(r) for r in M]
    for i in range(3):
        Mb[i][1] = rhs[i]
    Mc = [list(r) for r in M]
    for i in range(3):
        Mc[i][2] = rhs[i]

    a = det3(Ma) / det_M
    b = det3(Mb) / det_M
    c = det3(Mc) / det_M

    mae = sum(abs(a * s[0] + b * s[1] + c - s[2]) for s in samples) / n
    return round(a, 4), round(b, 4), round(c, 2), round(mae, 1)
