"""Rigid transforms with URDF conventions (fixed-axis roll, pitch, yaw)."""
from __future__ import annotations

import math

import numpy as np


def rpy_to_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(m) -> list[float]:
    sp = -m[2][0]
    if abs(sp) > 1 - 1e-12:  # gimbal lock: put everything in yaw
        return [0.0, math.copysign(math.pi / 2, sp), math.atan2(-m[0][1], m[1][1])]
    return [math.atan2(m[2][1], m[2][2]), math.asin(sp), math.atan2(m[1][0], m[0][0])]


def pose(xyz, rpy) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rpy_to_matrix(rpy)
    out[:3, 3] = xyz
    return out


def inverse(m: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def fmt(value: float) -> str:
    """Short decimal text without '-0' or float noise."""
    if abs(value) < 1e-12:
        return "0"
    text = f"{value:.9g}"
    return text


def fmt_vec(values) -> str:
    # Lengths below a nanometre and angles below a nanoradian are rounding noise.
    return " ".join(fmt(0.0 if abs(v) < 1e-9 else v) for v in values)
