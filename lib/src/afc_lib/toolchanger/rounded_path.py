# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# Rounded path code is based off the klipper-toolchanger project
# https://github.com/viesturz/klipper-toolchanger/blob/main/klipper/extras/rounded_path.py
# Originally authored by:
#   Copyright (C) 2025 Viesturs Zarins <viesturz@gmail.com>
#   Copyright (C) 2025 Ingo Donasch <ingo@donasch.net>
# and licensed under the GNU General Public License v3.0. This version replaces numpy with plain
# python for the bezier math so it runs on low powered printer boards.
#
# Full license text available at: https://www.gnu.org/licenses/gpl-3.0.html
#
# Vector and bezier math of ROUNDED_G0, see extras/AFC_rounded_path.py.
#
# Optimizes travel paths by minimizing speed changes at sharp corners. Each corner is rounded to a
# maximum deviation distance of D. Since each corner depends on the next one, the chain needs to
# end with a D=0 command to flush pending moves. Coordinates created here become G0 commands.

from __future__ import annotations

import math
from typing import List

EPSILON = 1e-9
EPSILON_ANGLE = 0.001


class ControlPoint:
    def __init__(self, x: float, y: float, z: float, d: float, f: float) -> None:
        """
        Point on a rounded path.

        :param x: X position
        :param y: Y position
        :param z: Z position
        :param d: Maximum deviation distance allowed from this corner
        :param f: Feedrate for the move to this point, 0 keeps the previous feedrate
        """
        self.vec: List[float] = [x, y, z]
        self.f: float = f
        self.maxd: float = d
        self.angle: float = 0.0
        # Distance to the previous point
        self.len: float = 0.0
        # Max distance of the rounding from the corner based on D and angle
        self.lin_d: float = 0.0
        self.lin_d_to_r: float = 0.0


def vec_to(f: ControlPoint, t: ControlPoint) -> List[float]:
    """
    Vector from one control point to another.

    :param f: Start point
    :param t: End point
    :return List[float]: Vector from `f` to `t`
    """
    return [t.vec[i] - f.vec[i] for i in range(3)]


def vec_add(f: List[float], t: List[float]) -> List[float]:
    """
    Add two vectors.

    :param f: First vector
    :param t: Second vector
    :return List[float]: Sum of the vectors
    """
    return [f[i] + t[i] for i in range(3)]


def vec_mul(f: List[float], n: float) -> List[float]:
    """
    Scale a vector.

    :param f: Vector to scale
    :param n: Scale factor
    :return List[float]: Scaled vector
    """
    return [f[i] * n for i in range(3)]


def vec_dist(v0: List[float], v1: List[float]) -> float:
    """
    Distance between two positions.

    :param v0: First position
    :param v1: Second position
    :return float: Euclidean distance
    """
    return math.hypot(v0[0] - v1[0], v0[1] - v1[1], v0[2] - v1[2])


def vec_norm(vec: List[float]) -> List[float]:
    """
    Normalize a vector.

    :param vec: Vector to normalize, must not be zero length
    :return List[float]: Unit vector
    """
    invlen = 1.0 / math.hypot(*vec)
    return [x * invlen for x in vec]


def vec_angle(vec1: List[float], vec2: List[float]) -> float:
    """
    Angle between two vectors.

    :param vec1: First vector
    :param vec2: Second vector
    :return float: Angle in radians
    """
    crossx = vec1[1] * vec2[2] - vec1[2] * vec2[1]
    crossy = vec1[2] * vec2[0] - vec1[0] * vec2[2]
    crossz = vec1[0] * vec2[1] - vec1[1] * vec2[0]
    cross = math.hypot(crossx, crossy, crossz)
    dot = vec1[0] * vec2[0] + vec1[1] * vec2[1] + vec1[2] * vec2[2]
    return math.atan2(cross, dot)


def bezier_curve(start: List[float], tip: List[float], end: List[float],
                 numpoints: int) -> List[List[float]]:
    """
    Quadratic bezier curve sampled at evenly spaced parameters.

    :param start: Curve start point
    :param tip: Control point, the corner being rounded
    :param end: Curve end point
    :param numpoints: Number of points to return, at least 2
    :return List[List[float]]: Points from `start` to `end`
    """
    points = []
    for k in range(numpoints):
        u = k / (numpoints - 1)
        w_start = (1 - u) ** 2
        w_tip = 2 * u * (1 - u)
        w_end = u ** 2
        points.append([w_start * start[d] + w_tip * tip[d] + w_end * end[d] for d in range(3)])
    return points
