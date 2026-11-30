"""SE(2) rigid transforms: the algebra every other module depends on.

A 2D pose is (x, y, theta). We need three operations constantly:
composition, inversion, and applying a pose to a set of points. Getting any
of them subtly wrong produces a SLAM system that looks plausible and drifts,
so each one is unit-tested against a numerical check.
"""
from __future__ import annotations

import numpy as np

Pose = np.ndarray          # shape (3,) = [x, y, theta]


def wrap_angle(a: float | np.ndarray) -> float | np.ndarray:
    """Normalise to (-pi, pi]. Every angle that leaves this module is wrapped.

    Unwrapped angles are a classic SLAM bug: a heading of 3.15 rad and one of
    -3.13 rad are 0.003 rad apart, but subtracting them naively gives 6.28.
    """
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def pose_to_matrix(p: Pose) -> np.ndarray:
    """(x, y, theta) -> 3x3 homogeneous matrix."""
    x, y, th = float(p[0]), float(p[1]), float(p[2])
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def matrix_to_pose(T: np.ndarray) -> Pose:
    """3x3 homogeneous matrix -> (x, y, theta), theta wrapped."""
    return np.array([T[0, 2], T[1, 2], wrap_angle(np.arctan2(T[1, 0], T[0, 0]))])


def compose(a: Pose, b: Pose) -> Pose:
    """a then b, i.e. the pose of b expressed in a's parent frame."""
    return matrix_to_pose(pose_to_matrix(a) @ pose_to_matrix(b))


def inverse(p: Pose) -> Pose:
    """The transform that undoes p."""
    x, y, th = float(p[0]), float(p[1]), float(p[2])
    c, s = np.cos(th), np.sin(th)
    return np.array([-(c * x + s * y), -(-s * x + c * y), wrap_angle(-th)])


def relative(a: Pose, b: Pose) -> Pose:
    """b expressed in a's frame: inverse(a) * b. This IS a pose-graph edge."""
    return compose(inverse(a), b)


def transform_points(p: Pose, pts: np.ndarray) -> np.ndarray:
    """Apply pose p to an (N, 2) array of points."""
    if pts.size == 0:
        return pts.reshape(0, 2)
    # Most transposed inputs die on their own: (2, N) with N != 2 has an
    # inner-dimension mismatch against R.T and numpy raises. The case this
    # check is really for is a TWO-point scan, where (2, 2) is ambiguous --
    # both readings multiply, and the wrong one returns a plausible (2, 2).
    # Checking the shape turns a narrow silent failure into a loud one, and
    # makes the convention self-documenting for every other caller.
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(
            f"transform_points wants (N, 2) points; got {pts.shape}. "
            "For two points, (2, 2) would transform without error and be wrong.")
    x, y, th = float(p[0]), float(p[1]), float(p[2])
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T + np.array([x, y])
