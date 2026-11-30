"""Point-to-point ICP for 2D scans, in NumPy, with the maths exposed.

Spec 4: the core mathematics uses NumPy/SciPy so readers can inspect the
algorithm. No Open3D, no hidden solver.

The loop is four steps:

    1. ASSOCIATE   for each source point, the nearest target point
    2. CENTRE      subtract both centroids
    3. ROTATE      the 2x2 SVD that best aligns the centred clouds (Kabsch)
    4. APPLY       move the source, repeat

Step 3 is exact: given correct correspondences, Kabsch returns the optimal
rigid transform in one shot, to machine precision. Step 1 is the one that
fails, and every real ICP failure is an association failure wearing a
different hat.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from scan_processing.se2 import (Pose, matrix_to_pose, pose_to_matrix,
                                 transform_points, wrap_angle)


@dataclass
class ICPResult:
    pose: Pose                       # source -> target transform
    rmse: float                      # final residual, metres
    iterations: int
    converged: bool
    inlier_fraction: float
    history: list[float] = field(default_factory=list)

    def __repr__(self) -> str:       # noqa: D105
        return (f"ICPResult(pose=[{self.pose[0]:+.4f} {self.pose[1]:+.4f} "
                f"{np.degrees(self.pose[2]):+.3f}deg] rmse={self.rmse:.5f} "
                f"iters={self.iterations} converged={self.converged} "
                f"inliers={self.inlier_fraction:.2f})")


def nearest_neighbours(src: np.ndarray, tgt: np.ndarray
                       ) -> tuple[np.ndarray, np.ndarray]:
    """Brute-force NN. O(N*M), and honest about it.

    MEASURED 2026-09-15 by slam_evaluation/nn_cost.py, which corrected what
    this docstring used to claim ("at 541 beams thinned to a few hundred
    points it is not the bottleneck"):

        330 points (the real count: 541 beams -> 407 valid -> 330 at 7 cm)
            brute 1.94 ms   kd-tree 0.14 ms   14x faster
            = ~51% of a real ICP iteration, so it IS the bottleneck,
              it just FITS: 78 ms for 40 iterations, 78% of a 10 Hz budget
        541 points (no subsampling)
            225 ms for 40 iterations -- 2.2x over budget

    (Run-to-run spread is 3.7%, so those are 2-3 s.f. figures, not exact.)

    So the honest statement is: brute force is the version you can read, and
    it fits the budget ONLY because the scan is subsampled first. Remove the
    subsample, or move to a denser scanner, and this is the first thing that
    breaks. A KD-tree is the fix and costs 3 lines; see nn_cost.
    """
    d2 = ((src[:, None, :] - tgt[None, :, :]) ** 2).sum(-1)
    idx = d2.argmin(1)
    return idx, np.sqrt(d2[np.arange(len(src)), idx])


def best_fit_transform(src: np.ndarray, tgt: np.ndarray) -> Pose:
    """Optimal SE(2) transform for KNOWN correspondences (Kabsch/Umeyama).

    With correct pairs this is exact - no iteration, no learning rate.
    """
    cs, ct = src.mean(0), tgt.mean(0)
    H = (src - cs).T @ (tgt - ct)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:          # a reflection is not a rotation
        Vt = Vt.copy()
        Vt[-1] *= -1
        R = Vt.T @ U.T
    t = ct - R @ cs
    return np.array([t[0], t[1], wrap_angle(np.arctan2(R[1, 0], R[0, 0]))])


def icp(src: np.ndarray, tgt: np.ndarray, *,
        init: Pose | None = None,
        max_iterations: int = 40,
        tolerance: float = 1e-5,
        max_correspondence_distance: float = 0.5,
        trim_fraction: float = 0.0) -> ICPResult:
    """Align `src` onto `tgt`. Returns the transform taking src into tgt.

    max_correspondence_distance rejects pairs further apart than a plausible
    motion. Set it too small and ICP cannot move; too large and it happily
    pairs a wall with a completely different wall.
    """
    if len(src) < 3 or len(tgt) < 3:
        return ICPResult(np.zeros(3), float("inf"), 0, False, 0.0)

    cur = np.array(init, dtype=float) if init is not None else np.zeros(3)
    moved = transform_points(cur, src)
    prev, hist = None, []
    it, converged = 0, False

    for it in range(1, max_iterations + 1):
        idx, dist = nearest_neighbours(moved, tgt)
        keep = dist <= max_correspondence_distance
        if trim_fraction > 0 and keep.sum() > 3:
            cut = np.percentile(dist[keep], 100 * (1 - trim_fraction))
            keep &= dist <= cut
        if keep.sum() < 3:
            break

        step = best_fit_transform(moved[keep], tgt[idx][keep])
        moved = transform_points(step, moved)
        cur = matrix_to_pose(pose_to_matrix(step) @ pose_to_matrix(cur))

        rmse = float(np.sqrt((dist[keep] ** 2).mean()))
        hist.append(rmse)
        if prev is not None and abs(prev - rmse) < tolerance:
            converged = True
            break
        prev = rmse

    idx, dist = nearest_neighbours(moved, tgt)
    keep = dist <= max_correspondence_distance
    rmse = float(np.sqrt((dist[keep] ** 2).mean())) if keep.any() else float("inf")
    return ICPResult(cur, rmse, it, converged,
                     float(keep.mean()), hist)
