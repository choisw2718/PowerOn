"""LaserScan -> usable Cartesian points, with every invalid case named.

Spec 7.3: filter invalid, noisy and out-of-range measurements. The cases a
2D lidar actually produces, and what each one means:

  inf / nan      nothing was returned. NOT a measurement of free space at
                 range_max; putting a point there invents a wall.
  r <= range_min the sensor cannot see its own housing. Garbage, not a
                 very close obstacle.
  r >= range_max beyond the sensor. Same as inf.

Dropping these is not a detail - a matcher fed phantom max-range points
matches against a circle of fake geometry that moves with the robot.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class ScanStats:
    beams: int
    valid: int
    dropped_nonfinite: int
    dropped_near: int
    dropped_far: int

    @property
    def valid_fraction(self) -> float:
        return self.valid / self.beams if self.beams else 0.0


def scan_to_points(ranges, angle_min: float, angle_increment: float,
                   range_min: float, range_max: float,
                   ) -> tuple[np.ndarray, ScanStats]:
    """Polar ranges -> (N, 2) points in the sensor frame, plus what we dropped."""
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    ang = angle_min + np.arange(n) * angle_increment

    finite = np.isfinite(r)
    near = finite & (r <= range_min)
    far = finite & (r >= range_max - 1e-9)
    good = finite & ~near & ~far

    pts = np.stack([r[good] * np.cos(ang[good]),
                    r[good] * np.sin(ang[good])], axis=1)
    return pts, ScanStats(n, int(good.sum()), int((~finite).sum()),
                          int(near.sum()), int(far.sum()))


def subsample(pts: np.ndarray, min_spacing: float) -> np.ndarray:
    """Grid-based thinning: keep one point per `min_spacing` cell.

    Why this and not "every k-th beam": a lidar's angular sampling is uniform
    in ANGLE, so a far wall is sampled sparsely and a near one densely. Taking
    every k-th beam keeps that bias; the near wall then dominates the ICP cost
    purely because it has more points, not because it is more informative.
    """
    if pts.size == 0 or min_spacing <= 0:
        return pts
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(
            f"subsample wants (N, 2) points; got {pts.shape}")
    keys = np.round(pts / min_spacing).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return pts[np.sort(idx)]


def radius_outlier_filter(pts: np.ndarray, radius: float = 0.25,
                          min_neighbours: int = 2) -> np.ndarray:
    """Drop points with too few neighbours inside `radius`.

    Removes isolated returns: a speck of dust, a reflective glint, one beam
    that caught the edge of a moving person.
    """
    if len(pts) <= min_neighbours:
        return pts
    d2 = ((pts[:, None, :] - pts[None, :, :]) ** 2).sum(-1)
    counts = (d2 <= radius * radius).sum(1) - 1        # exclude self
    return pts[counts >= min_neighbours]
