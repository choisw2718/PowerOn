"""Scan correction: a scan is not taken at a single instant.

A 50 Hz scanner sweeps 720 beams over 20 ms. If the robot is moving at 1 m/s
it travels 20 mm during that sweep, so the first beam and the last beam are
taken from poses 20 mm apart -- and the scan you hand to a matcher is a rigid
cloud that never existed. Measured against drift_warehouse's 2.90 mm per-hop matcher
error, 20 mm of within-scan smear is not a rounding detail.

The fix, usually called deskewing or motion compensation, is to transform each
beam by where the sensor actually was when that beam fired:

    beam i fires at t_i = i * time_increment
    the sensor was at pose(t_i), interpolated from the velocity
    so express every point in the pose of ONE reference instant

`LaserScan` carries `time_increment` and `scan_time` precisely so this is
possible. Most code ignores them.
"""
from __future__ import annotations

import numpy as np

from scan_processing.se2 import compose, inverse, transform_points


def beam_times(n: int, time_increment: float) -> np.ndarray:
    """When each beam fired, relative to the first, in seconds."""
    return np.arange(n, dtype=float) * float(time_increment)


def deskew(points: np.ndarray, times: np.ndarray, vx: float, wz: float,
           reference: str = "end") -> np.ndarray:
    """Express every point in the sensor pose at ONE instant.

    `points` are in the sensor frame at the moment each beam fired. `vx` and
    `wz` are the body velocities over the sweep (m/s, rad/s), constant-velocity
    being the standard assumption and good over 20 ms.

    `reference` picks the instant everything is expressed in:
      "end"   the last beam -- what a matcher wants, because the pose estimate
              it produces then corresponds to the newest data
      "start" the first beam
      "mid"   the middle, which halves the worst-case correction

    Returns a cloud that is geometrically consistent: it is what the sensor
    would have seen if the whole sweep had been instantaneous.
    """
    pts = np.asarray(points, dtype=float)
    t = np.asarray(times, dtype=float)
    if len(pts) != len(t):
        raise ValueError(f"{len(pts)} points but {len(t)} times")
    if len(pts) == 0:
        return pts.copy()

    t_ref = {"end": t[-1], "start": t[0], "mid": 0.5 * (t[0] + t[-1])}[reference]
    out = np.empty_like(pts)
    # pose of the sensor at t, in the reference frame: integrate constant
    # velocity over (t - t_ref). Small angles over a 20 ms sweep, but do it
    # exactly rather than linearising -- it costs nothing.
    for i in range(len(pts)):
        dt = t[i] - t_ref
        th = wz * dt
        if abs(wz) > 1e-9:
            # exact arc for a constant-curvature motion
            dx = (vx / wz) * np.sin(th)
            dy = (vx / wz) * (1.0 - np.cos(th))
        else:
            dx, dy = vx * dt, 0.0
        pose_i = np.array([dx, dy, th])          # sensor at t_i, in ref frame
        out[i] = transform_points(pose_i, pts[i:i + 1])[0]
    return out


def smear_magnitude(vx: float, wz: float, scan_time: float) -> dict:
    """How much the scan is distorted, before you correct anything.

    Reported so a frontend can DECIDE whether correction is worth it rather
    than always paying for it.
    """
    return {"translation_m": abs(vx) * scan_time,
            "rotation_rad": abs(wz) * scan_time,
            "rotation_deg": float(np.degrees(abs(wz) * scan_time))}
