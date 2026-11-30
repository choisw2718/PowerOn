"""Probabilistic occupancy grid in log odds, with Bresenham ray tracing.

Why log odds and not probability: the Bayesian update for a cell is a
product of probabilities, which underflows and needs a division every step.
In log odds the same update is an ADDITION:

    l_new = l_old + l_inverse_sensor_model - l_prior

so integrating a scan is just adding a constant to every cell a beam
crosses. Clamping the total keeps a cell able to change its mind when the
world changes - without clamps, a cell seen free 500 times can never become
occupied.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def prob_to_logodds(p: float | np.ndarray) -> float | np.ndarray:
    return np.log(p / (1.0 - p))


def logodds_to_prob(l: float | np.ndarray) -> float | np.ndarray:
    return 1.0 - 1.0 / (1.0 + np.exp(l))


def bresenham(x0: int, y0: int, x1: int, y1: int) -> np.ndarray:
    """Integer grid cells on the line (x0,y0)->(x1,y1), endpoint EXCLUDED.

    Integer-only: no floating point, so a ray can never skip a cell or
    visit one twice - both of which corrupt a log-odds map.
    """
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx - dy
    out = []
    x, y = x0, y0
    while True:
        if x == x1 and y == y1:
            break
        out.append((x, y))
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return np.array(out, dtype=np.int32) if out else np.zeros((0, 2), np.int32)


@dataclass
class OccupancyGrid:
    resolution: float = 0.05
    width: int = 400
    height: int = 400
    origin_x: float = -10.0
    origin_y: float = -10.0
    l_occ: float = prob_to_logodds(0.75)
    l_free: float = prob_to_logodds(0.35)
    l_min: float = -4.0
    l_max: float = 4.0

    def __post_init__(self) -> None:
        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)

    def world_to_grid(self, pts: np.ndarray) -> np.ndarray:
        g = np.empty((len(pts), 2), dtype=np.int32)
        g[:, 0] = np.floor((pts[:, 0] - self.origin_x) / self.resolution)
        g[:, 1] = np.floor((pts[:, 1] - self.origin_y) / self.resolution)
        return g

    def in_bounds(self, g: np.ndarray) -> np.ndarray:
        return ((g[:, 0] >= 0) & (g[:, 0] < self.width) &
                (g[:, 1] >= 0) & (g[:, 1] < self.height))

    def integrate(self, sensor_xy: np.ndarray, hits: np.ndarray) -> None:
        """One scan: free along each ray, occupied at each endpoint."""
        if len(hits) == 0:
            return
        s = self.world_to_grid(sensor_xy.reshape(1, 2))[0]
        g = self.world_to_grid(hits)
        ok = self.in_bounds(g)
        for (gx, gy) in g[ok]:
            cells = bresenham(int(s[0]), int(s[1]), int(gx), int(gy))
            if len(cells):
                m = ((cells[:, 0] >= 0) & (cells[:, 0] < self.width) &
                     (cells[:, 1] >= 0) & (cells[:, 1] < self.height))
                c = cells[m]
                self.log_odds[c[:, 1], c[:, 0]] = np.clip(
                    self.log_odds[c[:, 1], c[:, 0]] + self.l_free,
                    self.l_min, self.l_max)
            self.log_odds[gy, gx] = np.clip(
                self.log_odds[gy, gx] + self.l_occ, self.l_min, self.l_max)

    def to_ros_data(self) -> np.ndarray:
        """nav_msgs/OccupancyGrid data: -1 unknown, 0..100 probability."""
        out = np.full(self.log_odds.shape, -1, dtype=np.int8)
        known = np.abs(self.log_odds) > 1e-6
        out[known] = (logodds_to_prob(self.log_odds[known]) * 100).astype(np.int8)
        return out.ravel()
