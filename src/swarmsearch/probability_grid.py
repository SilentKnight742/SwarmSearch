"""
The belief map: "how likely is it that an unfound target is in this cell?"

The search area (any polygon) is cut into square cells. Each cell i holds
q[i] = P(cell i contains a target we haven't found yet).

Prior (before any drone flies):
    A "last seen" point plus a spread (sigma) gives a Gaussian bump, mixed
    with a small uniform floor so no cell is ever impossible. The map is
    scaled so the cells add up to the expected number of targets.

Update after a look that found nothing (Bayes' rule, per cell):
    pd     = chance the camera would have seen a target in that cell
    q_new  = q * (1 - pd) / (1 - q * pd)
    Cells the drone looked at hard drop a lot; cells it barely saw drop a
    little; cells out of range don't change.

Update after a detection:
    That target is found, so its cell is set to 0.

We also track miss[i] = P(a target in cell i would have been missed by all
looks so far). 1 - miss is the "probability of detection" (POD) per cell,
which gives an honest coverage number for both search methods.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .sensor import SensorModel

Point = tuple[float, float]


def points_in_polygon(xs: np.ndarray, ys: np.ndarray, polygon: list[Point]) -> np.ndarray:
    """Vectorised ray-casting point-in-polygon test (polygon in metres)."""
    inside = np.zeros(xs.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        crosses = (y1 > ys) != (y2 > ys)
        with np.errstate(divide="ignore", invalid="ignore"):
            x_at_y = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (xs < x_at_y)
    return inside


@dataclass
class GridSpec:
    x0: float          # east of the first cell's lower-left corner
    y0: float          # north of the first cell's lower-left corner
    cell_m: float
    nx: int            # cells along east
    ny: int            # cells along north


class ProbabilityGrid:
    def __init__(self, polygon: list[Point], cell_m: float = 10.0):
        if len(polygon) < 3:
            raise ValueError("Search area needs at least 3 corners.")
        xs = [p[0] for p in polygon]
        ys = [p[1] for p in polygon]
        x0, y0 = min(xs), min(ys)
        nx = max(1, int(np.ceil((max(xs) - x0) / cell_m)))
        ny = max(1, int(np.ceil((max(ys) - y0) / cell_m)))
        self.spec = GridSpec(x0, y0, cell_m, nx, ny)
        self.polygon = list(polygon)

        # Cell centres, shape (ny, nx): row = north index, column = east index.
        cx = x0 + (np.arange(nx) + 0.5) * cell_m
        cy = y0 + (np.arange(ny) + 0.5) * cell_m
        self.cx, self.cy = np.meshgrid(cx, cy)
        self.mask = points_in_polygon(self.cx, self.cy, polygon)
        if not self.mask.any():
            raise ValueError("Search area is smaller than one grid cell.")

        self.q = np.zeros((ny, nx))       # belief: unfound target in cell
        self.miss = np.ones((ny, nx))     # chance a target here was missed so far

    # ------------------------------------------------------------------ prior
    def set_prior(
        self,
        expected_targets: float,
        last_seen: Point | None = None,
        sigma_m: float = 100.0,
        uniform_weight: float = 0.15,
    ) -> None:
        """Gaussian around last_seen mixed with a uniform floor.
        With no last_seen point the prior is uniform."""
        uniform = self.mask.astype(float)
        uniform /= uniform.sum()
        if last_seen is None:
            density = uniform
        else:
            d2 = (self.cx - last_seen[0]) ** 2 + (self.cy - last_seen[1]) ** 2
            bump = np.exp(-d2 / (2.0 * sigma_m ** 2)) * self.mask
            if bump.sum() == 0:            # last-seen point far outside the area
                bump = uniform.copy()
            bump /= bump.sum()
            density = (1.0 - uniform_weight) * bump + uniform_weight * uniform
        # Expected number of targets per cell; capped so it stays a probability.
        self.q = np.clip(density * expected_targets, 0.0, 0.95)

    # -------------------------------------------------------------- utilities
    def cell_of(self, x: float, y: float) -> tuple[int, int] | None:
        s = self.spec
        col = int((x - s.x0) // s.cell_m)
        row = int((y - s.y0) // s.cell_m)
        if 0 <= row < s.ny and 0 <= col < s.nx:
            return row, col
        return None

    def window(self, x: float, y: float, radius_m: float):
        """Row/column slices covering a square of half-width radius_m."""
        s = self.spec
        c0 = max(0, int((x - radius_m - s.x0) // s.cell_m))
        c1 = min(s.nx, int((x + radius_m - s.x0) // s.cell_m) + 1)
        r0 = max(0, int((y - radius_m - s.y0) // s.cell_m))
        r1 = min(s.ny, int((y + radius_m - s.y0) // s.cell_m) + 1)
        return slice(r0, r1), slice(c0, c1)

    def detection_footprint(self, x: float, y: float, sensor: SensorModel):
        """pd for every cell near (x, y): returns (rows, cols, pd array)."""
        rows, cols = self.window(x, y, sensor.max_range_m)
        d = np.hypot(self.cx[rows, cols] - x, self.cy[rows, cols] - y)
        pd = sensor.detection_probability(d) * self.mask[rows, cols]
        return rows, cols, pd

    # ---------------------------------------------------------------- updates
    def observe_miss(self, x: float, y: float, sensor: SensorModel) -> None:
        """A drone at (x, y) looked and saw nothing: Bayes update."""
        rows, cols, pd = self.detection_footprint(x, y, sensor)
        q = self.q[rows, cols]
        self.q[rows, cols] = q * (1.0 - pd) / (1.0 - q * pd)
        self.miss[rows, cols] *= 1.0 - pd

    def mark_found(self, x: float, y: float) -> None:
        """A target was confirmed at (x, y): it's no longer missing."""
        cell = self.cell_of(x, y)
        if cell is not None:
            self.q[cell] = 0.0

    # ---------------------------------------------------------------- metrics
    def coverage(self, pod_threshold: float = 0.8) -> float:
        """Share of the area where a target would by now have been seen
        with at least pod_threshold probability."""
        pod = 1.0 - self.miss
        return float((pod[self.mask] >= pod_threshold).mean())

    def fully_searched(self, pod_threshold: float = 0.95) -> bool:
        """True once every cell has been looked at hard enough that a target
        there would have been seen with at least pod_threshold probability.
        Used as the stopping rule when a target can't be found: after this,
        a target inside the area is missed less than 5% of the time."""
        pod = 1.0 - self.miss
        return bool((pod[self.mask] >= pod_threshold).all())

    def remaining_mass(self) -> float:
        """Expected number of targets still unfound, per the belief map."""
        return float(self.q[self.mask].sum())
