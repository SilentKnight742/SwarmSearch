"""
The two search strategies that get compared.

Both answer one question, asked every time a drone reaches its goal:
"where should this drone fly next?"

SweepPlanner (the baseline)
    The classic lawnmower. The area is split into one vertical strip per
    drone (equal area each), and each drone flies back-and-forth lanes over
    its strip. If a drone is lost, the unfinished part of its route is
    handed to the survivor with the least work left, using the v0.1
    recovery code (recovery.py) unchanged.

ProbabilityPlanner (the v0.2 method)
    Greedy "expected detections per second". For every cell it computes
    how many targets one look from there would be expected to find
    (belief map convolved with the camera's detection footprint), divides
    by the time to fly there, and goes to the best one. Other drones'
    current goals are treated as already searched, so drones spread out.
    Losing a drone needs no special handover: the unsearched probability
    is still on the map, and the survivors are drawn to it.
"""

from __future__ import annotations

import math

import numpy as np

from .models import RouteSegment, Waypoint
from .probability_grid import ProbabilityGrid
from .recovery import build_recovery_segment, choose_recovery_vehicle
from .sensor import SensorModel

Point = tuple[float, float]


class SweepPlanner:
    name = "sweep"

    def __init__(self, sensor: SensorModel):
        self.sensor = sensor
        self.routes: dict[str, RouteSegment] = {}
        self.index: dict[str, int] = {}   # waypoint each drone is flying to

    # -------------------------------------------------------------- planning
    def start(self, grid: ProbabilityGrid, drones: dict[str, Point]) -> None:
        ids = sorted(drones)
        cols_with_area = np.where(grid.mask.any(axis=0))[0]
        # Equal-area split: cumulative count of in-area cells, column by column.
        per_col = grid.mask[:, cols_with_area].sum(axis=0)
        cum = np.cumsum(per_col) / per_col.sum()
        spacing = self.sensor.sweep_lane_spacing_m()
        s = grid.spec
        for k, drone_id in enumerate(ids):
            lo, hi = k / len(ids), (k + 1) / len(ids)
            strip_cols = cols_with_area[(cum > lo) & (cum <= hi + 1e-9)]
            if strip_cols.size == 0:
                strip_cols = cols_with_area[[min(k, cols_with_area.size - 1)]]
            x_min = s.x0 + strip_cols.min() * s.cell_m
            x_max = s.x0 + (strip_cols.max() + 1) * s.cell_m
            waypoints = self._lanes(grid, x_min, x_max, spacing)
            waypoints = self._start_near(waypoints, drones[drone_id])
            self.routes[drone_id] = RouteSegment(
                segment_id=f"{drone_id}-sweep", source_uav=drone_id, waypoints=waypoints
            )
            self.index[drone_id] = 0

    @staticmethod
    def _lanes(grid: ProbabilityGrid, x_min: float, x_max: float, spacing: float):
        """North-south lanes across [x_min, x_max], clipped to the polygon."""
        s = grid.spec
        n_lanes = max(1, int(math.ceil((x_max - x_min) / spacing)))
        lane_gap = (x_max - x_min) / n_lanes
        points: list[Waypoint] = []
        up = True
        for i in range(n_lanes):
            x = x_min + (i + 0.5) * lane_gap
            col = min(s.nx - 1, max(0, int((x - s.x0) // s.cell_m)))
            rows = np.where(grid.mask[:, col])[0]
            if rows.size == 0:
                continue
            y_lo = s.y0 + rows.min() * s.cell_m + s.cell_m / 2
            y_hi = s.y0 + (rows.max() + 1) * s.cell_m - s.cell_m / 2
            ends = [Waypoint(x, y_lo), Waypoint(x, y_hi)]
            points.extend(ends if up else ends[::-1])
            up = not up
        return points

    @staticmethod
    def _start_near(waypoints: list[Waypoint], pos: Point) -> list[Waypoint]:
        """Fly the route from whichever end is closer to the drone."""
        if not waypoints:
            return waypoints
        first = math.dist(pos, (waypoints[0].east, waypoints[0].north))
        last = math.dist(pos, (waypoints[-1].east, waypoints[-1].north))
        return waypoints if first <= last else waypoints[::-1]

    def next_goal(self, drone_id, pos, grid, other_goals) -> Point | None:
        route = self.routes.get(drone_id)
        i = self.index.get(drone_id, 0)
        if route is None or not route.waypoints:
            return None
        if i >= len(route.waypoints):
            # Finished the strip with targets still missing: fly it again
            # in reverse (what a real crew would do).
            route.waypoints.reverse()
            i = 0
        self.index[drone_id] = i + 1
        wp = route.waypoints[i]
        return (wp.east, wp.north)

    def remaining(self, drone_id: str) -> int:
        route = self.routes.get(drone_id)
        if route is None:
            return 0
        # index points past the waypoint currently being flown to
        return max(0, len(route.waypoints) - self.index[drone_id] + 1)

    # -------------------------------------------------------------- failures
    def drone_lost(self, drone_id: str, pos: Point, active: list[str]) -> str | None:
        """Hand the lost drone's unfinished lanes to a survivor (v0.1 logic).
        Returns the id of the drone that took over, or None."""
        route = self.routes.pop(drone_id, None)
        flying_to = max(0, self.index.pop(drone_id, 0) - 1)
        if route is None or not active:
            return None
        leftover = build_recovery_segment(drone_id, route, flying_to)
        if not leftover.waypoints:
            return None
        heir = choose_recovery_vehicle(active, {d: self.remaining(d) for d in active})
        self.routes[heir].waypoints.extend(leftover.waypoints)
        return heir


class ProbabilityPlanner:
    name = "probability"

    def __init__(self, sensor: SensorModel, speed_mps: float = 8.0, look_time_s: float = 4.0):
        self.sensor = sensor
        self.speed = speed_mps
        # Fixed cost added to every move so nearby cells don't look "free".
        self.look_time_s = look_time_s
        self._kernel = None

    def start(self, grid: ProbabilityGrid, drones: dict[str, Point]) -> None:
        cell = grid.spec.cell_m
        reach = int(self.sensor.max_range_m // cell)
        offsets = np.arange(-reach, reach + 1)
        dr, dc = np.meshgrid(offsets, offsets, indexing="ij")
        self._kernel = self.sensor.detection_probability(np.hypot(dr, dc) * cell)

    def expected_detections(self, q: np.ndarray) -> np.ndarray:
        """For every cell: expected targets found by one look from there.
        (2-D convolution of the belief map with the camera footprint.)"""
        k = self._kernel
        reach = k.shape[0] // 2
        padded = np.pad(q, reach)
        out = np.zeros_like(q)
        ny, nx = q.shape
        for i in range(k.shape[0]):
            for j in range(k.shape[1]):
                if k[i, j] > 0:
                    out += k[i, j] * padded[i:i + ny, j:j + nx]
        return out

    def next_goal(self, drone_id, pos, grid: ProbabilityGrid, other_goals) -> Point | None:
        # Pretend the other drones have already searched where they're heading,
        # so two drones don't chase the same hot spot.
        q = grid.q.copy()
        for goal in other_goals.values():
            rows, cols, pd = grid.detection_footprint(goal[0], goal[1], self.sensor)
            q[rows, cols] *= 1.0 - pd
        gain = self.expected_detections(q)
        travel_s = np.hypot(grid.cx - pos[0], grid.cy - pos[1]) / self.speed
        score = np.where(grid.mask, gain / (travel_s + self.look_time_s), -1.0)
        row, col = np.unravel_index(int(np.argmax(score)), score.shape)
        if score[row, col] <= 0:
            return None
        return (float(grid.cx[row, col]), float(grid.cy[row, col]))

    def drone_lost(self, drone_id: str, pos: Point, active: list[str]) -> str | None:
        return None   # nothing to hand over: the map still holds the unsearched area


def make_planner(kind: str, sensor: SensorModel, speed_mps: float = 8.0):
    if kind == "sweep":
        return SweepPlanner(sensor)
    if kind == "probability":
        return ProbabilityPlanner(sensor, speed_mps)
    raise ValueError(f"Unknown planner: {kind}")
