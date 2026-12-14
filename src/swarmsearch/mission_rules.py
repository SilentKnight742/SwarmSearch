"""
Small, pure rules the mission node applies. Kept apart from the MQTT code
so each one has a unit test (tests/test_mission_rules.py).

    validate_request   refuse a mission that could never finish
    BatteryWatch       estimate each drone's drain rate and decide when it
                       must turn for home to land with a reserve
    plural             "1 hidden target", "3 hidden targets"
"""

from __future__ import annotations

from collections import deque

import numpy as np

from .geo import frame_for_polygon
from .probability_grid import points_in_polygon

MIN_AREA_M2 = 400.0        # 20 m x 20 m: anything smaller is under one grid cell
MAX_DRONES = 5
PLANNERS = ("probability", "sweep")

# A drone turns for home when, after flying back and landing, it would have
# less than this much battery left.
BATTERY_RESERVE_PCT = 20.0
LANDING_TIME_S = 40.0      # RTL climb + descent + touchdown, measured in SITL
DEFAULT_DRAIN_PCT_S = 0.3  # ~18 %/min, a bit above what ArduCopter SITL shows


def polygon_area_m2(poly) -> float:
    return abs(sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]))) / 2


def validate_request(req: dict) -> list[str]:
    """Problems that would make the mission impossible to finish.
    Empty list = fine. Polygon, targets and last_seen are [lat, lon]."""
    problems: list[str] = []
    poly_ll = req.get("polygon") or []
    targets_ll = req.get("targets") or []
    if len(poly_ll) < 3:
        return ["the search area needs at least 3 corners"]
    frame = frame_for_polygon([tuple(p) for p in poly_ll])
    poly = [frame.to_local(*p) for p in poly_ll]
    area = polygon_area_m2(poly)
    if area < MIN_AREA_M2:
        problems.append(f"the search area is only {area:.0f} m2; draw at least 20 m x 20 m")
    if not targets_ll:
        problems.append("hide at least one target")
    else:
        pts = np.array([frame.to_local(*t) for t in targets_ll], dtype=float)
        inside = points_in_polygon(pts[:, 0], pts[:, 1], poly)
        outside = [str(i + 1) for i, ok in enumerate(inside) if not ok]
        if outside:
            problems.append(
                f"target {', '.join(outside)} {'is' if len(outside) == 1 else 'are'} outside the "
                "search area, so the drones could never find "
                f"{'it' if len(outside) == 1 else 'them'}"
            )
    n = req.get("n_drones", 3)
    if not isinstance(n, int) or not 1 <= n <= MAX_DRONES:
        problems.append(f"drone count must be 1 to {MAX_DRONES}")
    if req.get("planner", "probability") not in PLANNERS:
        problems.append(f"unknown planner {req.get('planner')!r}")
    return problems


def plural(n: int, word: str) -> str:
    return f"{n} {word}" if n == 1 else f"{n} {word}s"


class BatteryWatch:
    """Per-drone battery drain estimate and the "time to go home" rule.

    The rule: turn for home when

        battery - drain_rate * (time to fly home + time to land) <= reserve

    so a drone far from home turns earlier than one circling overhead. The
    drain rate is measured from the drone's own telemetry over the last
    minute (falls back to a default until there is enough data).
    """

    def __init__(self, reserve_pct: float = BATTERY_RESERVE_PCT, window_s: float = 60.0):
        self.reserve_pct = reserve_pct
        self.window_s = window_s
        self.samples: dict[str, deque] = {}

    def add(self, drone: str, t: float, battery_pct: float) -> None:
        if battery_pct is None or battery_pct < 0:
            return
        q = self.samples.setdefault(drone, deque())
        q.append((t, float(battery_pct)))
        while q and t - q[0][0] > self.window_s:
            q.popleft()

    def drain_rate(self, drone: str) -> float:
        """% per second. Needs 20 s of data, otherwise the default."""
        q = self.samples.get(drone)
        if not q or q[-1][0] - q[0][0] < 20.0:
            return DEFAULT_DRAIN_PCT_S
        (t0, b0), (t1, b1) = q[0], q[-1]
        return max(0.05, (b0 - b1) / (t1 - t0))

    def should_return(self, drone: str, dist_home_m: float, speed_mps: float) -> bool:
        q = self.samples.get(drone)
        if not q:
            return False
        battery = q[-1][1]
        return needs_return(battery, self.drain_rate(drone), dist_home_m, speed_mps, self.reserve_pct)


def needs_return(battery_pct: float, drain_pct_s: float, dist_home_m: float,
                 speed_mps: float, reserve_pct: float = BATTERY_RESERVE_PCT) -> bool:
    if battery_pct is None or battery_pct < 0:
        return False          # no battery reading: can't judge
    time_home_s = dist_home_m / max(speed_mps, 0.1) + LANDING_TIME_S
    return battery_pct - drain_pct_s * time_home_s <= reserve_pct
