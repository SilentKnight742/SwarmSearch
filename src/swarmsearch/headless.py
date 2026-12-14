"""
Headless simulator used for the README numbers.

ArduPilot SITL runs in real time, so one 5-drone search takes minutes and
50+ runs would take hours. This simulator uses the *same* belief map,
sensor model and planners as the live system, but replaces the flight
controller with simple kinematics: each drone flies straight at its goal at
a constant speed, one step per second. Take-off, turns and wind are
ignored, which is the same simplification for both planners.

One trial:
    1. Build the search area and the hidden targets for a random seed.
    2. Every second, every live drone takes one camera look (sensor.py):
       each target is spotted or missed by a dice roll, and the belief map
       is updated (spotted -> mark found, nothing -> Bayes update).
    3. Drones that reached their goal ask the planner for the next one.
    4. Optional failures remove a drone mid-search; the planner re-plans.
    5. Stop when every target is found or time runs out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .planners import make_planner
from .probability_grid import ProbabilityGrid
from .sensor import SensorModel, roll_detection

Point = tuple[float, float]


@dataclass
class Scenario:
    polygon: list[Point]
    launch: Point
    last_seen: Point
    prior_sigma_m: float
    targets: list[Point]
    n_drones: int = 4
    speed_mps: float = 8.0
    cell_m: float = 10.0
    sensor: SensorModel = field(default_factory=SensorModel)
    failures: list[tuple[float, int]] = field(default_factory=list)  # (time s, drone index)


@dataclass
class TrialResult:
    planner: str
    seed: int
    find_times: list[float | None]      # per target, None = never found
    end_time: float
    coverage: float                     # share of area searched to POD >= 0.8
    handovers: int = 0

    @property
    def all_found(self) -> bool:
        return all(t is not None for t in self.find_times)


def make_scenario(
    seed: int,
    width_m: float = 800.0,
    height_m: float = 600.0,
    n_targets: int = 3,
    n_drones: int = 4,
    prior_sigma_m: float = 100.0,
    targets_follow_prior: bool = True,
    failures: list[tuple[float, int]] | None = None,
) -> Scenario:
    """Random search problem for one seed.

    targets_follow_prior=True: targets really are scattered around the
    last-seen point with the stated spread (the prior is right).
    targets_follow_prior=False: targets are uniform over the area, so the
    last-seen hint is useless (the prior is wrong). Both are reported.
    """
    rng = np.random.default_rng(seed)
    polygon = [(0.0, 0.0), (width_m, 0.0), (width_m, height_m), (0.0, height_m)]
    margin = 0.15
    last_seen = (
        float(rng.uniform(margin, 1 - margin) * width_m),
        float(rng.uniform(margin, 1 - margin) * height_m),
    )
    targets = []
    while len(targets) < n_targets:
        if targets_follow_prior:
            x, y = rng.normal(last_seen, prior_sigma_m)
        else:
            x, y = rng.uniform(0, width_m), rng.uniform(0, height_m)
        if 0 <= x <= width_m and 0 <= y <= height_m:
            targets.append((float(x), float(y)))
    return Scenario(
        polygon=polygon,
        launch=(width_m / 2, 0.0),      # take off from the middle of the south edge
        last_seen=last_seen,
        prior_sigma_m=prior_sigma_m,
        targets=targets,
        n_drones=n_drones,
        failures=list(failures or []),
    )


def run_trial(
    scenario: Scenario,
    planner_kind: str,
    seed: int,
    max_time_s: float = 1800.0,
    dt: float = 1.0,
    arrival_m: float = 5.0,
    record=None,
    stop_when_searched: float | None = None,
) -> TrialResult:
    """Run one search. `record(t, positions, grid, found)` is an optional
    callback for plotting/animation. `stop_when_searched=0.95` also ends the
    search once the whole area is searched to that probability of detection
    (the live mission's stopping rule); the README benchmark leaves it off."""
    rng = np.random.default_rng(seed + 10_000)   # sensor dice, separate from scenario
    sensor = scenario.sensor
    grid = ProbabilityGrid(scenario.polygon, scenario.cell_m)
    grid.set_prior(len(scenario.targets), scenario.last_seen, scenario.prior_sigma_m)

    ids = [f"UAV-{i + 1}" for i in range(scenario.n_drones)]
    pos: dict[str, Point] = {d: scenario.launch for d in ids}
    goal: dict[str, Point | None] = {d: None for d in ids}
    alive = set(ids)

    planner = make_planner(planner_kind, sensor, scenario.speed_mps)
    planner.start(grid, dict(pos))

    find_times: list[float | None] = [None] * len(scenario.targets)
    failures = sorted(scenario.failures)
    handovers = 0
    t = 0.0
    while t < max_time_s and any(ft is None for ft in find_times) and alive:
        # 1. scheduled failures
        while failures and failures[0][0] <= t:
            _, idx = failures.pop(0)
            lost = ids[idx]
            if lost in alive:
                alive.discard(lost)
                goal[lost] = None
                if planner.drone_lost(lost, pos[lost], sorted(alive)):
                    handovers += 1

        for d in sorted(alive):
            # 2. re-plan drones that arrived or are idle
            if goal[d] is None or math.dist(pos[d], goal[d]) <= arrival_m:
                others = {o: g for o, g in goal.items() if o != d and o in alive and g}
                goal[d] = planner.next_goal(d, pos[d], grid, others)
            # 3. fly one step
            if goal[d] is not None:
                gx, gy = goal[d]
                x, y = pos[d]
                dist = math.hypot(gx - x, gy - y)
                step = min(dist, scenario.speed_mps * dt)
                if dist > 0:
                    pos[d] = (x + (gx - x) / dist * step, y + (gy - y) / dist * step)

        t += dt
        # 4. every live drone takes one look
        for d in sorted(alive):
            # "Nothing new here" is information for every cell in view...
            grid.observe_miss(pos[d][0], pos[d][1], sensor)
            # ...and any target actually spotted is marked found.
            for k, target in enumerate(scenario.targets):
                if find_times[k] is None and roll_detection(rng, sensor, pos[d], target):
                    find_times[k] = t
                    grid.mark_found(*target)
        if record is not None:
            record(t, dict(pos), grid, list(find_times), set(alive))
        if stop_when_searched is not None and grid.fully_searched(stop_when_searched):
            break

    return TrialResult(
        planner=planner_kind,
        seed=seed,
        find_times=find_times,
        end_time=t,
        coverage=grid.coverage(),
        handovers=handovers,
    )
