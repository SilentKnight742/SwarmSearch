"""
Simulated downward camera.

There is no real camera or object detector in this project. Instead each
drone gets a simple, honest sensor model:

    P(detect | target at horizontal distance r) = p_max * exp(-r^2 / (2 sigma^2))
                                                  (and 0 beyond max_range)

So a target right under the drone is seen with probability p_max per look,
a target far off to the side is usually missed, and even a perfect pass
can miss (p_max < 1). There are no false alarms in this model.

The same model is used twice:
  * by the simulated world, to roll the dice on whether a target is seen;
  * by the planner, to update its belief map after every look.
Using the same model in both is the "planner knows its sensor" assumption,
which is standard in search theory. The README says so.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SensorModel:
    p_max: float = 0.8        # detection chance directly below the drone, per look
    sigma_m: float = 15.0     # how fast detection chance falls with distance
    max_range_m: float = 45.0  # beyond this the camera sees nothing useful

    def detection_probability(self, distance_m):
        """Works on a float or a numpy array of distances."""
        d = np.asarray(distance_m, dtype=float)
        p = self.p_max * np.exp(-(d ** 2) / (2.0 * self.sigma_m ** 2))
        p = np.where(d <= self.max_range_m, p, 0.0)
        return float(p) if p.ndim == 0 else p

    def sweep_lane_spacing_m(self) -> float:
        """Lane spacing for the plain lawnmower baseline: two sigmas, so every
        point is within one sigma of some lane (about 0.6 * p_max per look,
        and several looks as the drone flies past)."""
        return 2.0 * self.sigma_m


def roll_detection(
    rng: np.random.Generator,
    sensor: SensorModel,
    drone_xy: tuple[float, float],
    target_xy: tuple[float, float],
) -> bool:
    """One look: did the camera spot this target?"""
    r = math.dist(drone_xy, target_xy)
    return bool(rng.random() < sensor.detection_probability(r))
