"""Unit tests for the v0.2 search engine: grid, Bayes update, sensor, planners, simulator."""

import math

import numpy as np
import pytest

from swarmsearch.geo import LocalFrame
from swarmsearch.headless import make_scenario, run_trial
from swarmsearch.planners import ProbabilityPlanner, SweepPlanner
from swarmsearch.probability_grid import ProbabilityGrid, points_in_polygon
from swarmsearch.sensor import SensorModel

SQUARE = [(0, 0), (200, 0), (200, 200), (0, 200)]


def test_geo_round_trip():
    frame = LocalFrame(18.52, 73.85)
    lat, lon = frame.to_geo(350.0, -120.0)
    east, north = frame.to_local(lat, lon)
    assert east == pytest.approx(350.0, abs=0.05)
    assert north == pytest.approx(-120.0, abs=0.05)


def test_point_in_polygon_handles_concave_shape():
    l_shape = [(0, 0), (100, 0), (100, 50), (50, 50), (50, 100), (0, 100)]
    xs = np.array([25.0, 75.0, 75.0])
    ys = np.array([75.0, 25.0, 75.0])
    assert points_in_polygon(xs, ys, l_shape).tolist() == [True, True, False]


def test_sensor_falls_with_distance_and_can_miss():
    s = SensorModel(p_max=0.8, sigma_m=15, max_range_m=45)
    assert s.detection_probability(0) == pytest.approx(0.8)   # even overhead, 20% miss
    assert s.detection_probability(15) < s.detection_probability(5)
    assert s.detection_probability(46) == 0.0


def test_prior_sums_to_expected_targets_and_peaks_at_last_seen():
    grid = ProbabilityGrid(SQUARE, cell_m=10)
    grid.set_prior(expected_targets=2, last_seen=(153, 54), sigma_m=30)
    assert grid.remaining_mass() == pytest.approx(2.0, rel=1e-6)
    peak = np.unravel_index(np.argmax(grid.q), grid.q.shape)
    assert grid.cx[peak] == pytest.approx(155) and grid.cy[peak] == pytest.approx(55)


def test_bayes_miss_update_matches_hand_calculation():
    sensor = SensorModel(p_max=0.8, sigma_m=15, max_range_m=45)
    grid = ProbabilityGrid(SQUARE, cell_m=10)
    grid.set_prior(1.0)
    row, col = grid.cell_of(105, 105)
    q0 = grid.q[row, col]
    x, y = grid.cx[row, col], grid.cy[row, col]           # look straight down at it
    grid.observe_miss(x, y, sensor)
    pd = 0.8
    assert grid.q[row, col] == pytest.approx(q0 * (1 - pd) / (1 - q0 * pd))
    # Out-of-range cells are untouched.
    assert grid.q[0, 0] == pytest.approx(q0)


def test_repeated_misses_only_lower_belief_and_never_go_negative():
    sensor = SensorModel()
    grid = ProbabilityGrid(SQUARE, cell_m=10)
    grid.set_prior(1.0, last_seen=(100, 100), sigma_m=40)
    before = grid.q.copy()
    for _ in range(20):
        grid.observe_miss(100, 100, sensor)
    assert (grid.q <= before + 1e-12).all()
    assert (grid.q >= 0).all()
    assert grid.coverage() > 0


def test_sweep_split_gives_each_drone_a_route_covering_the_area():
    sensor = SensorModel()
    grid = ProbabilityGrid([(0, 0), (600, 0), (600, 400), (0, 400)], cell_m=10)
    planner = SweepPlanner(sensor)
    planner.start(grid, {"a": (300, 0), "b": (300, 0), "c": (300, 0)})
    lanes_x = sorted({wp.east for r in planner.routes.values() for wp in r.waypoints})
    # Lanes are evenly spread and no gap exceeds the lane spacing.
    gaps = np.diff([0, *lanes_x, 600])
    assert max(gaps[1:-1]) <= sensor.sweep_lane_spacing_m() + 1e-6
    assert all(len(r.waypoints) > 0 for r in planner.routes.values())


def test_sweep_hands_over_unfinished_lanes_when_a_drone_is_lost():
    sensor = SensorModel()
    grid = ProbabilityGrid([(0, 0), (600, 0), (600, 400), (0, 400)], cell_m=10)
    planner = SweepPlanner(sensor)
    planner.start(grid, {"a": (0, 0), "b": (0, 0)})
    planner.next_goal("a", (0, 0), grid, {})
    planner.next_goal("b", (0, 0), grid, {})
    before = len(planner.routes["b"].waypoints)
    lost_len = len(planner.routes["a"].waypoints)
    heir = planner.drone_lost("a", (0, 0), ["b"])
    assert heir == "b"
    assert len(planner.routes["b"].waypoints) == before + lost_len   # whole route + nothing lost


def test_probability_planner_goes_to_the_hot_spot_and_spreads_drones():
    sensor = SensorModel()
    grid = ProbabilityGrid([(0, 0), (600, 0), (600, 400), (0, 400)], cell_m=10)
    grid.set_prior(2.0, last_seen=(450, 300), sigma_m=40)
    planner = ProbabilityPlanner(sensor)
    planner.start(grid, {})
    g1 = planner.next_goal("a", (300, 0), grid, {})
    assert math.dist(g1, (450, 300)) < 80
    g2 = planner.next_goal("b", (300, 0), grid, {"a": g1})
    assert math.dist(g1, g2) > 10          # second drone doesn't stack on the first


@pytest.mark.parametrize("planner", ["sweep", "probability"])
def test_headless_trial_finds_targets_even_after_a_drone_failure(planner):
    scenario = make_scenario(seed=3, failures=[(60.0, 0)])
    result = run_trial(scenario, planner, seed=3, max_time_s=1800)
    assert result.all_found
    assert all(t > 0 for t in result.find_times)
