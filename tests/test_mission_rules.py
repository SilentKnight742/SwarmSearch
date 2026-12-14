"""Rules behind the v0.2 QA fixes: refusing impossible missions, ending a
search that can't succeed, and sending drones home before the battery runs out."""

from dataclasses import replace

from swarmsearch.headless import make_scenario, run_trial
from swarmsearch.mission_rules import (
    BatteryWatch,
    DEFAULT_DRAIN_PCT_S,
    needs_return,
    plural,
    validate_request,
)
from swarmsearch.probability_grid import ProbabilityGrid

LAT, LON = 18.5204, 73.8567
M = 1 / 111320  # degrees of latitude per metre (close enough for longitude tests too)


def square(side_m):
    h = side_m / 2 * M
    return [[LAT - h, LON - h], [LAT - h, LON + h], [LAT + h, LON + h], [LAT + h, LON - h]]


def req(**kw):
    base = {"polygon": square(400), "targets": [[LAT, LON]], "n_drones": 4, "planner": "probability"}
    base.update(kw)
    return base


def test_valid_request_passes():
    assert validate_request(req()) == []


def test_target_outside_area_is_refused():
    # QA bug 1: a target outside the area was accepted and the search never ended.
    problems = validate_request(req(targets=[[LAT, LON], [LAT + 1000 * M, LON]]))
    assert len(problems) == 1
    assert "target 2 is outside" in problems[0]


def test_tiny_area_and_bad_inputs_are_refused():
    assert any("20 m x 20 m" in p for p in validate_request(req(polygon=square(10), targets=[[LAT, LON]])))
    assert validate_request(req(polygon=square(400)[:2])) == ["the search area needs at least 3 corners"]
    assert any("hide at least one target" in p for p in validate_request(req(targets=[])))
    assert any("drone count" in p for p in validate_request(req(n_drones=7)))
    assert any("unknown planner" in p for p in validate_request(req(planner="random")))


def test_plural():
    assert plural(1, "hidden target") == "1 hidden target"
    assert plural(3, "hidden target") == "3 hidden targets"
    assert plural(0, "handover") == "0 handovers"


def test_needs_return_depends_on_distance_home():
    # 40 % left, 0.3 %/s drain: close to home it can keep searching,
    # 800 m out at 8 m/s it must turn now to land with 20 % left.
    assert not needs_return(40, 0.3, 50, 8)
    assert needs_return(40, 0.3, 800, 8)
    assert needs_return(19, 0.3, 0, 8)          # already under the reserve
    assert not needs_return(-1, 0.3, 800, 8)    # no battery reading: don't guess


def test_battery_watch_measures_drain():
    w = BatteryWatch()
    assert not w.should_return("drone1", 500, 8)       # no data yet
    w.add("drone1", 0.0, 100)
    assert w.drain_rate("drone1") == DEFAULT_DRAIN_PCT_S  # too little data
    for t in range(1, 61):
        w.add("drone1", float(t), 100 - 0.5 * t)       # 0.5 %/s
    assert abs(w.drain_rate("drone1") - 0.5) < 1e-9
    # 70 % left, 0.5 %/s, home 800 m away at 8 m/s: 140 s * 0.5 = 70 % needed.
    assert w.should_return("drone1", 800, 8)
    # Overhead it only needs the 40 s landing: 70 - 20 = 50 > 20 reserve, keep searching.
    assert not w.should_return("drone1", 0, 8)


def test_fully_searched():
    poly = [(0, 0), (100, 0), (100, 100), (0, 100)]
    g = ProbabilityGrid(poly, 10)
    g.set_prior(1, (50, 50), 30)
    assert not g.fully_searched(0.95)
    g.miss[g.mask] = 0.04          # every cell searched to 96 %
    assert g.fully_searched(0.95)


def test_unfindable_target_search_ends_when_area_searched():
    # The live mission's stopping rule: with a target that can't be detected,
    # the search stops once the whole area is searched to 95 %, not at the time limit.
    sc = make_scenario(seed=3, width_m=300, height_m=200)
    sc = replace(sc, n_drones=4, targets=[(10_000.0, 10_000.0)])  # nowhere near the area
    r = run_trial(sc, "probability", seed=3, max_time_s=3600, stop_when_searched=0.95)
    assert r.find_times == [None]
    assert r.end_time < 3600
