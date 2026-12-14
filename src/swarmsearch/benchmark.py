"""
Benchmark: probability-map search vs plain lawnmower sweep.

Runs the headless simulator (headless.py) over many random seeds for three
situations and prints a markdown table, so the README numbers can be
re-made with one command:

    python -m swarmsearch.benchmark --seeds 60

Situations
    prior right    targets really are near the "last seen" point
    prior wrong    targets are uniform; the last-seen hint is useless
    drone lost     prior right, and one drone is lost 60 s into the search

Both planners get exactly the same scenario (area, targets, launch point,
failure time) for each seed, so the comparison is paired.
A run that does not find every target within the time limit counts as the
time limit in the medians (it is "censored"), which only makes the slower
planner look better, never worse.
"""

from __future__ import annotations

import argparse
import json
import statistics
from pathlib import Path

from .headless import make_scenario, run_trial

SITUATIONS = {
    "prior right": dict(targets_follow_prior=True),
    "prior wrong": dict(targets_follow_prior=False),
    "drone lost at 60 s": dict(targets_follow_prior=True, failures=[(60.0, 1)]),
}
PLANNERS = ("sweep", "probability")


def _pct(values: list[float], q: float) -> float:
    """Simple percentile (nearest rank) without needing numpy here."""
    s = sorted(values)
    k = max(0, min(len(s) - 1, round(q * (len(s) - 1))))
    return s[k]


def run(seeds: int, max_time_s: float = 1800.0, n_drones: int = 4) -> dict:
    out: dict = {"seeds": seeds, "max_time_s": max_time_s, "n_drones": n_drones, "situations": {}}
    for name, kwargs in SITUATIONS.items():
        rows = {}
        for planner in PLANNERS:
            all_times, first_times, found_share, wins = [], [], [], 0
            for seed in range(seeds):
                sc = make_scenario(seed, n_drones=n_drones, **kwargs)
                r = run_trial(sc, planner, seed=seed, max_time_s=max_time_s)
                found = [t for t in r.find_times if t is not None]
                found_share.append(len(found) / len(r.find_times))
                all_times.append(max(found) if r.all_found else max_time_s)
                first_times.append(min(found) if found else max_time_s)
            rows[planner] = {
                "all_found_pct": 100.0 * sum(1 for f in found_share if f == 1.0) / seeds,
                "targets_found_pct": 100.0 * statistics.mean(found_share),
                "median_all_found_s": statistics.median(all_times),
                "p90_all_found_s": _pct(all_times, 0.9),
                "median_first_found_s": statistics.median(first_times),
                "_all_times": all_times,
            }
        # paired comparison: in how many seeds was probability faster?
        a, b = rows["sweep"]["_all_times"], rows["probability"]["_all_times"]
        rows["probability"]["faster_in_pct_of_seeds"] = 100.0 * sum(1 for x, y in zip(a, b) if y < x) / seeds
        for r in rows.values():
            r.pop("_all_times")
        out["situations"][name] = rows
    return out


def to_markdown(res: dict) -> str:
    lines = [
        f"Headless simulation, {res['seeds']} seeds per row, {res['n_drones']} drones, "
        f"800 x 600 m area, 3 targets, time limit {res['max_time_s']:.0f} s.",
        "",
        "| Situation | Planner | All 3 found | Median time to find all | 90th pct | Median time to first find |",
        "|---|---|---|---|---|---|",
    ]
    for name, rows in res["situations"].items():
        for planner in PLANNERS:
            r = rows[planner]
            lines.append(
                f"| {name} | {planner} | {r['all_found_pct']:.0f}% | {r['median_all_found_s']:.0f} s "
                f"| {r['p90_all_found_s']:.0f} s | {r['median_first_found_s']:.0f} s |"
            )
    lines.append("")
    for name, rows in res["situations"].items():
        lines.append(f"- {name}: probability search was faster than the sweep in "
                     f"{rows['probability']['faster_in_pct_of_seeds']:.0f}% of seeds.")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=60)
    ap.add_argument("--drones", type=int, default=4)
    ap.add_argument("--max-time", type=float, default=1800.0)
    ap.add_argument("--out", type=Path, default=None, help="folder for benchmark.json and benchmark.md")
    a = ap.parse_args()
    res = run(a.seeds, a.max_time, a.drones)
    md = to_markdown(res)
    print(md)
    if a.out:
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "benchmark.json").write_text(json.dumps(res, indent=2))
        (a.out / "benchmark.md").write_text(md + "\n")


if __name__ == "__main__":
    main()
