# Results

These numbers come from a **headless simulator**, not from SITL. It uses the
same probability map, camera model and planners as the live system, but
replaces the flight controller with straight-line flight at 8 m/s. ArduPilot
SITL runs in real time, so 360 runs on it would take most of a day. Re-make the
table with `python -m swarmsearch.benchmark --seeds 60`.

Headless simulation, 60 seeds per row, 4 drones, 800 x 600 m area, 3 targets, time limit 1800 s.

| Situation | Planner | All 3 found | Median time to find all | 90th pct | Median time to first find |
|---|---|---|---|---|---|
| prior right | sweep | 100% | 378 s | 486 s | 58 s |
| prior right | probability | 100% | 104 s | 179 s | 43 s |
| prior wrong | sweep | 100% | 343 s | 493 s | 65 s |
| prior wrong | probability | 100% | 374 s | 552 s | 88 s |
| drone lost at 60 s | sweep | 100% | 551 s | 1053 s | 58 s |
| drone lost at 60 s | probability | 100% | 119 s | 325 s | 43 s |

- prior right: probability search was faster than the sweep in 95% of seeds.
- prior wrong: probability search was faster than the sweep in 43% of seeds.
- drone lost at 60 s: probability search was faster than the sweep in 93% of seeds.

What this says:

- When the last-seen hint is right, the probability planner finds all three
  targets about **3.6 times faster** than a sweep (median 104 s vs 378 s).
- When a drone is lost a minute in, the sweep slows to 551 s because one strip
  has to be handed over and flown again from far away. The probability planner
  barely notices (119 s).
- When the hint is **wrong**, the probability planner is about 9% slower than
  a sweep. It first spends time near the wrong spot. That is the honest cost of
  trusting the hint.

Live SITL runs on the 500 x 350 m demo area match the picture: in one run
with 4 drones and drone2 killed 14 s into the search, the probability
planner found all three targets 85 s into the search, and the headless
replay of that scenario gave a median of 70 s for the probability map
against 157 s for the sweep.
