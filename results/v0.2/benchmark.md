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
