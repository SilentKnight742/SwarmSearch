# How SwarmSearch works

## Architecture

```
Web ground station ──MQTT/WebSocket──▶ Mosquitto ◀──MQTT──▶ companion (per drone) ──MAVLink──▶ ArduCopter SITL
   (Leaflet map)                           ▲                  (Python, in the drone container)       (one per drone)
                                           └──MQTT── mission node (belief map, planners, simulated camera, report)
```

- **Drone container** (`docker/drone/`): ArduCopter 4.6.3 SITL built from source,
  plus a small companion computer process (`src/swarmsearch/companion.py`) that
  bridges MAVLink to MQTT. The companion also runs the on-board safety rule:
  if it hears nothing from the ground for 5 s, the drone returns to launch.
- **Mission node** (`src/swarmsearch/mission_node.py`): owns the probability
  map, picks each drone's next waypoint, and simulates the camera (see below).
- **Ground station** (`groundstation/`): static HTML + JS. It only speaks MQTT,
  never MAVLink, the same way a real ground station talks to a fleet through a broker.

## How the search works

- **Probability map.** The area is a grid. Each cell holds the probability that
  a target is there. The starting guess is a Gaussian around the last-seen point
  plus a 15% uniform floor, so the drones still cover the rest of the area if the
  hint is wrong (`probability_grid.py`).
- **Camera model.** Detection chance falls with distance: 80% straight below,
  dropping as a Gaussian with 15 m spread, zero past 45 m. Misses happen
  (`sensor.py`). Every look that finds nothing lowers the cells it covered with
  a Bayes update, so the map fills in as the drones fly.
- **Planner.** Each drone picks the cell with the best expected detections per
  second of flight, counting cells other drones are already heading to as
  covered so they spread out (`planners.py`). The baseline is a plain lawnmower
  sweep that splits the area into equal strips.
- **Failures.** A drone that goes silent for 5 s, or switches to its return-home
  failsafe, is taken out of the plan. So is a drone whose battery would drop
  below a 20% reserve on the way home: the mission node measures each drone's
  drain rate and sends it home in time to land (`mission_rules.py`), and
  ArduPilot's own battery failsafe is set as a backup (return at 15%, land at 5%). The probability planner simply re-plans
  with the drones left; the sweep hands the dead drone's unfinished strip to the
  nearest survivor (the v0.1 handover code).
- **Ending.** The search ends when every target is found, when no drones are
  left searching, when the operator presses Stop, or when the whole area has
  been searched to a 95% detection chance (so a target that can't be found
  doesn't keep the drones flying forever). Then every drone returns to launch
  and lands, and Go unlocks once they are down. Go refuses a mission that
  could never finish: a target outside the area, an area under 20 m x 20 m,
  or drones still in the air.
- **Report.** As soon as the search ends the ground station shows when each target was found,
  how much of the area was searched, which drones were lost, and the same
  scenario replayed 30 times in the headless simulator with both planners
  (a progress bar shows while that runs). The search clock stops when the
  search ends.
- **Reloading the page** keeps the mission: the area, targets, last-seen
  point, swarm settings, log, heat map and report come back. **Clear** wipes
  the map, the panel and the saved mission once nothing is flying.

The camera is simulated in the mission node, not in the drone. Targets are
dots on the map, not objects in a 3D scene.

## Not in v0.2

- No real camera or computer vision; detection is a probability model.
- No wind or obstacles. The planner doesn't plan around battery; a drone just
  turns home when it has to. SITL's simulated battery drains about 15% a
  minute, so each SITL drone gets roughly 4 minutes of searching.
- No hosted live demo yet (planned for v0.3).
- No ROS 2 or C++ components yet.
