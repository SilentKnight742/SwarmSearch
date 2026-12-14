# SwarmSearch

**A drone swarm that searches for missing people, on real ArduPilot flight software, and keeps going when drones fail.**

You draw a search area on a satellite map, hide some targets, mark where the
person was last seen, and press Go. Three to five simulated ArduCopter drones
take off, split the work, and fly where the probability of finding someone is
highest. Kill a drone or cut its radio link mid-search and the rest re-plan.

![4 SITL drones search, drone2 is killed, the other three re-plan and find all 3 targets](docs/demo.gif)

*A screen recording of the ground station in a browser during a live run on 4 ArduCopter SITL drones: drone2 is killed 14 s into the search, the other three re-plan and find all 3 targets 85 s into the search, then the report compares both planners. Played at 4x, with boot and take-off sped up further. It was recorded on a cloud machine that can't reach the Esri imagery server, so there is no satellite photo behind the heat map; on a normal machine the map shows. To re-record: start the stack, then `python scripts/record_demo.py --out docs/demo.gif`.*

> **Status:** v0.2. Runs locally with one command. The v0.1 React/Three.js
> mission control is still in the repo and documented further down.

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

## Run it

Needs Docker with Compose v2. The first build compiles ArduPilot and takes
10 to 15 minutes; after that it starts in seconds.

```bash
docker compose up --build
```

Open http://localhost:8080, press **Demo scenario**, pick 3, 4 or 5 drones and
press **Go**. Drones boot and take off in about a minute. While they search,
use **Kill**, **Cut link 15 s** or **Lag 1.5 s** on any drone card.

Smoke test without the browser (power on, take off, fly 60 m, check arrival):

```bash
docker compose up -d mosquitto drone1 drone2
pip install paho-mqtt
python scripts/smoke_swarm.py --drones 2
```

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

## Results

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

Live SITL runs on the 500 x 350 m demo area match the picture: in the run in
the GIF, with 4 drones and drone2 killed 14 s into the search, the probability
planner found all three targets 85 s into the search, and the headless
replay of that scenario gave a median of 70 s for the probability map
against 157 s for the sweep.

## Tests and CI

```bash
pip install -e ".[dev]"
pytest -q
```

GitHub Actions runs the unit tests and a short benchmark on every push, plus a
2-drone SITL smoke test in Docker (`.github/workflows/ci.yml`). A second
workflow (`.github/workflows/demo.yml`) runs the full stack with 4 drones,
drives the real ground station in headless Chromium, kills a drone mid-search,
and attaches a screen-recorded GIF to the run (`scripts/record_demo.py`).

## Not in v0.2

- No real camera or computer vision; detection is a probability model.
- No wind or obstacles. The planner doesn't plan around battery; a drone just
  turns home when it has to. SITL's simulated battery drains about 15% a
  minute, so each SITL drone gets roughly 4 minutes of searching.
- No hosted live demo yet (planned for v0.3).
- No ROS 2 or C++ components yet.

---

# v0.1: React mission control

The original v0.1 interface (FastAPI backend, React + Three.js frontend,
direct MAVLink) still works and is documented below.

## Demo architecture

```mermaid
flowchart LR
    UI["React Mission Control<br/>Three.js / R3F"]
    API["FastAPI<br/>REST + WebSocket"]
    C["Swarm Coordinator"]
    V1["UAV-1"]
    V2["UAV-2"]
    V3["UAV-3"]
    A1["ArduPilot SITL<br/>SYSID 1"]
    A2["ArduPilot SITL<br/>SYSID 2"]
    A3["ArduPilot SITL<br/>SYSID 3"]

    UI <-->|REST / WebSocket| API
    API <--> C

    C --> V1
    C --> V2
    C --> V3

    V1 <-->|MAVLink| A1
    V2 <-->|MAVLink| A2
    V3 <-->|MAVLink| A3
```

SwarmSearch does not fake vehicle motion in the frontend. Aircraft position,
altitude, armed state and flight mode originate from live ArduPilot SITL
telemetry.

---

## What it currently does

### Cooperative search planning

A rectangular search region is divided between the available UAVs.

Each vehicle receives a lawnmower-style coverage route through its assigned
zone.

For every new mission, SwarmSearch reads the aircraft's actual current
position and evaluates multiple valid orientations of the same coverage path.
It selects the route entry closest to that vehicle, reducing unnecessary
transit before coverage begins.

The coverage area itself does not change — only traversal orientation does.

### Concurrent autonomous flight

Three ArduPilot Copter SITL vehicles are controlled concurrently through
MAVLink.

The default fleet uses:

| Vehicle | SITL TCP | Cruise altitude |
|---|---:|---:|
| UAV-1 | `5760` | 10 m |
| UAV-2 | `5770` | 12 m |
| UAV-3 | `5780` | 14 m |

Different cruise altitudes provide simple vertical deconfliction.

This is **not** intended to represent a complete real-world collision-avoidance
system.

### Telemetry-validated navigation

SwarmSearch uses real MAVLink telemetry rather than timers to determine
vehicle progress.

The coordinator monitors data including:

- global position
- relative altitude
- vehicle mode
- armed state
- home position
- EKF/navigation readiness
- command acknowledgements
- mission state

Each UAV has its own telemetry receiver so MAVLink messages are consumed
independently and safely.

### Fault-tolerant recovery

Failures can be injected while a mission is running.

When a UAV is withdrawn:

1. its current mission segment is interrupted;
2. the already completed portion is preserved;
3. its unfinished ordered coverage route is reconstructed;
4. a healthy survivor is selected;
5. the unfinished segment is added to that vehicle's work queue;
6. the remaining fleet continues the mission.

The recovery route includes a repositioning anchor so the receiving UAV can
join the interrupted path correctly rather than regenerating the entire search
zone.

### Phase-aware safe withdrawal

A SwarmSearch failure represents a **mission-level vehicle withdrawal**, not
instant physical destruction of an aircraft.

Depending on when the failure is injected:

- a vehicle that has not launched remains on the ground;
- a vehicle in the arming phase is explicitly disarmed;
- an airborne vehicle is commanded to land safely;
- telemetry continues while a failed airborne vehicle descends.

This allows the coordinator's failure-recovery behaviour to be tested without
pretending that SITL is modelling destroyed motors, a dead flight controller or
a completely lost radio link.

### Mission control UI

The React / Three.js frontend visualizes:

- live UAV position and altitude;
- representative quadrotor models;
- assigned coverage routes;
- transit from current position to route entry;
- mission and vehicle states;
- recovery count;
- failed vehicles;
- real-time event timeline;
- operator-triggered failure injection.

The UI communicates with FastAPI through REST and WebSockets.

---

# Quick start

## Supported environment

The current development target is Linux.

You need:

- Git
- Python **3.11+**
- Node.js **20+**
- npm
- a Debian/Ubuntu-family system if the bootstrap script needs to install
  ArduPilot automatically

ArduPilot's own Linux documentation provides an automated prerequisite
installer for Debian-based systems.

---

## One-command local setup and run

Clone the repository and run:

```bash
git clone https://github.com/SilentKnight742/SwarmSearch.git
cd SwarmSearch
bash scripts/dev.sh
```

Or as a single shell command:

```bash
git clone https://github.com/SilentKnight742/SwarmSearch.git && cd SwarmSearch && bash scripts/dev.sh
```

The launcher will:

1. locate an existing ArduPilot installation at
   `~/tools/ardupilot`;
2. clone ArduPilot if it is not installed;
3. run ArduPilot's prerequisite installer when it performs a fresh clone;
4. create the SwarmSearch Python virtual environment;
5. install the Python package and test dependencies;
6. install the frontend dependencies;
7. start three ArduPilot Copter SITL instances;
8. wait for all three MAVLink TCP endpoints;
9. start the FastAPI backend;
10. start the Vite frontend.

The first run can take several minutes because ArduPilot may need to install
system dependencies and build SITL.

The script may request `sudo` access during a first-time ArduPilot setup.

When ready:

```text
Mission Control
http://127.0.0.1:5173

Backend
http://127.0.0.1:8000
```

Press **Ctrl+C** in the launcher terminal to stop the local demo.

---

## Existing ArduPilot installations

SwarmSearch defaults to:

```text
~/tools/ardupilot
```

To use another checkout:

```bash
ARDUPILOT_DIR=/path/to/ardupilot bash scripts/dev.sh
```

If the ArduPilot checkout contains its own `.venv`, SwarmSearch will use it.

Otherwise it falls back to the system Python environment configured by the
standard ArduPilot prerequisite installer.

---

# Using Mission Control

Open:

```text
http://127.0.0.1:5173
```

The top bar initially shows:

```text
SIMULATOR AVAILABLE
```

Select **Launch** to obtain control of the simulator.

You can then configure:

- search width;
- search height;
- lane spacing.

Select **Start Mission**.

SwarmSearch will:

```text
connect fleet
    ↓
validate navigation state
    ↓
establish mission origin
    ↓
capture actual UAV positions
    ↓
partition search region
    ↓
select nearest valid route entries
    ↓
arm fleet
    ↓
take off at deconflicted altitudes
    ↓
execute cooperative coverage
    ↓
recover unfinished work after failures
    ↓
land surviving aircraft
```

During an active mission, use **Inject Failure** on a fleet entry to test the
recovery system.

---

# Simulator session queue

SwarmSearch includes a session manager intended for a future public hosted
demo.

The backend supports:

```text
AVAILABLE
    ↓
ACTIVE CONTROLLER

IN USE
    ↓
FIFO QUEUE
    ↓
YOUR TURN
    ↓
ACTIVE CONTROLLER
```

The queue currently provides:

- one active simulator controller;
- FIFO ordering;
- up to 10 waiting users;
- session heartbeats;
- stale queue cleanup;
- grant acknowledgement;
- idle lease expiry;
- hard session expiry;
- server-side authorization of mission actions.

Mission control authorization is enforced by the backend rather than only by
the frontend.

Locally, the first browser simply receives control immediately.

---

# Running components manually

The one-command launcher is recommended, but each layer can also be run
independently.

## 1. ArduPilot SITL

```bash
bash scripts/start_sitl.sh
```

This launches three Copter instances with unique MAVLink system IDs and offset
starting locations.

## 2. Backend

From the repository root:

```bash
source .venv/bin/activate
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```

## 3. Frontend

```bash
cd frontend
npm run dev
```

Open:

```text
http://127.0.0.1:5173
```

The Vite development server proxies `/api` and `/ws` to the FastAPI backend.

---

# Tests

Run the unit test suite with:

```bash
source .venv/bin/activate
python -m pytest -v
```

The test suite covers the coordination primitives including:

- coverage generation;
- position-aware coverage orientation;
- recovery-route construction;
- failure behaviour;
- session/queue behaviour.

Additional SITL integration scripts are available under `scripts/`.

Examples include:

```bash
python scripts/smoke_fleet.py
python scripts/run_recovery_mission.py
python scripts/test_takeoff_failure.py
python scripts/test_arming_failure.py
python scripts/test_landing_failure.py
```

These require the SITL fleet to be running.

---

# Project structure

```text
SwarmSearch/
│
├── backend/
│   ├── event_broker.py
│   ├── main.py
│   ├── runtime.py
│   └── session_manager.py
│
├── frontend/
│   ├── src/
│   │   ├── components/
│   │   │   └── MissionScene.jsx
│   │   ├── api.js
│   │   ├── App.jsx
│   │   └── useMissionControl.js
│   └── package.json
│
├── scripts/
│   ├── dev.sh
│   ├── start_sitl.sh
│   ├── smoke_fleet.py
│   ├── run_recovery_mission.py
│   └── test_*_failure.py
│
├── src/
│   └── swarmsearch/
│       ├── config.py
│       ├── coordinator.py
│       ├── coverage.py
│       ├── events.py
│       ├── geometry.py
│       ├── models.py
│       ├── recovery.py
│       ├── state_machine.py
│       └── vehicle.py
│
├── tests/
├── pyproject.toml
└── README.md
```

---

# Core architecture

## `Vehicle`

Owns communication with one ArduPilot vehicle.

Responsibilities include:

- MAVLink connection lifecycle;
- telemetry reception;
- mode changes;
- arming/disarming;
- takeoff;
- waypoint navigation;
- landing;
- phase-aware failure handling.

Each vehicle has a dedicated telemetry receiver thread and cached vehicle
state.

## `SwarmCoordinator`

Owns mission-level coordination.

It is responsible for:

- fleet initialization;
- mission-origin selection;
- search planning;
- task queues;
- concurrent vehicle workers;
- mission state;
- failure recovery;
- reassignment of unfinished routes;
- completion and landing.

## Coverage planner

The planner:

1. partitions the search rectangle;
2. creates a lawnmower route per zone;
3. generates equivalent route orientations;
4. compares each entry point with the vehicle's actual current position;
5. chooses the closest valid orientation.

This makes consecutive missions position-aware without moving or deforming the
assigned search region.

## Recovery planner

When work is interrupted, the recovery system preserves the unfinished ordered
route and assigns it to a healthy aircraft.

Survivor selection currently uses a simple load estimate based on queued and
active route segments.

It is deliberately understandable and deterministic rather than pretending to
be a globally optimal swarm scheduler.

## Event broker

Mission and vehicle events are reduced into a backend state snapshot and
broadcast over WebSockets.

High-frequency telemetry updates drive the live visualization while significant
mission events populate the operator timeline.

---

# API overview

Primary endpoints:

```text
GET  /api/health
GET  /api/state

GET  /api/session
POST /api/session/request
POST /api/session/heartbeat
POST /api/session/ack
POST /api/session/release

POST /api/mission/start
POST /api/mission/failure/{vehicle_name}

WS   /ws
```

Mission-control requests require ownership of the active simulator session.

---

# Technology

### Autonomy / simulation

- ArduPilot SITL
- MAVLink
- pymavlink

### Backend

- Python
- FastAPI
- WebSockets
- concurrent vehicle workers
- threaded MAVLink telemetry receivers

### Frontend

- React
- Vite
- Three.js
- React Three Fiber
- Drei

### Testing

- pytest
- ArduPilot SITL integration scenarios

---

# Current scope and limitations

SwarmSearch v0.1 is a simulation and coordination project.

It currently does **not** claim to provide:

- full obstacle avoidance;
- full multi-agent collision avoidance;
- RF/network simulation;
- physical sensor modelling;
- catastrophic hardware-failure simulation;
- real UAV hardware integration;
- globally optimal task allocation.

The current altitude separation is basic vertical deconfliction, not a complete
collision-avoidance system.

Injected failures represent coordinator-level vehicle withdrawal with safe
aircraft handling.

These boundaries are intentional so the behaviour demonstrated by the project
matches what the system actually implements.

---

# Development direction

The current release is the foundation for further work in cooperative
multi-UAV autonomy.

Potential extensions include:

- richer dynamic task allocation;
- recovery-cost-aware reassignment;
- decentralized coordination experiments;
- obstacle and no-fly-zone handling;
- stronger inter-UAV separation logic;
- richer search scenarios;
- hardware-in-the-loop simulation;
- real vehicle adapters;
- public hosted simulation sessions.

The core coordination and simulation architecture is being kept modular so
these capabilities can be added without replacing the existing mission engine.

---

# License

SwarmSearch is released under the MIT License.

See [`LICENSE`](LICENSE).