# SwarmSearch

**A drone swarm that searches for targets**

![4 SITL drones search, drone2 is killed, the other three re-plan and find all 3 targets](docs/demo.gif)

*Recorded live on 4 ArduCopter SITL drones over Esri satellite imagery, played at 4x. drone2 is killed mid-search; the other three re-plan and find all 3 targets.*

## How it works

```mermaid
flowchart LR
  gs[Ground station] -- MQTT over WebSocket --> mq[Mosquitto]
  mn[Mission node] <-- MQTT --> mq
  mq <-- MQTT --> c[Companion, one per drone]
  c -- MAVLink --> sitl[ArduPilot SITL]
```

You draw a search area on a satellite map, place targets and a last-seen point,
and press Go. The mission node keeps a probability map of where the targets could
be. Each drone flies to where it expects the most detections per second of
flight, and every look that finds nothing lowers that part of the map.

If a drone goes silent, loses its link or runs low on battery, it drops out of
the plan and the others re-plan with the drones that are left. Every drone runs
real ArduPilot flight software and only talks to the rest of the system through
its companion.

## Status

v0.2. Runs locally with one command.

## Run it

Needs Docker with Compose v2. The first build compiles ArduPilot and takes 10 to 15 minutes.

```bash
docker compose up --build   # ground station on http://localhost:8080
```

Press **Demo scenario**, then **Go**.

How the search works: [docs/how-it-works.md](docs/how-it-works.md).
Results and benchmark: [docs/results.md](docs/results.md).
Tests and CI: [docs/tests.md](docs/tests.md).
The earlier React mission control: [docs/v0.1.md](docs/v0.1.md).
