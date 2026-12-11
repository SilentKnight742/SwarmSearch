"""
Mission node: the brain on the ground. Speaks only MQTT.

It receives a mission from the browser ground station (search polygon,
hidden targets, optional last-seen point, number of drones, planner),
then:
  1. powers on N drones at the edge of the area and takes them off;
  2. once a second: reads every drone's telemetry, runs the simulated
     camera (sensor.py) for each drone, updates the belief map, and sends
     drones that reached their goal a new one from the planner;
  3. watches drone health: no telemetry for LOST_AFTER_S, or a drone that
     went into RTL on its own (link-loss failsafe), is taken out of the
     search and the planner re-plans around it;
  4. ends when every target is found (or time runs out), sends everyone
     home, and publishes a report, including a headless comparison against
     the other planner on the exact same area, targets and failures.

The targets are virtual, so the "camera" lives here rather than on the
drones: it needs to know where the hidden targets are. On real hardware
the detection would run on each companion and only "found X at lat/lon"
would come back over MQTT.

Run:  MQTT_HOST=localhost python -m swarmsearch.mission_node
"""

from __future__ import annotations

import json
import logging
import math
import os
import statistics
import threading
import time

import numpy as np
import paho.mqtt.client as mqtt

from . import topics
from .geo import LocalFrame, frame_for_polygon
from .headless import Scenario, run_trial
from .planners import make_planner
from .probability_grid import ProbabilityGrid
from .sensor import SensorModel

log = logging.getLogger("mission")

LOST_AFTER_S = 4.0        # no telemetry for this long = drone lost
ARRIVAL_M = 8.0           # close enough to a goal to ask for the next one
BOOT_TIMEOUT_S = 150.0
MAX_SEARCH_S = float(os.environ.get("MAX_SEARCH_S", "900"))
CRUISE_SPEED = 8.0        # matches WPNAV_SPEED in docker/drone/sitl.parm


class MissionNode:
    def __init__(self, host: str, port: int = 1883):
        self.telemetry: dict[str, tuple[float, dict]] = {}
        self.status: dict[str, dict] = {}
        self.lock = threading.Lock()
        self.mission: Mission | None = None

        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="mission-node")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect_async(host, port, keepalive=10)

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        log.info("mission node connected to broker")
        client.subscribe([
            (topics.DRONE_WILDCARD_TELEMETRY, 0), (topics.DRONE_WILDCARD_STATUS, 1),
            (topics.DRONE_WILDCARD_EVENT, 1),
            (topics.MISSION_START, 1), (topics.MISSION_STOP, 1),
        ])

    def _on_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload or b"{}")
        except json.JSONDecodeError:
            return
        if msg.topic.endswith("/telemetry"):
            with self.lock:
                self.telemetry[data["id"]] = (time.time(), data)
        elif msg.topic.endswith("/status"):
            with self.lock:
                self.status[msg.topic.split("/")[2]] = data
        elif msg.topic.endswith("/event"):
            if self.mission:
                self.mission.drone_event(data)
        elif msg.topic == topics.MISSION_START:
            self.start(data)
        elif msg.topic == topics.MISSION_STOP and self.mission:
            self.mission.stop_requested = True

    def start(self, request: dict):
        if self.mission and self.mission.running:
            self.mission.stop_requested = True
            self.mission.thread.join(timeout=30)
        self.mission = Mission(self, request)
        self.mission.thread.start()

    def publish(self, topic: str, payload: dict, retain: bool = False):
        self.client.publish(topic, json.dumps(payload), qos=0, retain=retain)

    def run(self):
        self.client.loop_start()
        while True:      # ground link heartbeat that every companion watches
            self.publish(topics.GS_HEARTBEAT, {"t": time.time()})
            time.sleep(1.0)


class Mission:
    def __init__(self, node: MissionNode, req: dict):
        self.node = node
        self.req = req
        self.running = True
        self.stop_requested = False
        self.thread = threading.Thread(target=self._run_safely, daemon=True)
        self.log_lines: list[str] = []

        poly_ll = [tuple(p) for p in req["polygon"]]
        self.frame: LocalFrame = frame_for_polygon(poly_ll)
        self.polygon = [self.frame.to_local(*p) for p in poly_ll]
        self.targets = [self.frame.to_local(*t) for t in req.get("targets", [])]
        self.target_ll = [tuple(t) for t in req.get("targets", [])]
        ls = req.get("last_seen")
        self.last_seen = self.frame.to_local(*ls) if ls else None
        self.sigma_m = float(req.get("sigma_m", 100))
        self.planner_kind = req.get("planner", "probability")
        self.sensor = SensorModel()

        area_m2 = _polygon_area(self.polygon)
        self.cell_m = max(10.0, math.sqrt(area_m2 / 20000))   # cap the grid at ~20k cells
        self.grid = ProbabilityGrid(self.polygon, self.cell_m)
        self.grid.set_prior(max(1, len(self.targets)), self.last_seen, self.sigma_m)
        self.initial_peak = float(self.grid.q.max()) or 1.0

        self.drones: list[str] = []
        self.alt: dict[str, float] = {}
        self.goal: dict[str, tuple[float, float] | None] = {}
        self.goal_sent_at: dict[str, float] = {}
        self.drone_state: dict[str, str] = {}
        self.lost_reason: dict[str, str] = {}
        self.loss_times: list[tuple[float, int]] = []
        self.found: list[dict | None] = [None] * len(self.targets)
        self.phase = "starting"
        self.t0 = time.time()
        self.search_t0: float | None = None
        self.handovers = 0
        self.rng = np.random.default_rng()

    # -------------------------------------------------------------- helpers
    def say(self, text: str):
        t = 0.0 if self.search_t0 is None else time.time() - self.search_t0
        line = f"[{t:5.0f} s] {text}"
        log.info(line)
        self.log_lines.append(line)
        self.node.publish(topics.MISSION_EVENT, {"t": t, "text": text})

    def cmd(self, drone: str, **payload):
        self.node.publish(topics.command(drone), payload)

    def tel(self, drone: str) -> tuple[float, dict] | None:
        with self.node.lock:
            return self.node.telemetry.get(drone)

    def local_pos(self, drone: str):
        entry = self.tel(drone)
        if not entry:
            return None
        return self.frame.to_local(entry[1]["lat"], entry[1]["lon"])

    def active(self) -> list[str]:
        return [d for d in self.drones if self.drone_state[d] == "searching"]

    def drone_event(self, event: dict):
        if event.get("type") == "failsafe_rtl":
            self.say(f"{event['id']}: link-loss failsafe, returning to launch ({event.get('reason')})")

    # --------------------------------------------------------------- phases
    def _run_safely(self):
        try:
            self._run()
        except Exception as exc:
            log.exception("mission crashed")
            self.say(f"mission error: {exc}")
        finally:
            self.running = False
            self._publish_state()

    def _run(self):
        self.node.publish(topics.MISSION_REPORT, {}, retain=True)     # clear old report
        if not self._boot_and_take_off():
            return
        self._search()
        self._finish()

    def _boot_and_take_off(self) -> bool:
        with self.node.lock:
            online = sorted(d for d, s in self.node.status.items() if s.get("online"))
        want = int(self.req.get("n_drones", 3))
        self.drones = online[:want]
        if not self.drones:
            self.say("no drones online")
            return False
        if len(self.drones) < want:
            self.say(f"only {len(self.drones)} drones online, using those")
        for d in self.drones:
            self.drone_state[d] = "booting"
            self.goal[d] = None

        # Launch from the southern-most corner of the area, drones 6 m apart.
        launch = min(self.polygon, key=lambda p: (p[1], p[0]))
        self.launch = launch
        for i, d in enumerate(self.drones):
            lat, lon = self.frame.to_geo(launch[0] + 6.0 * i, launch[1])
            self.cmd(d, cmd="power_on", lat=lat, lon=lon)
        self.phase = "booting"
        self.say(f"powering on {', '.join(self.drones)} (SITL boot + GPS lock takes ~30 s)")
        deadline = time.time() + BOOT_TIMEOUT_S
        while time.time() < deadline and not self.stop_requested:
            with self.node.lock:
                states = {d: self.node.status.get(d, {}).get("state") for d in self.drones}
            if all(s == "ready" for s in states.values()):
                break
            self._publish_state()
            time.sleep(1)
        else:
            if self.stop_requested:
                return False
            with self.node.lock:
                ready = [d for d in self.drones if self.node.status.get(d, {}).get("state") == "ready"]
            if not ready:
                self.say("no drone finished booting")
                return False
            self.say(f"boot timed out for {sorted(set(self.drones) - set(ready))}, continuing without them")
            self.drones = ready

        self.phase = "takeoff"
        for i, d in enumerate(self.drones):
            self.alt[d] = 20.0 + 3.0 * i         # different heights: no mid-air collisions
            self.cmd(d, cmd="takeoff", alt=self.alt[d])
            self.drone_state[d] = "taking off"
        self.say("taking off")
        deadline = time.time() + 90
        while time.time() < deadline and not self.stop_requested:
            if all((self.tel(d) or (0, {}))[1].get("alt", 0) > 0.85 * self.alt[d] for d in self.drones):
                break
            self._publish_state()
            time.sleep(1)
        for d in self.drones:
            self.drone_state[d] = "searching"
        return not self.stop_requested

    def _search(self):
        self.phase = "searching"
        self.search_t0 = time.time()
        planner = make_planner(self.planner_kind, self.sensor, CRUISE_SPEED)
        planner.start(self.grid, {d: self.local_pos(d) for d in self.drones})
        self.say(f"search started: {self.planner_kind} planner, {len(self.drones)} drones, "
                 f"{len(self.targets)} hidden targets")
        tick = 0
        while not self.stop_requested:
            t = time.time() - self.search_t0
            self._check_health(planner, t)
            active = self.active()
            if not active:
                self.say("no drones left searching")
                break
            # Simulated camera: one look per drone per second.
            for d in active:
                x, y = self.local_pos(d)
                self.grid.observe_miss(x, y, self.sensor)
                for k, target in enumerate(self.targets):
                    if self.found[k] is None:
                        if self.rng.random() < self.sensor.detection_probability(math.dist((x, y), target)):
                            self.found[k] = {"t": round(t, 1), "by": d,
                                             "lat": self.target_ll[k][0], "lon": self.target_ll[k][1]}
                            self.grid.mark_found(*target)
                            self.say(f"{d} found target {k + 1}")
            if self.targets and all(self.found):
                self.say("all targets found")
                break
            if t > MAX_SEARCH_S:
                self.say("time limit reached")
                break
            # Planning: new goals for drones that arrived; resend old goals now
            # and then in case a message was lost on a laggy link.
            for d in active:
                pos = self.local_pos(d)
                g = self.goal[d]
                if g is None or math.dist(pos, g) <= ARRIVAL_M:
                    others = {o: self.goal[o] for o in active if o != d and self.goal[o]}
                    self.goal[d] = planner.next_goal(d, pos, self.grid, others)
                    self._send_goal(d)
                elif time.time() - self.goal_sent_at.get(d, 0) > 10:
                    self._send_goal(d)
            self._publish_state()
            if tick % 2 == 0:
                self._publish_grid()
            tick += 1
            time.sleep(max(0.0, self.search_t0 + tick - time.time()))

    def _send_goal(self, d: str):
        g = self.goal[d]
        if g is None:
            return
        lat, lon = self.frame.to_geo(*g)
        self.cmd(d, cmd="goto", lat=lat, lon=lon, alt=self.alt[d])
        self.goal_sent_at[d] = time.time()

    def _check_health(self, planner, t: float):
        for d in self.active():
            entry = self.tel(d)
            age = time.time() - entry[0] if entry else 1e9
            reason = None
            if age > LOST_AFTER_S:
                reason = f"no telemetry for {age:.0f} s"
            elif entry[1].get("mode") in ("RTL", "LAND") or entry[1].get("failsafe"):
                reason = "returning to launch (failsafe)"
            if reason:
                self.drone_state[d] = "lost" if age > LOST_AFTER_S else "returning"
                self.lost_reason[d] = reason
                self.goal[d] = None
                self.loss_times.append((t, self.drones.index(d)))
                pos = self.local_pos(d)
                heir = planner.drone_lost(d, pos, self.active())
                if heir:
                    self.handovers += 1
                    self.say(f"{d} out of search: {reason}. Its unfinished lanes go to {heir}")
                else:
                    self.say(f"{d} out of search: {reason}. Re-planning with {len(self.active())} drones")

    def _finish(self):
        self.phase = "returning"
        for d in self.drones:
            if self.drone_state[d] == "searching":
                self.cmd(d, cmd="rtl")
                self.drone_state[d] = "returning"
        search_time = time.time() - (self.search_t0 or time.time())
        self.say("search over, all drones returning to launch. Running comparison...")
        report = {
            "planner": self.planner_kind,
            "drones": len(self.drones),
            "search_time_s": round(search_time, 1),
            "targets": [
                {"lat": ll[0], "lon": ll[1], **(f or {"t": None, "by": None})}
                for ll, f in zip(self.target_ll, self.found)
            ],
            "coverage": round(self.grid.coverage(), 3),
            "drones_lost": [{"id": d, "reason": r} for d, r in self.lost_reason.items()],
            "handovers": self.handovers,
            "comparison": self._comparison(),
            "log": self.log_lines[-40:],
        }
        self.node.publish(topics.MISSION_REPORT, report, retain=True)
        self.phase = "done"
        self.say("report ready")

    def _comparison(self, seeds: int = 30) -> dict:
        """Same area, targets, drone count and failure times, both planners,
        many sensor dice rolls, in the headless simulator."""
        if not self.targets:
            return {}
        scenario = Scenario(
            polygon=self.polygon, launch=self.launch, last_seen=self.last_seen,
            prior_sigma_m=self.sigma_m, targets=self.targets, n_drones=len(self.drones),
            speed_mps=CRUISE_SPEED, cell_m=self.cell_m, failures=self.loss_times,
        )
        out = {"method": f"headless simulator, {seeds} runs per planner, same area, targets and drone losses"}
        for kind in ("probability", "sweep"):
            times = []
            for s in range(seeds):
                r = run_trial(scenario, kind, seed=s, max_time_s=3600)
                times.append(max(r.find_times) if r.all_found else None)
            done = [x for x in times if x is not None]
            out[kind] = {
                "median_time_all_found_s": round(statistics.median(done), 1) if done else None,
                "all_found_rate": round(len(done) / seeds, 2),
            }
        return out

    # ----------------------------------------------------------- publishing
    def _publish_state(self):
        drones = {}
        for d in self.drones:
            g = self.goal.get(d)
            drones[d] = {
                "state": self.drone_state.get(d),
                "goal": list(self.frame.to_geo(*g)) if g else None,
                "reason": self.lost_reason.get(d),
            }
        t = None if self.search_t0 is None else round(time.time() - self.search_t0, 1)
        self.node.publish(topics.MISSION_STATE, {
            "phase": self.phase if self.running else ("done" if self.phase == "done" else "stopped"),
            "t": t, "planner": self.planner_kind, "drones": drones,
            "found": self.found, "n_targets": len(self.targets),
            "coverage": round(self.grid.coverage(), 3),
        })

    def _publish_grid(self):
        s = self.grid.spec
        sw = self.frame.to_geo(s.x0, s.y0)
        ne = self.frame.to_geo(s.x0 + s.nx * s.cell_m, s.y0 + s.ny * s.cell_m)
        level = np.clip(self.grid.q / self.initial_peak, 0, 1) * 255
        level[~self.grid.mask] = -1
        self.node.publish(topics.MISSION_GRID, {
            "sw": sw, "ne": ne, "nx": s.nx, "ny": s.ny,
            # row 0 is the southern-most row
            "cells": level.astype(int).ravel().tolist(),
        })


def _polygon_area(poly) -> float:
    return abs(sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]))) / 2


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    MissionNode(os.environ.get("MQTT_HOST", "localhost"), int(os.environ.get("MQTT_PORT", "1883"))).run()


if __name__ == "__main__":
    main()
