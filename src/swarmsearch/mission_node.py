"""
Mission node: the brain on the ground. Speaks only MQTT.

It receives a mission from the browser ground station (search polygon,
hidden targets, optional last-seen point, number of drones, planner),
checks it can be finished (mission_rules.validate_request), then:
  1. powers on N drones at the edge of the area and takes them off;
  2. once a second: reads every drone's telemetry, runs the simulated
     camera (sensor.py) for each drone, updates the belief map, and sends
     drones that reached their goal a new one from the planner;
  3. watches drone health: no telemetry for LOST_AFTER_S, a drone that
     went into RTL on its own (link-loss failsafe), or a battery too low to
     get home with a reserve, is taken out of the search and the planner
     re-plans around it;
  4. ends the search when every target is found, the whole area has been
     searched to 95 % probability of detection, no drone is left, time runs
     out, or the operator presses Stop;
  5. sends everyone home, publishes the report straight away, adds a
     headless comparison against the other planner (same area, targets and
     failures) when it is ready, and waits until every drone has landed
     before it accepts the next mission.

Everything the browser needs to redraw a running mission (the request,
the log, the state, the heat map, the report) is published retained, so a
page reload rebuilds the view.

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
from .mission_rules import BatteryWatch, plural, polygon_area_m2, validate_request
from .planners import make_planner
from .probability_grid import ProbabilityGrid
from .sensor import SensorModel

log = logging.getLogger("mission")

LOST_AFTER_S = 5.0        # no telemetry for this long = drone lost (same as the drones' own failsafe)
ARRIVAL_M = 8.0           # close enough to a goal to ask for the next one
BOOT_TIMEOUT_S = 150.0
LANDED_ALT_M = 1.0
LAND_TIMEOUT_S = 240.0    # give up waiting for a drone to report it landed
AIRBORNE_FRESH_S = 3.0    # telemetry younger than this counts when checking who is flying
MAX_SEARCH_S = float(os.environ.get("MAX_SEARCH_S", "900"))
SEARCHED_POD = 0.95       # stopping rule: whole area searched to this probability of detection
COMPARISON_SEEDS = int(os.environ.get("COMPARISON_SEEDS", "30"))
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
        self._cleared_on_boot = False

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        log.info("mission node connected to broker")
        if not self._cleared_on_boot:
            # A restarted node has no mission: drop whatever an old run left retained.
            self.clear_retained()
            self._cleared_on_boot = True
        client.subscribe([
            (topics.DRONE_WILDCARD_TELEMETRY, 0), (topics.DRONE_WILDCARD_STATUS, 1),
            (topics.DRONE_WILDCARD_EVENT, 1), (topics.SIM_WILDCARD_FAULT, 1),
            (topics.MISSION_START, 1), (topics.MISSION_STOP, 1), (topics.MISSION_CLEAR, 1),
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
        elif msg.topic.endswith("/fault"):
            if self.mission and self.mission.running:
                self.mission.operator_fault(msg.topic.split("/")[2], data)
        elif msg.topic == topics.MISSION_START:
            self.start(data)
        elif msg.topic == topics.MISSION_STOP:
            if self.mission and self.mission.running:
                self.mission.stop_requested = True
        elif msg.topic == topics.MISSION_CLEAR:
            if self.mission and self.mission.running:
                self.reject("Clear ignored: a mission is still running")
            else:
                self.mission = None
                self.clear_retained()

    # ------------------------------------------------------------- control
    def airborne(self) -> list[str]:
        now = time.time()
        with self.lock:
            return sorted(d for d, (ts, t) in self.telemetry.items()
                          if now - ts < AIRBORNE_FRESH_S and t.get("armed"))

    def reject(self, text: str):
        log.warning(text)
        self.publish(topics.MISSION_EVENT, {"t": None, "text": text, "kind": "rejected"})

    def start(self, request: dict):
        if self.mission and self.mission.running:
            self.reject("Go ignored: a mission is still running. Press Stop and wait for the drones to land.")
            return
        flying = self.airborne()
        if flying:
            self.reject(f"Go ignored: {', '.join(flying)} still in the air. Wait for "
                        f"{'it' if len(flying) == 1 else 'them'} to land.")
            return
        problems = validate_request(request)
        if problems:
            self.reject("Go refused: " + "; ".join(problems) + ".")
            return
        self.mission = Mission(self, request)
        self.mission.thread.start()

    def clear_retained(self):
        for topic in (topics.MISSION_SETUP, topics.MISSION_LOG, topics.MISSION_STATE,
                      topics.MISSION_GRID, topics.MISSION_REPORT):
            self.client.publish(topic, b"", qos=1, retain=True)   # empty retained = delete

    def publish(self, topic: str, payload: dict, retain: bool = False):
        self.client.publish(topic, json.dumps(payload), qos=1 if retain else 0, retain=retain)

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
        self.log_lines: list[dict] = []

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

        area_m2 = polygon_area_m2(self.polygon)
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
        self.end_reason: str | None = None
        self.t0 = time.time()
        self.search_t0: float | None = None
        self.search_t1: float | None = None
        self.handovers = 0
        self.battery = BatteryWatch()
        self.launch = min(self.polygon, key=lambda p: (p[1], p[0]))   # southern-most corner
        self.report: dict | None = None
        self.rng = np.random.default_rng()

    # -------------------------------------------------------------- helpers
    def search_time(self) -> float | None:
        """Search clock: starts when the drones reach search height, stops
        when the search ends (not when the report is ready)."""
        if self.search_t0 is None:
            return None
        return (self.search_t1 or time.time()) - self.search_t0

    def say(self, text: str):
        if self.search_t0 is None:
            # Before the search starts, stamp with time since Go so boot and
            # take-off durations are visible.
            line = {"t": round(time.time() - self.t0, 1), "text": text, "pre": True}
        else:
            line = {"t": round(time.time() - self.search_t0, 1), "text": text}
        log.info("[%s%5.0f s] %s", "go+" if line.get("pre") else "", line["t"], text)
        self.log_lines.append(line)
        self.node.publish(topics.MISSION_EVENT, line)
        self.node.publish(topics.MISSION_LOG, {"lines": self.log_lines[-200:]}, retain=True)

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

    def operator_fault(self, drone: str, fault: dict):
        kind = fault.get("type")
        text = {
            "kill": f"operator: killed {drone}",
            "link_cut": f"operator: cut {drone}'s radio link for {float(fault.get('seconds', 15)):.0f} s",
            "lag": f"operator: added {float(fault.get('ms', 0)):.0f} ms lag to {drone}",
            "clear": f"operator: cleared faults on {drone}",
        }.get(kind)
        if text:
            self.say(text)

    # --------------------------------------------------------------- phases
    def _run_safely(self):
        try:
            self._run()
        except Exception as exc:
            log.exception("mission crashed")
            self.say(f"mission error: {exc}")
            self.phase = "failed"
        finally:
            self.running = False
            self._publish_state()

    def _run(self):
        self.node.publish(topics.MISSION_REPORT, {}, retain=True)     # clear old report
        self.node.publish(topics.MISSION_SETUP, {**self.req, "started_at": self.t0}, retain=True)
        self._publish_state()
        if self._boot_and_take_off():
            self._search()
        self._finish()

    def _boot_and_take_off(self) -> bool:
        with self.node.lock:
            online = sorted(d for d, s in self.node.status.items() if s.get("online"))
        want = int(self.req.get("n_drones", 3))
        self.drones = online[:want]
        if not self.drones:
            self.say("no drones online")
            self.end_reason = "no drones online"
            return False
        if len(self.drones) < want:
            self.say(f"only {plural(len(self.drones), 'drone')} online, using those")
        for d in self.drones:
            self.drone_state[d] = "booting"
            self.goal[d] = None

        # Launch from the southern-most corner of the area, drones 6 m apart.
        launch = self.launch
        for i, d in enumerate(self.drones):
            lat, lon = self.frame.to_geo(launch[0] + 6.0 * i, launch[1])
            self.cmd(d, cmd="power_on", lat=lat, lon=lon)
        self.phase = "booting"
        self.say(f"powering on {', '.join(self.drones)} (SITL boot + GPS lock takes ~30 s)")
        boot_t0 = time.time()
        deadline = boot_t0 + BOOT_TIMEOUT_S
        while time.time() < deadline and not self.stop_requested:
            with self.node.lock:
                states = {d: self.node.status.get(d, {}).get("state") for d in self.drones}
            for d, s in states.items():
                if s == "ready" and self.drone_state[d] == "booting":
                    self.drone_state[d] = "ready"
            if all(s == "ready" for s in states.values()):
                self.say(f"{'drone' if len(self.drones) == 1 else 'all ' + str(len(self.drones)) + ' drones'} booted in {time.time() - boot_t0:.0f} s")
                break
            self._publish_state()
            time.sleep(1)
        else:
            if self.stop_requested:
                return False
            ready = [d for d in self.drones if self.drone_state[d] == "ready"]
            if not ready:
                self.say("no drone finished booting")
                self.end_reason = "boot failed"
                return False
            late = sorted(set(self.drones) - set(ready))
            self.say(f"boot timed out for {', '.join(late)}, continuing without them")
            for d in late:
                self.cmd(d, cmd="power_off")
                self.drone_state[d] = "standby"
            self.drones = ready

        self.phase = "takeoff"
        for i, d in enumerate(self.drones):
            self.alt[d] = 20.0 + 3.0 * i         # different heights: no mid-air collisions
            self.cmd(d, cmd="takeoff", alt=self.alt[d])
            self.drone_state[d] = "taking off"
        self.say("taking off")
        takeoff_t0 = time.time()
        deadline = takeoff_t0 + 90
        while time.time() < deadline and not self.stop_requested:
            if all((self.tel(d) or (0, {}))[1].get("alt", 0) > 0.85 * self.alt[d] for d in self.drones):
                self.say(f"at search height after {time.time() - takeoff_t0:.0f} s")
                break
            self._publish_state()
            time.sleep(1)
        if self.stop_requested:
            return False
        for d in self.drones:
            self.drone_state[d] = "searching"
        return True

    def _search(self):
        self.phase = "searching"
        self.search_t0 = time.time()
        for d in self.drones:     # battery drain is measured from here
            entry = self.tel(d)
            if entry:
                self.battery.add(d, entry[0], entry[1].get("battery", -1))
        planner = make_planner(self.planner_kind, self.sensor, CRUISE_SPEED)
        planner.start(self.grid, {d: self.local_pos(d) for d in self.drones})
        planner_name = "probability map" if self.planner_kind == "probability" else "plain sweep"
        self.say(f"search started: {planner_name}, {plural(len(self.drones), 'drone')}, "
                 f"{plural(len(self.targets), 'hidden target')}")
        tick = 0
        while True:
            t = time.time() - self.search_t0
            if self.stop_requested:
                self.end_reason = "stopped by operator"
                self.say(f"stopped by operator at {t:.0f} s")
                break
            self._check_health(planner, t)
            active = self.active()
            if not active:
                self.end_reason = "no drones left"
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
                self.end_reason = "all targets found"
                self.say("all targets found")
                break
            if self.grid.fully_searched(SEARCHED_POD):
                missing = sum(f is None for f in self.found)
                self.end_reason = "area fully searched"
                self.say(f"whole area searched to {SEARCHED_POD:.0%} detection chance, "
                         f"{plural(missing, 'target')} not found. Ending the search")
                break
            if t > MAX_SEARCH_S:
                self.end_reason = "time limit"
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
        self.search_t1 = time.time()
        self._publish_grid()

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
            state = "returning"
            if age > LOST_AFTER_S:
                reason = f"no telemetry for {LOST_AFTER_S:.0f} s"
                state = "lost"
            elif entry[1].get("mode") in ("RTL", "LAND") or entry[1].get("failsafe"):
                reason = "returning to launch (failsafe)"
            else:
                battery = entry[1].get("battery", -1)
                self.battery.add(d, entry[0], battery)
                home_dist = math.dist(self.local_pos(d), self.launch)
                if self.battery.should_return(d, home_dist, CRUISE_SPEED):
                    self.cmd(d, cmd="rtl")
                    reason = (f"battery {battery}%, returning to launch "
                              f"({home_dist:.0f} m away) to land with a reserve")
            if reason:
                self.drone_state[d] = state
                self.lost_reason[d] = reason
                self.goal[d] = None
                self.loss_times.append((t, self.drones.index(d)))
                heir = planner.drone_lost(d, self.local_pos(d), self.active())
                if heir:
                    self.handovers += 1
                    self.say(f"{d} out of search: {reason}. Its unfinished lanes go to {heir}")
                elif self.active():
                    self.say(f"{d} out of search: {reason}. Re-planning with "
                             f"{plural(len(self.active()), 'drone')}")
                else:
                    self.say(f"{d} out of search: {reason}")

    def _finish(self):
        """Send everyone home, publish the report at once, add the comparison
        when it's ready, and wait until every drone has landed."""
        self.phase = "returning"
        if self.search_t0 is not None and self.search_t1 is None:
            self.search_t1 = time.time()
        if self.stop_requested and self.search_t0 is None:
            self.end_reason = "stopped by operator"
            self.say("stopped by operator before the search started")
        for d in self.drones:
            state = self.drone_state.get(d)
            if state in ("searching", "taking off"):
                self.cmd(d, cmd="rtl")
                self.drone_state[d] = "returning"
            elif state in ("booting", "ready"):
                self.cmd(d, cmd="power_off")      # never left the ground
                self.drone_state[d] = "standby"
        if any(self.drone_state.get(d) == "returning" for d in self.drones):
            self.say("all drones returning to launch")
        self._publish_state()

        comparison_thread = None
        if self.search_t0 is not None:
            self.report = {
                "planner": self.planner_kind,
                "drones": len(self.drones),
                "end_reason": self.end_reason,
                "search_time_s": round(self.search_time(), 1),
                "targets": [
                    {"lat": ll[0], "lon": ll[1], **(f or {"t": None, "by": None})}
                    for ll, f in zip(self.target_ll, self.found)
                ],
                "coverage": round(self.grid.coverage(), 3),
                "drones_lost": [{"id": d, "reason": r} for d, r in self.lost_reason.items()],
                "handovers": self.handovers,
                "comparison": {"pending": True, "done": 0, "total": 2 * COMPARISON_SEEDS},
                "log": [ln["text"] for ln in self.log_lines[-40:]],
            }
            self.node.publish(topics.MISSION_REPORT, self.report, retain=True)
            comparison_thread = threading.Thread(target=self._comparison_safely, daemon=True)
            comparison_thread.start()

        self._wait_for_landing()
        if comparison_thread:
            comparison_thread.join()
        self.phase = "stopped" if self.end_reason == "stopped by operator" else "done"

    def _wait_for_landing(self):
        deadline = time.time() + LAND_TIMEOUT_S
        waiting: list[str] = []
        while time.time() < deadline:
            waiting = []
            for d in self.drones:
                if self.drone_state[d] in ("landed", "standby", "lost"):
                    continue
                entry = self.tel(d)
                if entry and time.time() - entry[0] < LOST_AFTER_S:
                    t = entry[1]
                    if not t.get("armed") and t.get("alt", 0) < LANDED_ALT_M:
                        self.drone_state[d] = "landed"
                        continue
                with self.node.lock:
                    if self.node.status.get(d, {}).get("state") == "dead":
                        self.drone_state[d] = "lost"
                        continue
                waiting.append(d)
            self._publish_state()
            if not waiting:
                if any(s == "landed" for s in self.drone_state.values()):
                    self.say("all drones landed")
                return
            time.sleep(1)
        self.say(f"{', '.join(waiting)} did not report landing within {LAND_TIMEOUT_S:.0f} s")

    def _comparison_safely(self):
        try:
            self.report["comparison"] = self._comparison()
        except Exception as exc:
            log.exception("comparison failed")
            self.report["comparison"] = {"error": str(exc)}
        self.node.publish(topics.MISSION_REPORT, self.report, retain=True)
        self.say("report ready")

    def _comparison(self, seeds: int = COMPARISON_SEEDS) -> dict:
        """Same area, targets, drone count and failure times, both planners,
        many sensor dice rolls, in the headless simulator. Each run uses the
        live mission's stopping rule and a time cap, so it always ends."""
        if not self.targets:
            return {}
        scenario = Scenario(
            polygon=self.polygon, launch=self.launch, last_seen=self.last_seen,
            prior_sigma_m=self.sigma_m, targets=self.targets, n_drones=len(self.drones),
            speed_mps=CRUISE_SPEED, cell_m=self.cell_m, failures=self.loss_times,
        )
        cap = min(MAX_SEARCH_S, max(600.0, 3 * (self.search_time() or 0)))
        out = {"method": f"headless simulator, {seeds} runs per planner, same area, "
                         "targets and drone losses"}
        done_runs = 0
        for kind in ("probability", "sweep"):
            times = []
            for s in range(seeds):
                r = run_trial(scenario, kind, seed=s, max_time_s=cap, stop_when_searched=SEARCHED_POD)
                times.append(max(r.find_times) if r.all_found else None)
                done_runs += 1
                if done_runs % 5 == 0 and done_runs < 2 * seeds:
                    self.report["comparison"] = {"pending": True, "done": done_runs, "total": 2 * seeds}
                    self.node.publish(topics.MISSION_REPORT, self.report, retain=True)
            found = [x for x in times if x is not None]
            out[kind] = {
                "median_time_all_found_s": round(statistics.median(found), 1) if found else None,
                "all_found_rate": round(len(found) / seeds, 2),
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
        st = self.search_time()
        self.node.publish(topics.MISSION_STATE, {
            "phase": self.phase, "end_reason": self.end_reason,
            "t": None if st is None else round(st, 1),
            "planner": self.planner_kind, "drones": drones,
            "found": self.found, "n_targets": len(self.targets),
            "coverage": round(self.grid.coverage(), 3),
        }, retain=True)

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
        }, retain=True)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    MissionNode(os.environ.get("MQTT_HOST", "localhost"), int(os.environ.get("MQTT_PORT", "1883"))).run()


if __name__ == "__main__":
    main()
