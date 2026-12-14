"""
Companion computer: one process per drone, bridging MAVLink <-> MQTT.

On a real drone this would run on a Raspberry Pi / Jetson wired to the
flight controller. Here it runs in the same container as ArduCopter SITL.

What it does:
  * Waits for a "power_on" command with a home position, then starts the
    ArduCopter SITL process there (so drones appear wherever you drew the
    search area on the map).
  * Publishes telemetry (position, mode, armed, battery) at 4 Hz.
  * Turns MQTT commands (takeoff, goto, rtl, land) into MAVLink.
  * Link-loss failsafe: if the ground station's heartbeat goes quiet for
    FAILSAFE_TIMEOUT_S while flying, it switches the drone to RTL.
  * Fault injection (simulation only): kill the drone, cut its radio link
    for N seconds, or add latency to everything it sends and receives.

Run:  DRONE_ID=drone1 SYSID=1 MQTT_HOST=localhost python -m swarmsearch.companion
"""

from __future__ import annotations

import json
import logging
import os
import shutil
import signal
import subprocess
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt

from . import topics
from .flight_controller import FlightController

log = logging.getLogger("companion")

ARDUCOPTER = os.environ.get("ARDUCOPTER", "/opt/ardupilot/arducopter")
PARAMS = os.environ.get(
    "SITL_PARAMS", "/opt/ardupilot/copter.parm,/opt/ardupilot/sitl.parm"
)
FAILSAFE_TIMEOUT_S = float(os.environ.get("FAILSAFE_TIMEOUT_S", "5"))
TELEMETRY_HZ = 4.0


class Companion:
    def __init__(self, drone_id: str, sysid: int, mqtt_host: str, mqtt_port: int = 1883):
        self.id = drone_id
        self.sysid = sysid
        self.state = "standby"          # standby | booting | ready | flying | landed | dead
        self.sitl: subprocess.Popen | None = None
        self.fc: FlightController | None = None
        self.workdir = Path(os.environ.get("WORKDIR", f"/tmp/{drone_id}"))

        # Fault injection state
        self.link_cut_until = 0.0
        self.lag_s = 0.0
        self.last_gs_heartbeat = time.time()
        self.failsafe_active = False
        self.pending_events: list[dict] = []

        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"companion-{drone_id}")
        # Broker publishes this for us if we drop off the network.
        self.client.will_set(topics.status(drone_id), json.dumps({"online": False}), retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect_async(mqtt_host, mqtt_port, keepalive=10)

    # ------------------------------------------------------------------ MQTT
    def _on_connect(self, client, userdata, flags, reason_code, properties):
        log.info("%s connected to broker", self.id)
        client.subscribe([(topics.command(self.id), 1), (topics.fault(self.id), 1), (topics.GS_HEARTBEAT, 0)])
        self._publish_status()

    def _link_up(self) -> bool:
        return time.time() >= self.link_cut_until

    def _on_message(self, client, userdata, msg):
        payload = json.loads(msg.payload or b"{}")
        if msg.topic == topics.fault(self.id):
            self._handle_fault(payload)          # sim control plane: never cut or lagged
            return
        if not self._link_up():
            return                               # radio link is down: message lost
        if self.state == "dead" and payload.get("cmd") != "power_on":
            return                               # a killed drone only answers a fresh power-on
        if self.lag_s > 0:
            threading.Timer(self.lag_s, self._handle_link_message, (msg.topic, payload)).start()
        else:
            self._handle_link_message(msg.topic, payload)

    def _handle_link_message(self, topic: str, payload: dict):
        if topic == topics.GS_HEARTBEAT:
            self.last_gs_heartbeat = time.time()
        elif topic == topics.command(self.id):
            threading.Thread(target=self._run_command, args=(payload,), daemon=True).start()

    def _send(self, topic: str, payload: dict, retain: bool = False):
        """Publish over the (simulated) radio link: dropped if cut, delayed if lagged."""
        if not self._link_up() or self.state == "dead":
            return
        data = json.dumps(payload)
        if self.lag_s > 0:
            threading.Timer(self.lag_s, self.client.publish, (topic, data), {"retain": retain}).start()
        else:
            self.client.publish(topic, data, retain=retain)

    def _publish_status(self):
        self.client.publish(
            topics.status(self.id),
            json.dumps({"online": True, "state": self.state, "sysid": self.sysid}),
            retain=True,
        )

    def _set_state(self, state: str):
        self.state = state
        self._publish_status()

    def _event(self, kind: str, **extra):
        """Events are kept until the link is up, so a failsafe that fired
        during a link cut is still reported once the link comes back."""
        self.pending_events.append({"id": self.id, "type": kind, "t": time.time(), **extra})
        self._flush_events()

    def _flush_events(self):
        while self.pending_events and self._link_up() and self.state != "dead":
            self._send(topics.event(self.id), self.pending_events.pop(0))

    # -------------------------------------------------------------- commands
    def _run_command(self, cmd: dict):
        name = cmd.get("cmd")
        try:
            if name == "power_on":
                self._power_on(cmd["lat"], cmd["lon"], cmd.get("alt_amsl", 0.0))
            elif self.fc is None:
                log.warning("%s: '%s' ignored, drone is not powered on", self.id, name)
            elif name == "takeoff":
                self.failsafe_active = False
                self.fc.arm_and_takeoff(float(cmd.get("alt", 20)))
                self._set_state("flying")
            elif name == "goto":
                if not self.failsafe_active:
                    self.fc.goto(cmd["lat"], cmd["lon"], float(cmd.get("alt", 20)))
            elif name in ("rtl", "land"):
                self.fc.set_mode("RTL" if name == "rtl" else "LAND")
            elif name == "power_off":
                self._power_off("standby")
        except Exception as exc:          # report, don't crash the companion
            log.exception("%s: command %s failed", self.id, name)
            self._event("command_failed", cmd=name, error=str(exc))

    def _power_on(self, lat: float, lon: float, alt_amsl: float):
        """Start ArduCopter SITL at the given home position."""
        self._power_off("booting")
        shutil.rmtree(self.workdir, ignore_errors=True)   # fresh parameters every flight
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.sitl = subprocess.Popen(
            [ARDUCOPTER, "--model", "quad", "--speedup", "1",
             "--defaults", PARAMS, "--home", f"{lat},{lon},{alt_amsl},0",
             "-I0", "--sysid", str(self.sysid)],
            cwd=self.workdir, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        self.fc = FlightController("tcp:127.0.0.1:5760")
        self.fc.connect()
        while not self.fc.state.prearm_ok:          # GPS lock + EKF settle, ~25 s
            time.sleep(1)
            if self.sitl.poll() is not None:
                raise RuntimeError("SITL exited during boot")
        self.last_gs_heartbeat = time.time()
        self._set_state("ready")

    def _power_off(self, new_state: str):
        if self.fc is not None:
            self.fc.close()
            self.fc = None
        if self.sitl is not None and self.sitl.poll() is None:
            self.sitl.send_signal(signal.SIGKILL)
            self.sitl.wait()
        self.sitl = None
        self.failsafe_active = False
        self._set_state(new_state)

    # ---------------------------------------------------------------- faults
    def _handle_fault(self, fault: dict):
        kind = fault.get("type")
        log.warning("%s: fault injected: %s", self.id, fault)
        if kind == "kill":
            # Total loss: flight controller and companion both go silent.
            self._power_off("dead")
        elif kind == "link_cut":
            self.link_cut_until = time.time() + float(fault.get("seconds", 15))
        elif kind == "lag":
            self.lag_s = float(fault.get("ms", 0)) / 1000.0
        elif kind == "clear":
            self.link_cut_until, self.lag_s = 0.0, 0.0

    # ------------------------------------------------------------- main loop
    def run(self):
        self.client.loop_start()
        period = 1.0 / TELEMETRY_HZ
        while True:
            time.sleep(period)
            self._flush_events()
            fc = self.fc
            if fc is None or self.state == "dead":
                continue
            s = fc.state
            # Link-loss failsafe, judged on what actually reached the drone.
            quiet = time.time() - self.last_gs_heartbeat
            if (s.armed and not self.failsafe_active and quiet > FAILSAFE_TIMEOUT_S
                    and s.mode not in ("RTL", "LAND")):
                log.warning("%s: no ground heartbeat for %.1f s -> RTL", self.id, quiet)
                self.failsafe_active = True
                fc.set_mode("RTL")
                self._event("failsafe_rtl", reason=f"no ground heartbeat for {quiet:.0f} s")
            # Landed and disarmed after a flight (RTL / LAND finished).
            if self.state == "flying" and not s.armed and s.rel_alt_m < 1.0:
                self._set_state("landed")
            if s.lat is None:
                continue
            self._send(topics.telemetry(self.id), {
                "id": self.id, "t": time.time(), "lat": s.lat, "lon": s.lon,
                "alt": round(s.rel_alt_m, 1), "hdg": round(s.heading_deg),
                "speed": round(s.groundspeed_mps, 1), "mode": s.mode, "armed": s.armed,
                "battery": s.battery_pct, "state": self.state,
                "failsafe": self.failsafe_active,
                "lag_ms": int(self.lag_s * 1000),
            })


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    drone_id = os.environ.get("DRONE_ID", "drone1")
    Companion(
        drone_id,
        int(os.environ.get("SYSID", "1")),
        os.environ.get("MQTT_HOST", "localhost"),
        int(os.environ.get("MQTT_PORT", "1883")),
    ).run()


if __name__ == "__main__":
    main()
