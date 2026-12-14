"""
Small pymavlink wrapper used by the companion to talk to its flight
controller (ArduCopter SITL here, a real Pixhawk on a real drone).

Only what the swarm needs: read position/state, set mode, arm, take off,
fly to a GPS point (GUIDED mode), return to launch, land.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from pymavlink import mavutil

PREARM_OK_BIT = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK


@dataclass
class FCState:
    lat: float | None = None
    lon: float | None = None
    rel_alt_m: float = 0.0
    heading_deg: float = 0.0
    groundspeed_mps: float = 0.0
    mode: str = "UNKNOWN"
    armed: bool = False
    prearm_ok: bool = False
    battery_pct: int = -1
    last_heartbeat: float = 0.0


class FlightController:
    def __init__(self, url: str = "tcp:127.0.0.1:5760"):
        self.url = url
        self.master = None
        self.state = FCState()
        self._lock = threading.Lock()      # pymavlink connections aren't thread safe for sending
        self._stop = threading.Event()

    # ------------------------------------------------------------- connection
    def connect(self, timeout_s: float = 60.0) -> None:
        """Retry until SITL is listening and sends a heartbeat."""
        deadline = time.time() + timeout_s
        while True:
            try:
                self.master = mavutil.mavlink_connection(self.url, source_system=250)
                if self.master.wait_heartbeat(timeout=5):
                    break
            except OSError:
                pass
            if time.time() > deadline:
                raise TimeoutError(f"No heartbeat from flight controller at {self.url}")
            time.sleep(1)
        # Ask for position, attitude and status messages at 4 Hz.
        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
        )
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self) -> None:
        self._stop.set()
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass

    def _reader(self) -> None:
        """Background thread: keep self.state up to date."""
        while not self._stop.is_set():
            try:
                msg = self.master.recv_match(blocking=True, timeout=1)
            except Exception:
                return            # connection gone (e.g. the drone was killed)
            if msg is None:
                continue
            kind = msg.get_type()
            s = self.state
            if kind == "GLOBAL_POSITION_INT":
                s.lat, s.lon = msg.lat / 1e7, msg.lon / 1e7
                s.rel_alt_m = msg.relative_alt / 1000.0
                s.heading_deg = msg.hdg / 100.0 if msg.hdg != 65535 else s.heading_deg
            elif kind == "VFR_HUD":
                s.groundspeed_mps = msg.groundspeed
            elif kind == "HEARTBEAT" and msg.get_srcSystem() == self.master.target_system:
                s.mode = mavutil.mode_string_v10(msg)
                s.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                s.last_heartbeat = time.time()
            elif kind == "SYS_STATUS":
                s.prearm_ok = bool(msg.onboard_control_sensors_health & PREARM_OK_BIT)
                s.battery_pct = msg.battery_remaining

    # --------------------------------------------------------------- commands
    def set_mode(self, mode: str) -> None:
        with self._lock:
            self.master.set_mode(self.master.mode_mapping()[mode])

    def arm_and_takeoff(self, altitude_m: float, timeout_s: float = 90.0) -> None:
        """GUIDED -> arm (retrying until pre-arm checks pass) -> take off."""
        deadline = time.time() + timeout_s
        while not self.state.armed:
            if time.time() > deadline:
                raise TimeoutError("Could not arm (pre-arm checks never passed).")
            if self.state.prearm_ok:
                self.set_mode("GUIDED")
                with self._lock:
                    self.master.arducopter_arm()
            time.sleep(2)
        with self._lock:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                0, 0, 0, 0, 0, 0, altitude_m,
            )

    def goto(self, lat: float, lon: float, alt_m: float) -> None:
        """Fly to a GPS point at alt_m above home (GUIDED mode)."""
        position_only = 0b0000111111111000
        with self._lock:
            self.master.mav.set_position_target_global_int_send(
                0, self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                position_only,
                int(lat * 1e7), int(lon * 1e7), alt_m,
                0, 0, 0, 0, 0, 0, 0, 0,
            )
