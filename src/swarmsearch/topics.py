"""
Every MQTT topic in the system, in one place.

    Ground station (browser) ──MQTT/WebSocket──┐
    Mission node (planner) ─────MQTT───────────┤ Mosquitto broker
    Companion on each drone ────MQTT───────────┘
          └── MAVLink ── ArduCopter flight controller (SITL)

Nothing talks MAVLink except the companion on its own drone, the way a real
companion computer (Raspberry Pi / Jetson) sits next to the flight
controller and is the drone's only link to the network.
"""

PREFIX = "swarm"

# Ground link heartbeat. The mission node publishes it once a second; every
# companion watches it and triggers return-to-launch if it goes quiet.
GS_HEARTBEAT = f"{PREFIX}/gs/heartbeat"

# Mission control (browser <-> mission node)
MISSION_START = f"{PREFIX}/mission/start"
MISSION_STOP = f"{PREFIX}/mission/stop"
MISSION_STATE = f"{PREFIX}/mission/state"      # ~1 Hz
MISSION_GRID = f"{PREFIX}/mission/grid"        # belief heat map, every 2 s
MISSION_EVENT = f"{PREFIX}/mission/event"      # found / lost / re-plan log lines
MISSION_REPORT = f"{PREFIX}/mission/report"    # final results (retained)
# Retained copies so a reloaded browser can rebuild the running mission.
MISSION_SETUP = f"{PREFIX}/mission/setup"      # the request: area, targets, last seen, swarm
MISSION_LOG = f"{PREFIX}/mission/log"          # every log line so far
MISSION_CLEAR = f"{PREFIX}/mission/clear"      # browser -> mission node: forget the last mission


def telemetry(drone_id: str) -> str:   # companion -> everyone, 4 Hz
    return f"{PREFIX}/drone/{drone_id}/telemetry"


def status(drone_id: str) -> str:      # retained; broker's "last will" marks it offline
    return f"{PREFIX}/drone/{drone_id}/status"


def command(drone_id: str) -> str:     # mission node -> companion
    return f"{PREFIX}/drone/{drone_id}/cmd"


def event(drone_id: str) -> str:       # companion -> everyone (failsafe etc.)
    return f"{PREFIX}/drone/{drone_id}/event"


def fault(drone_id: str) -> str:
    """Fault injection. This is the *simulator's* control channel, not part
    of the drone's radio link, so 'cut link' can't cut itself off."""
    return f"{PREFIX}/sim/{drone_id}/fault"


DRONE_WILDCARD_TELEMETRY = f"{PREFIX}/drone/+/telemetry"
DRONE_WILDCARD_STATUS = f"{PREFIX}/drone/+/status"
DRONE_WILDCARD_EVENT = f"{PREFIX}/drone/+/event"
SIM_WILDCARD_FAULT = f"{PREFIX}/sim/+/fault"
