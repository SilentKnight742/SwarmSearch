"""
Smoke test for the drone containers (used by CI and by hand).

Powers on N SITL drones at a chosen lat/lon over MQTT, takes them off,
sends each one 60 m away, and checks over MQTT that every drone got there.

    python scripts/smoke_swarm.py --drones 3 --lat 18.5204 --lon 73.8567
"""

import argparse
import json
import math
import sys
import threading
import time

import paho.mqtt.client as mqtt

sys.path.insert(0, "src")
from swarmsearch import topics                 # noqa: E402
from swarmsearch.geo import LocalFrame         # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--drones", type=int, default=3)
p.add_argument("--lat", type=float, default=18.5204)
p.add_argument("--lon", type=float, default=73.8567)
p.add_argument("--host", default="localhost")
p.add_argument("--timeout", type=float, default=240)
args = p.parse_args()

ids = [f"drone{i + 1}" for i in range(args.drones)]
frame = LocalFrame(args.lat, args.lon)
latest: dict[str, dict] = {}
status: dict[str, dict] = {}
lock = threading.Lock()


def on_message(client, userdata, msg):
    data = json.loads(msg.payload)
    drone = msg.topic.split("/")[2]
    with lock:
        (latest if msg.topic.endswith("telemetry") else status)[drone] = data


client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_message = on_message
client.connect(args.host, 1883)
client.subscribe([(topics.DRONE_WILDCARD_TELEMETRY, 0), (topics.DRONE_WILDCARD_STATUS, 0)])
client.loop_start()


def heartbeat():
    while True:
        client.publish(topics.GS_HEARTBEAT, json.dumps({"t": time.time()}))
        time.sleep(1)


threading.Thread(target=heartbeat, daemon=True).start()


def wait_until(check, what):
    deadline = time.time() + args.timeout
    while time.time() < deadline:
        with lock:
            if check():
                print(f"OK  {what}  ({time.time() - t0:.0f} s)")
                return
        time.sleep(1)
    with lock:
        print("FAIL", what, json.dumps({"status": status, "telemetry": latest}, indent=1))
    sys.exit(1)


t0 = time.time()
for i, d in enumerate(ids):
    lat, lon = frame.to_geo(i * 5.0, 0.0)          # 5 m apart on the ground
    client.publish(topics.command(d), json.dumps({"cmd": "power_on", "lat": lat, "lon": lon}))
wait_until(lambda: all(status.get(d, {}).get("state") == "ready" for d in ids), "all drones booted (GPS + EKF ready)")

for i, d in enumerate(ids):
    client.publish(topics.command(d), json.dumps({"cmd": "takeoff", "alt": 20 + 3 * i}))
wait_until(lambda: all(latest.get(d, {}).get("alt", 0) > 15 for d in ids), "all drones above 15 m")

goals = {}
for i, d in enumerate(ids):
    angle = 2 * math.pi * i / len(ids)
    goals[d] = frame.to_geo(i * 5.0 + 60 * math.cos(angle), 60 * math.sin(angle))
    client.publish(topics.command(d), json.dumps({"cmd": "goto", "lat": goals[d][0], "lon": goals[d][1], "alt": 20 + 3 * i}))


def arrived():
    for d in ids:
        t = latest.get(d)
        if not t:
            return False
        e, n = frame.to_local(t["lat"], t["lon"])
        ge, gn = frame.to_local(*goals[d])
        if math.hypot(e - ge, n - gn) > 5:
            return False
    return True


wait_until(arrived, "all drones reached their goal (within 5 m)")
for d in ids:
    t = latest[d]
    print(f"    {d}: lat {t['lat']:.6f} lon {t['lon']:.6f} alt {t['alt']} m mode {t['mode']}")
    client.publish(topics.command(d), json.dumps({"cmd": "power_off"}))
print("SMOKE TEST PASSED")
