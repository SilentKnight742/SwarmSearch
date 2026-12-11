"""Save every swarm/# MQTT message to a JSON-lines file: python scripts/record_mqtt.py run.jsonl"""
import json, sys, time, paho.mqtt.client as mqtt
out = open(sys.argv[1], "w")
def on(c, u, m):
    if not m.payload: return
    out.write(json.dumps({"t": time.time(), "topic": m.topic, "p": m.payload.decode()}) + "\n"); out.flush()
c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2); c.on_message = on
c.connect("localhost", 1883); c.subscribe("swarm/#"); c.loop_forever()
