# Tests and CI

```bash
pip install -e ".[dev]"
pytest -q
```

GitHub Actions runs the unit tests and a short benchmark on every push, plus a
2-drone SITL smoke test in Docker (`.github/workflows/ci.yml`). A second
workflow (`.github/workflows/demo.yml`) runs the full stack with 4 drones,
drives the real ground station in headless Chromium, kills a drone mid-search,
and attaches a screen-recorded GIF to the run (`scripts/record_demo.py`).

## Smoke test without the browser

Power on two drones, take off, fly 60 m and check arrival:

```bash
docker compose up -d mosquitto drone1 drone2
pip install paho-mqtt
python scripts/smoke_swarm.py --drones 2
```

## Re-recording the demo GIF

Start the stack, then:

```bash
python scripts/record_demo.py --out docs/demo.gif
```
