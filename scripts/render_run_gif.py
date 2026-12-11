"""
Render a GIF from a recorded MQTT log of a live run (scripts/record_mqtt.py).

Draws what the ground station draws, without a browser: the search area,
the probability heat map, drone positions and trails, hidden and found
targets, and the mission event log. Used for the README GIF.

    python scripts/render_run_gif.py results/v0.2/live_run_kill_drone2.jsonl.gz docs/demo.gif
"""

import gzip
import io
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                     # noqa: E402
import numpy as np                                  # noqa: E402
from PIL import Image                               # noqa: E402

sys.path.insert(0, "src")
from swarmsearch.geo import LocalFrame              # noqa: E402

src, dst = sys.argv[1], sys.argv[2]
opener = gzip.open if src.endswith(".gz") else open
rows = [json.loads(line) for line in opener(src, "rt")]
start = next(json.loads(r["p"]) for r in rows if r["topic"] == "swarm/mission/start")
frame = LocalFrame(*start["polygon"][0])
loc = lambda ll: frame.to_local(ll[0], ll[1])       # noqa: E731
poly = np.array([loc(p) for p in start["polygon"] + start["polygon"][:1]])
targets = [loc(t) for t in start["targets"]]
seen = loc(start["last_seen"])
COLORS = {"drone1": "#4cc2ff", "drone2": "#ff8a3d", "drone3": "#b48cff", "drone4": "#5fe08a", "drone5": "#ffd84d"}

t_search = next(r["t"] for r in rows if r["topic"] == "swarm/mission/event" and "search started" in r["p"])
t_end = max(r["t"] for r in rows if r["topic"] == "swarm/mission/report" and len(r["p"]) > 2) + 4
t_begin = t_search - 8

pos, trail, grid, state, events, found, killed = {}, {}, None, {}, [], set(), set()
frames = []
it = iter(rows)
pending = next(it)
t = t_begin
# replay messages up to t, draw a frame every second
while t <= t_end:
    while pending and pending["t"] <= t:
        topic, p = pending["topic"], json.loads(pending["p"]) if pending["p"] else {}
        if topic.endswith("/telemetry") and p.get("lat"):
            xy = loc((p["lat"], p["lon"]))
            pos[p["id"]] = (xy, p.get("state"), p.get("alt", 0))
            if pending["t"] >= t_search - 2:
                trail.setdefault(p["id"], []).append(xy)
        elif topic == "swarm/mission/grid":
            grid = p
        elif topic == "swarm/mission/state":
            state = p
            for i, f in enumerate(p.get("found") or []):
                if f is not None:
                    found.add(i)
        elif topic == "swarm/mission/event":
            events.append(f"{p['t']:>4.0f} s  {p['text']}")
        elif topic.endswith("/fault") and p.get("type") == "kill":
            killed.add(topic.split("/")[2])
            events.append(f"{'':>4}    >> {topic.split('/')[2]} killed from the ground station")
        pending = next(it, None)

    fig = plt.figure(figsize=(9.6, 5.4), dpi=100, facecolor="#0f1419")
    ax = fig.add_axes([0.01, 0.03, 0.58, 0.94]); ax.set_facecolor("#0f1419")
    if grid:
        sw, ne = loc(grid["sw"]), loc(grid["ne"])
        c = np.array(grid["cells"], float).reshape(grid["ny"], grid["nx"])
        c[c < 0] = np.nan
        ax.imshow(c, origin="lower", extent=(sw[0], ne[0], sw[1], ne[1]), cmap="inferno", vmin=0, vmax=255, alpha=0.85)
    ax.plot(poly[:, 0], poly[:, 1], color="#4cc2ff", lw=1.5)
    ax.add_patch(plt.Circle(seen, start["sigma_m"], fill=False, ls="--", color="#ffffff", alpha=0.5))
    for i, (x, y) in enumerate(targets):
        ax.plot(x, y, marker="*" if i in found else "x", ms=16 if i in found else 9,
                color="#5fe08a" if i in found else "#ffffff", mec="black" if i in found else None)
    for d, pts in trail.items():
        a = np.array(pts)
        ax.plot(a[:, 0], a[:, 1], color=COLORS.get(d, "w"), lw=1.2, alpha=0.8)
    for d, (xy, st, alt) in pos.items():
        dead = st == "dead" or d in killed
        ax.plot(*xy, marker="X" if dead else "o", ms=11, color="#ff4d4d" if dead else COLORS.get(d, "w"), mec="black")
        ax.annotate(d + (" (killed)" if dead else ""), xy, xytext=(6, 6), textcoords="offset points", color="white", fontsize=8)
    pad = 40
    ax.set_xlim(poly[:, 0].min() - pad, poly[:, 0].max() + pad)
    ax.set_ylim(poly[:, 1].min() - pad, poly[:, 1].max() + pad)
    ax.set_aspect("equal"); ax.axis("off")

    side = fig.add_axes([0.61, 0.03, 0.38, 0.94]); side.axis("off")
    clock = max(0, t - t_search)
    side.text(0, 0.97, "SwarmSearch v0.2  live SITL run", color="white", fontsize=12, weight="bold", va="top")
    side.text(0, 0.90, f"phase  {state.get('phase', '-')}     search time  {clock:.0f} s", color="#cfd8dc", fontsize=10, va="top", family="monospace")
    side.text(0, 0.84, f"found  {len(found)}/{len(targets)}     area searched  {100 * state.get('coverage', 0):.0f}%",
              color="#cfd8dc", fontsize=10, va="top", family="monospace")
    side.text(0, 0.76, "\n".join(e[:52] for e in events[-11:]), color="#9fb3bf", fontsize=7.5, va="top", family="monospace")
    side.text(0, 0.02, "heat map = probability a target is there\nx hidden target   * found   dashed = last-seen spread",
              color="#7d8b93", fontsize=7.5, va="bottom")
    buf = io.BytesIO(); fig.savefig(buf, format="png", facecolor=fig.get_facecolor()); plt.close(fig)
    frames.append(Image.open(buf).convert("RGB"))
    t += 1.0

frames += [frames[-1]] * 10
# one shared 256-colour palette, built from frames across the run, so the
# small drone markers keep their colours next to the big heat map
sample = [frames[i] for i in np.linspace(0, len(frames) - 1, 6).astype(int)]
strip = Image.new("RGB", (sample[0].width, sample[0].height * len(sample)))
for i, f in enumerate(sample):
    strip.paste(f, (0, i * f.height))
palette = strip.quantize(colors=256, method=Image.Quantize.FASTOCTREE)
pal = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
pal[0].save(dst, save_all=True, append_images=pal[1:], duration=200, loop=0, optimize=True)
print(f"{dst}: {len(frames)} frames")
