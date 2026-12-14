"""
Record the README GIF from a real run in the web ground station.

Opens the ground station in headless Chromium (Playwright), loads the demo
scenario, starts a 4-drone search on the SITL drones, kills drone2 a few
seconds into the search, and screenshots the page every second until the
report appears. Frames are then stitched into a GIF; the boot/take-off part
is sped up so the GIF stays short.

Needs the stack running (docker compose up) and:
    pip install playwright pillow && playwright install --with-deps chromium

    python scripts/record_demo.py --out docs/demo.gif

One frame per second of real time; the GIF plays them at 4x (250 ms per
frame) and keeps only 1 frame in 5 before the search starts. The satellite
imagery only shows if this machine can reach server.arcgisonline.com.
"""

import argparse
import io
import time
from pathlib import Path

from PIL import Image
from playwright.sync_api import sync_playwright

p = argparse.ArgumentParser()
p.add_argument("--url", default="http://localhost:8080")
p.add_argument("--out", type=Path, default=Path("docs/demo.gif"))
p.add_argument("--planner", default="probability", choices=["probability", "sweep"])
p.add_argument("--kill-after", type=float, default=12, help="seconds into the search")
p.add_argument("--timeout", type=float, default=600)
args = p.parse_args()
args.out.parent.mkdir(parents=True, exist_ok=True)

frames: list[tuple[str, Image.Image]] = []   # (phase, frame)

with sync_playwright() as pw:
    browser = pw.chromium.launch()
    page = browser.new_page(viewport={"width": 1280, "height": 860})
    page.on("console", lambda m: print("console:", m.text) if m.type == "error" else None)
    page.goto(args.url)
    page.wait_for_function("document.getElementById('link').textContent.includes('online')", timeout=30000)
    page.wait_for_timeout(3000)            # let retained drone status arrive
    page.click("#demoBtn")
    page.click('#countSeg button[data-n="4"]')
    page.click(f'#plannerSeg button[data-p="{args.planner}"]')
    page.wait_for_timeout(4000)            # satellite tiles
    page.click("#goBtn")
    # Keep the live stats and drone cards in view for the search.
    page.eval_on_selector("#live", "e => e.scrollIntoView()")

    t0 = time.time()
    search_start = None
    killed = False
    report_seen = None
    while time.time() - t0 < args.timeout:
        tick = time.time()
        phase = page.inner_text("#phase").strip().lower()
        png = page.screenshot()
        frames.append((phase, Image.open(io.BytesIO(png)).convert("RGB")))
        if phase.startswith("search") and search_start is None:
            search_start = time.time()
            print(f"search started after {search_start - t0:.0f} s")
        if search_start and not killed and time.time() - search_start > args.kill_after:
            page.click('.drone:has(.name:text-is("drone2")) [data-f="kill"]')
            page.eval_on_selector("#live", "e => e.scrollIntoView()")
            killed = True
            print("killed drone2")
        # The report appears as soon as the search ends; wait until its
        # headless comparison has finished too, then hold a few seconds.
        if report_seen is None and page.is_visible("#report") and "headless runs..." not in page.inner_text("#report"):
            report_seen = time.time()
            print(f"report complete after {report_seen - t0:.0f} s")
            page.eval_on_selector("#report", "e => e.scrollIntoView()")
        if report_seen and time.time() - report_seen > 4:
            break
        time.sleep(max(0, 1 - (time.time() - tick)))
    browser.close()

# Speed up everything before the search starts (keep 1 frame in 5),
# keep every frame of the search, hold the last frame.
keep: list[Image.Image] = []
for i, (phase, im) in enumerate(frames):
    if phase not in ("starting", "booting", "taking off") or i % 5 == 0:
        keep.append(im.resize((960, 645), Image.LANCZOS))
keep += [keep[-1]] * 12        # hold the report
pal = [im.quantize(colors=192, method=Image.Quantize.MEDIANCUT) for im in keep]
pal[0].save(args.out, save_all=True, append_images=pal[1:], duration=250, loop=0, optimize=True)
keep[-1].save(args.out.with_suffix(".png"))
print(f"wrote {args.out} ({args.out.stat().st_size / 1e6:.1f} MB, {len(keep)} frames)")
