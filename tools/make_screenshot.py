"""Re-capture results/demo_screenshot.png from demo/index.html with headless Chrome.

The page is the source of truth for the image the README shows, so the picture cannot drift away
from the page it advertises - but only if this is run after a change to the page. Needs
google-chrome (or chromium) on PATH.
"""
import os
import shutil
import subprocess
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGE = os.path.join(ROOT, "demo", "index.html")
OUT = os.path.join(ROOT, "results", "demo_screenshot.png")
W, H = 1150, 1400

browser = next((p for p in (shutil.which(n) for n in ("google-chrome", "chromium", "chromium-browser")) if p), None)
if browser is None:
    raise SystemExit("no google-chrome or chromium on PATH")

with tempfile.TemporaryDirectory() as profile:
    subprocess.run([browser, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                    "--force-device-scale-factor=1", "--virtual-time-budget=5000",
                    "--window-size=%d,%d" % (W, H), "--screenshot=" + OUT,
                    "--user-data-dir=" + profile, "file://" + PAGE],
                   check=True, capture_output=True)

try:
    from PIL import Image
    im = Image.open(OUT).convert("RGB")
    w, h = im.size
    px = im.load()
    bg = px[2, 2]
    last = h - 1
    for y in range(h - 1, -1, -1):
        if any(sum(abs(a - b) for a, b in zip(px[x, y], bg)) > 12 for x in range(0, w, 7)):
            last = y
            break
    im.crop((0, 0, w, min(h, last + 25))).save(OUT)
except ImportError:
    print("PIL not installed: keeping the untrimmed capture")

print("wrote", OUT, os.path.getsize(OUT), "bytes")
