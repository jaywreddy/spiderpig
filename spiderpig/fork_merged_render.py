"""Shoot the merged Fork's render plates from the offline viewer file.

Opens ``build/fork/assembly.html`` (``mise run fork-page``) in Chrome through Playwright,
network off, once per plate and theme with ``?plate=<id>&theme=<light|dark>``. The page
(viewer/src/fork/plate.ts) lays the plate out at a fixed size, renders it in its studio
(soft accumulated shadows, finished plywood and steel) and sets ``body[data-plate]`` to
``ready``. This script only waits, screenshots the ``.plate`` element and writes WebP:

    <out>/<plate>.webp          light, 2400 px wide at the default --scale 1.5
    <out>/<plate>-dark.webp     dark
    <thumbs>/<plate>[-dark].png 720 px, for review

A page error, a plate that reports ``error`` or never reports, or (with ``--strict``) a
plate standing in an earlier step for one the scene lacks, exits nonzero. Nothing is
drawn here: every pixel comes from the viewer and the scene data inlined in the file.
The contract: build/fork/merged/render.md.

    uv run python -m spiderpig.fork_merged_render [--plates hero,drive] [--theme light]
"""

from __future__ import annotations

import argparse
import sys
import time
from io import BytesIO
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from playwright.sync_api import ViewportSize

PLATES = ("hero", "rest", "pour", "swing", "drive", "kit", "packed", "setup")
THEMES = ("light", "dark")
ROOT = Path(__file__).resolve().parent.parent
HTML = ROOT / "build/fork/assembly.html"
OUT = ROOT / "docs/agentlib/pourer/forms/merged"
THUMBS = ROOT / "build/fork/merged/render/thumbs"
# As tests/e2e/conftest.py: the GPU through ANGLE/EGL, and no keyring wait at start-up.
CHROME_ARGS = ["--use-angle=gl-egl", "--enable-gpu", "--ignore-gpu-blocklist",
               "--password-store=basic", "--use-mock-keychain"]
VIEWPORT: ViewportSize = {"width": 1600, "height": 1067}


def name(plate: str, theme: str) -> str:
    return plate if theme == "light" else f"{plate}-{theme}"


def shoot(page, html: Path, plate: str, theme: str, samples: int, timeout_s: float,
          view_dir: str = ""):
    """Return the image, provisional flag and the identifier of its embedded geometry."""
    errors: list[str] = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
    url = f"{html.as_uri()}?plate={plate}&theme={theme}&samples={samples}"
    if view_dir:
        url += f"&dir={view_dir}"
    page.goto(url)
    page.wait_for_function(
        "() => ['ready', 'error'].includes(document.body.dataset.plate)", timeout=timeout_s * 1000)
    state = page.evaluate("() => document.body.dataset.plate")
    if state != "ready" or errors:
        status = page.evaluate("() => document.getElementById('status')?.textContent || ''")
        raise RuntimeError(f"{plate} ({theme}): {state}; {status}; {errors}")
    provisional = page.locator(".plate-foot .prov").count() > 0
    tag = page.evaluate("""() => {
        const tag = JSON.parse(document.getElementById('fork-data').textContent).source.geometry;
        if (!tag) throw new Error('Missing geometry revision in offline scene');
        const label = document.querySelector('.plate-foot > :last-child');
        label.textContent = 'Fork ' + tag + '   ·   ' + label.textContent;
        return tag;
    }""")
    png = page.locator(".plate").screenshot(type="png", animations="disabled")
    return png, provisional, tag


def save(png: bytes, out: Path, thumbs: Path | None, stem: str,
         quality: int, tag: str = "") -> tuple[Path, tuple[int, int]]:
    from PIL import Image

    im = Image.open(BytesIO(png)).convert("RGB")
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{stem}.webp"
    exif = Image.Exif()
    exif[270] = f"Fork {tag}"
    im.save(path, "WEBP", quality=quality, method=6, exif=exif)
    if thumbs is not None:
        thumbs.mkdir(parents=True, exist_ok=True)
        t = im.copy()
        t.thumbnail((720, 720), Image.Resampling.LANCZOS)
        t.save(thumbs / f"{stem}.png", optimize=True)
    return path, im.size


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("--html", type=Path, default=HTML,
                    help="the offline viewer (mise run fork-page)")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--thumbs", type=Path, default=THUMBS,
                    help="720 px PNGs for review ('' for none)")
    ap.add_argument("--plates", default=",".join(PLATES),
                    help="comma-separated: " + ", ".join(PLATES))
    ap.add_argument("--theme", choices=(*THEMES, "both"), default="both")
    ap.add_argument("--samples", type=int, default=128, help="frames averaged per view")
    ap.add_argument("--scale", type=float, default=1.5, help="device pixels per CSS pixel")
    ap.add_argument("--quality", type=int, default=90)
    ap.add_argument("--timeout", type=float, default=90, help="seconds per plate attempt")
    ap.add_argument("--dir", default="", help="x,y,z camera direction override (tuning only)")
    ap.add_argument("--strict", action="store_true",
                    help="fail on a provisional plate (a scene step missing)")
    args = ap.parse_args(argv)

    plates = [p.strip() for p in args.plates.split(",") if p.strip()]
    bad = [p for p in plates if p not in (*PLATES, "limiter")]
    if bad:
        ap.error(f"unknown plate(s): {', '.join(bad)}")
    themes = THEMES if args.theme == "both" else (args.theme,)
    html = args.html.resolve()
    if not html.is_file():
        print(f"{html}: missing; run `mise run fork-page` first", file=sys.stderr)
        return 2
    thumbs = args.thumbs if str(args.thumbs) else None

    from playwright.sync_api import sync_playwright

    failed, provisional = [], []
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", args=CHROME_ARGS)
        try:
            for plate in plates:
                for theme in themes:
                    t0 = time.monotonic()
                    stem = name(plate, theme)
                    png = prov = None
                    tag = ""
                    for attempt in (1, 2):   # one retry: a GPU stall on a busy VM is transient
                        ctx = browser.new_context(viewport=VIEWPORT, device_scale_factor=args.scale,
                                                  reduced_motion="reduce", offline=True,
                                                  color_scheme=theme)
                        try:
                            png, prov, tag = shoot(ctx.new_page(), html, plate, theme,
                                                   args.samples, args.timeout, args.dir)
                        except Exception as e:  # noqa: BLE001 - report every plate, then fail
                            print(f"{'FAIL' if attempt == 2 else 'retry'} {stem}: {e}", flush=True)
                        finally:
                            ctx.close()
                        if png is not None:
                            break
                    if png is None:
                        failed.append(stem)
                        continue
                    path, size = save(png, args.out, thumbs, stem, args.quality, tag)
                    if prov:
                        provisional.append(stem)
                    print(f"{path.relative_to(ROOT) if path.is_relative_to(ROOT) else path}  "
                          f"{size[0]}x{size[1]}  {path.stat().st_size / 1e3:.0f} kB  "
                          f"{time.monotonic() - t0:.1f} s{'  PROVISIONAL' if prov else ''}",
                          flush=True)
        finally:
            browser.close()
    if provisional:
        print(f"provisional (scene steps missing): {', '.join(provisional)}", flush=True)
    if failed or (args.strict and provisional):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
