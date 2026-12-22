"""Photograph the same offline Easel page that opens on a phone."""

from __future__ import annotations

import argparse
from io import BytesIO
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from playwright.sync_api import Page

ROOT = Path(__file__).resolve().parents[2]
HTML = ROOT / "build/easel/easel.html"
OUT = ROOT / "docs/agentlib/pourer/easel"
PLATES = (
    "hero",
    "rest",
    "level",
    "drive",
    "left",
    "folded",
    "exploded",
    *(f"step-{i:02}" for i in range(1, 16)),
)
CHROME_ARGS = ["--use-angle=gl-egl", "--enable-gpu", "--ignore-gpu-blocklist"]


def open_page(page: Page, html: Path, query: str = "") -> None:
    """Fail even on attempted remote requests, including a missing embedded scene."""
    errors: list[str] = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.on(
        "request",
        lambda request: errors.append(request.url) if not request.url.startswith("file:") else None,
    )
    page.goto(html.resolve().as_uri() + query)
    page.wait_for_selector("body[data-state]", state="attached", timeout=60_000)
    if page.locator("body").get_attribute("data-state") != "ready" or errors:
        raise RuntimeError(f"{page.locator('#status').text_content()} {errors}")


def shoot(page: Page, html: Path, name: str, out: Path, samples: int) -> Path:
    """Preserve the paper background under the studio's transparent shadow layer."""
    from PIL import Image

    open_page(page, html, f"?plate={name}&samples={samples}")
    png = page.locator("canvas").screenshot()
    image = Image.open(BytesIO(png)).convert("RGB")
    path = out / f"{name}.webp"
    for quality in (91, 86, 80, 74):
        image.save(path, "WEBP", quality=quality)
        if path.stat().st_size < 250_000:
            break
    return path


def main() -> None:
    from playwright.sync_api import sync_playwright

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--html", type=Path, default=HTML)
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--plates", nargs="+", choices=(*PLATES, "horn"), default=PLATES)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="chrome", args=CHROME_ARGS)
        try:
            for name in args.plates:
                page = browser.new_page(offline=True, viewport={"width": 1600, "height": 1360})
                path = shoot(page, args.html, name, args.out, args.samples)
                page.close()
                print(f"{path.name} ({path.stat().st_size:,} bytes)", flush=True)
        finally:
            browser.close()


if __name__ == "__main__":
    main()
