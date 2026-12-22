"""The illustration set and offline export are deliverables in their own right."""

import shutil
import subprocess
from pathlib import Path

import pytest
from PIL import Image

from spiderpig.easel.render import CHROME_ARGS, OUT, PLATES, ROOT, open_page
from spiderpig.easel.scene import write

pytestmark = pytest.mark.construction


def test_published_plates() -> None:
    assert {p.stem for p in OUT.glob("*.webp")} == set(PLATES)
    for name in PLATES:
        path = OUT / f"{name}.webp"
        assert path.stat().st_size < 250_000
        with Image.open(path) as image:
            assert image.width == 1600
            assert image.format == "WEBP"
            image.verify()


@pytest.mark.slow
def test_offline_viewer(tmp_path: Path) -> None:
    from playwright.sync_api import sync_playwright

    viewer = ROOT / "viewer"
    chrome = shutil.which("google-chrome")
    if not chrome or not (viewer / "node_modules/vite").is_dir():
        pytest.skip("needs Google Chrome and the viewer dependencies")
    data = tmp_path / "easel.json"
    html = tmp_path / "easel.html"
    write(data)
    subprocess.run(["node", "easel-export.mjs", data, html], check=True, cwd=viewer)
    data.unlink()
    assert list(tmp_path.iterdir()) == [html]
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=chrome, args=CHROME_ARGS)
        page = browser.new_page(
            offline=True,
            reduced_motion="reduce",
            has_touch=True,
            viewport={"width": 390, "height": 844},
        )
        requests: list[str] = []
        page.on("request", lambda r: requests.append(r.url))
        open_page(page, html)
        assert page.locator("canvas").is_visible()
        assert page.evaluate("document.documentElement.scrollWidth") == 390
        for button in page.locator("#sizes button").all():
            button.tap()
            assert button.get_attribute("aria-pressed") == "true"
        page.tap('[data-mode="fold"]')
        page.tap("#prev")
        assert page.locator("#value").text_content() == "99%"
        page.tap('[data-mode="build"]')
        page.tap("#next")
        assert page.locator("#value").text_content() == "2/15"
        assert requests == [html.as_uri()]
        browser.close()
