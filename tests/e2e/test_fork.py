"""Exercise the linked field and bottle views with their generated data."""

import pytest
from playwright.sync_api import Page, expect

pytestmark = pytest.mark.e2e


def test_merged_fork_field_sequence(page: Page, viewer_server: str):
    errors = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.emulate_media(reduced_motion="reduce")
    page.goto(f"{viewer_server}/fork.html")
    expect(page.locator("#steps button")).to_have_count(17, timeout=30000)
    for key in ("hero", "rest", "pour", "drive", "kit", "packed",
                *(f"step{i}" for i in range(1, 12))):
        button = page.locator(f'[data-name="{key}"]')
        button.click()
        expect(button).to_have_attribute("aria-current", "step")
        expect(page.locator("#step-title")).to_have_text(button.locator(".name").inner_text())
    assert not errors


def test_fork_steps_and_travel_settings(page: Page, viewer_server: str):
    errors = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.emulate_media(reduced_motion="reduce")
    page.goto(f"{viewer_server}/fork.html?design=travel")
    expect(page.locator("#steps button")).to_have_count(10, timeout=30000)
    page.locator('[data-name="wrap"]').click()
    expect(page.locator("#step-title")).to_have_text("Make two bundles")
    page.locator("#next").click()
    expect(page.locator("#step-title")).to_have_text("Lay both halves flat")
    page.locator('[data-name="lid"]').click()
    expect(page.locator("#next")).to_be_disabled()
    expect(page.locator("#case-dims")).to_contain_text("750 × 850 × 320")
    page.get_by_text("Five bottle settings").click()
    expect(page.locator("#v-name")).to_have_text("Fork Travel", timeout=30000)
    page.locator("#ghost-bottle").check()
    for name in ["standard", "magnum", "jeroboam", "imperial", "methuselah"]:
        page.locator(f'[data-size="{name}"]').click()
        expect(page.locator("#readout")).to_contain_text("61 /")
        for tilt in ("-50", "30"):
            page.locator("#theta").fill(tilt)
            expect(page.locator("#theta")).to_have_value(tilt)
    assert not errors
