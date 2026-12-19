"""Smoke test the comparison in the packaged viewer."""

import pytest
from playwright.sync_api import Page, expect

pytestmark = pytest.mark.e2e


def test_switch_while_holding_pose(page: Page, viewer_server: str):
    errors = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.goto(f"{viewer_server}/forms.html?design=relay&theta=12")
    expect(page.locator("#v-name")).to_have_text("Relay", timeout=30000)
    page.locator("#joints").check()
    page.locator("#show-bottle").uncheck()
    for key in ("Orbit", "Crescent", "Pantograph", "Panel", "Relay"):
        page.locator(f'[data-key="{key.lower()}"]').click()
        expect(page.locator("#v-name")).to_have_text(key)
        assert float(page.locator("#theta").input_value()) == 12
        expect(page.locator("#show-bottle")).not_to_be_checked()
        expect(page.locator(".joint-label").first).to_be_visible()
    page.locator('[data-view="side"]').click()
    page.locator("#play").click()
    page.wait_for_function("Number(document.querySelector('#theta').value) > 12")
    page.locator("#play").click()
    assert not errors


def test_settings_and_pack(page: Page, viewer_server: str):
    errors = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.goto(f"{viewer_server}/forms.html?design=reed&theta=16")
    expect(page.locator("#v-name")).to_have_text("Reed", timeout=30000)
    page.locator("#ghost-bottle").check()
    for size, heel in [("standard", "302.5"), ("magnum", "358"), ("jeroboam", "472"),
                       ("imperial", "495"), ("methuselah", "573")]:
        page.locator(f'[data-size="{size}"]').click()
        expect(page.locator("#readout")).to_contain_text(f"{heel} mm")
        assert float(page.locator("#theta").input_value()) == 16
    page.locator('[data-mode="packed"]').click()
    expect(page.locator("#spread")).to_be_visible()
    page.locator("#spread").fill("65")
    page.locator('[data-key="loop"]').click()
    expect(page.locator("#pack-size")).to_contain_text("757")
    page.locator('[data-mode="assembled"]').click()
    expect(page.locator("#ghost-bottle")).to_be_checked()
    assert not errors
