"""Automated UI tests for the dashboard with Playwright (headless Chromium).

    pip install pytest playwright && python -m playwright install chromium
    set ROBOT_URL=http://192.168.10.16
    python -m pytest tools/test_dashboard_ui.py -v
"""
import os

import pytest

pw = pytest.importorskip("playwright.sync_api")
URL = os.environ.get("ROBOT_URL", "http://192.168.4.1").rstrip("/")


@pytest.fixture(scope="module")
def page():
    with pw.sync_playwright() as p:
        b = p.chromium.launch()
        pg = b.new_page(viewport={"width": 1366, "height": 900})
        try:
            pg.goto(URL, timeout=8000)
        except Exception:
            pytest.skip(f"robot not reachable at {URL}")
        pg.wait_for_timeout(1500)
        yield pg
        b.close()


def test_title_and_header(page):
    assert "Robot-01" in page.inner_text("body")


def test_live_pill(page):
    assert "live" in page.inner_text("body").lower()


def test_map_canvas_drawn(page):
    assert page.locator("canvas").count() >= 1


def test_stop_button(page):
    page.get_by_text("STOP", exact=False).first.click()
    page.wait_for_timeout(800)
    assert "STOP" in page.inner_text("body").upper()


def test_ready_button(page):
    page.get_by_text("Ready", exact=True).click()
    page.wait_for_timeout(800)
    assert "IDLE" in page.inner_text("body")


def test_console_command(page):
    box = page.get_by_placeholder("type a command", exact=False)
    box.fill("status")
    box.press("Enter")
    page.wait_for_timeout(1200)
    assert "status" in page.inner_text("body").lower()


def test_diagnosis_panel(page):
    assert "DIAGNOSIS" in page.inner_text("body").upper()


def test_mobile_layout_no_horizontal_scroll(page):
    page.set_viewport_size({"width": 412, "height": 900})
    page.wait_for_timeout(500)
    assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth + 1")
