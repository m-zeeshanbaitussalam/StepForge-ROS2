"""The complete workflow in a real browser. Skipped when Playwright is not installed.

    pip install playwright && playwright install chromium
"""
import os
import socket
import subprocess
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

import pytest

playwright = pytest.importorskip("playwright.sync_api")
ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not (ROOT / "frontend" / "dist").exists(), reason="the interface is not built")


@pytest.fixture(scope="module")
def address(tmp_path_factory):
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    environment = {**os.environ, "STEPFORGE_DATA": str(tmp_path_factory.mktemp("ui"))}
    server = subprocess.Popen([sys.executable, "-m", "uvicorn", "stepforge.api.app:app", "--port", str(port),
                               "--log-level", "warning"], cwd=ROOT, env=environment)
    url = f"http://127.0.0.1:{port}"
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    for _ in range(100):
        try:
            opener.open(f"{url}/api/health", timeout=1)
            break
        except OSError:
            time.sleep(0.2)
    yield url
    server.terminate()
    server.wait(10)


@pytest.fixture()
def page(address):
    with playwright.sync_playwright() as p:
        browser = p.chromium.launch(args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1500, "height": 950})
        page.problems = []
        page.on("pageerror", lambda e: page.problems.append(str(e)))
        page.goto(address)
        yield page
        browser.close()


def test_whole_workflow(page, demo_bytes, tmp_path):
    expect = playwright.expect
    page.set_input_files("input[type=file]", {"name": "robot.sldasm", "mimeType": "a/b", "buffer": b"1"})
    expect(page.get_by_role("alert")).to_contain_text("not a STEP file")
    page.set_input_files("input[type=file]", {"name": "arm.step", "mimeType": "a/b", "buffer": demo_bytes})
    expect(page.locator(".flow")).to_contain_text("0 of 6 joints confirmed", timeout=60000)

    def link(name):
        page.locator(".rows .row", has=page.locator(f'.name:text-is("{name}")')).click()

    def limits(**values):
        for label, value in values.items():
            field = page.get_by_label(label.replace("_", " "), exact=True)
            field.fill(value)
            field.press("Enter")
            expect(field).to_have_value(value)

    # Half done: the joint has no limits yet, so the export explains what is missing.
    link("turret")
    page.get_by_role("button", name="Revolute").click()
    expect(page.locator(".checks")).to_contain_text("needs limits")
    page.get_by_role("button", name="Export package").click()
    expect(page.get_by_role("dialog")).to_contain_text("Fix these errors first")
    page.keyboard.press("Escape")
    link("turret")
    limits(Lower="-170", Upper="170", Max_torque="40", Max_speed="120")
    expect(page.locator(".flow")).to_contain_text("1 of 6 joints confirmed")
    expect(page.locator(".flow")).not_to_contain_text("error")

    # Open points are grouped, and can be solved in the dialog.
    page.get_by_role("button", name="Export package").click()
    dialog = page.get_by_role("dialog")
    expect(dialog).to_contain_text("5 joints are not confirmed")
    dialog.get_by_role("button", name="Confirm all as fixed").click()
    expect(dialog).not_to_contain_text("not confirmed")
    dialog.get_by_role("combobox").select_option(index=1)
    expect(dialog).to_contain_text("All points are solved")
    page.keyboard.press("Escape")
    page.get_by_label("ROS 2 version").select_option("jazzy")
    expect(page.locator(".flow")).to_contain_text("Checks passed")
    with page.expect_download() as download:
        page.get_by_role("button", name="URDF file").click()
    assert download.value.suggested_filename == "demo_arm_jazzy.urdf"
    assert Path(download.value.path()).read_text(encoding="utf-8").startswith("<?xml")
    with page.expect_download() as download:
        page.get_by_role("button", name="Export package").click()
    assert download.value.suggested_filename == "robot_description_jazzy.zip"
    download.value.save_as(tmp_path / "out.zip")
    urdf = zipfile.ZipFile(tmp_path / "out.zip").read("robot_description/urdf/robot.urdf").decode()
    assert urdf.count("<inertial>") == 7 and 'type="revolute"' in urdf and "ASSUMPTION" not in urdf

    page.get_by_role("button", name="Undo").click()  # the material, not the ROS 2 version
    expect(page.get_by_label("ROS 2 version")).to_have_value("jazzy")
    expect(page.locator(".checks")).to_contain_text("has no mass")
    assert page.problems == []
