"""TDD regression & architecture tests for StepForge-ROS2 upgrades."""
import io
import json
import math
import time
import zipfile
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from stepforge import __version__
from stepforge.api import app as app_mod
from stepforge.api.store import Store, StoreError
from stepforge.core import meshes, model as robot, urdf as urdf_mod
from stepforge.core.package import build
from conftest import configure


def test_oblique_cylinder_eliminates_orthogonal_bloat():
    theta = np.linspace(0, 2 * math.pi, 64, endpoint=False)
    pts = np.array([[0.05 * math.cos(t), 0.05 * math.sin(t), z] for z in (-0.5, 0.5) for t in theta])
    c45 = math.cos(math.pi / 4)
    rot = np.array([[c45, 0.0, c45], [0.0, 1.0, 0.0], [-c45, 0.0, c45]])
    tilted = pts @ rot.T + np.array([0.2, -0.1, 0.4])

    fit = meshes.fit_cylinder(tilted)
    assert fit["radius"] == pytest.approx(0.05, abs=1e-4)
    assert fit["length"] == pytest.approx(1.0, abs=1e-4)
    assert fit["centre"] == pytest.approx([0.2, -0.1, 0.4], abs=1e-4)
    assert len(fit["rpy"]) == 3
    true_vol = math.pi * (0.05**2) * 1.0
    fit_vol = math.pi * (fit["radius"] ** 2) * fit["length"]
    assert fit_vol / true_vol < 1.02


def test_worker_concurrency_cap_returns_429(tmp_path):
    class FakeProc:
        def poll(self):
            return None

        def kill(self):
            pass

        def wait(self, timeout=None):
            pass

    store = Store(tmp_path, max_workers=1)
    key1, p1 = store.create("a.step", "medium")
    p1.write_text("dummy")
    store._workers[key1] = FakeProc()

    key2, p2 = store.create("b.step", "medium")
    p2.write_text("dummy")
    with pytest.raises(StoreError) as exc:
        store.analyse(key2, "medium")
    assert exc.value.status == 429


def test_sweep_cleans_stale_completed_and_abandoned_projects(tmp_path):
    store = Store(tmp_path, retention_days=7)
    old_done = tmp_path / "abcdef012345"
    old_done.mkdir()
    (old_done / "meta.json").write_text("{}")
    (old_done / "analysis.json").write_text("{}")
    stale_time = time.time() - (8 * 86400)
    for fp in (old_done / "analysis.json", old_done / "meta.json"):
        import os
        os.utime(fp, (stale_time, stale_time))
    os.utime(old_done, (stale_time, stale_time))

    fresh_done = tmp_path / "fedcba543210"
    fresh_done.mkdir()
    (fresh_done / "meta.json").write_text("{}")
    (fresh_done / "analysis.json").write_text("{}")

    store.sweep()
    assert not old_done.exists()
    assert fresh_done.exists()


def test_open_cascade_translator_names_are_filtered():
    from stepforge.cad.step_reader import _MEANINGLESS
    assert _MEANINGLESS.match("Open CASCADE STEP translator 7.9 1")
    assert _MEANINGLESS.match("NAUO12")
    assert not _MEANINGLESS.match("upper_arm_link")


def test_ros2_control_export_adds_hardware_and_controllers(client, demo, tmp_path):
    state = configure(client, demo)
    model = state["model"]
    model["ros2Control"] = True
    updated = client.put(f"/api/projects/{demo}/model", json=model).json()
    assert "<ros2_control " in updated["urdf"]
    assert "command_interface" in updated["urdf"]
    assert not [i for i in updated["issues"] if i["level"] == "error"]

    reply = client.get(f"/api/projects/{demo}/export")
    assert reply.status_code == 200
    zf = zipfile.ZipFile(io.BytesIO(reply.content))
    names = zf.namelist()
    assert "robot_description/config/controllers.yaml" in names
    pkg_xml = zf.read("robot_description/package.xml").decode("utf-8")
    assert "ros2_control" in pkg_xml and "ros2_controllers" in pkg_xml
    urdf_xml = zf.read("robot_description/urdf/robot.urdf").decode("utf-8")
    assert "<ros2_control " in urdf_xml


def test_health_rebranded_to_stepforge(client):
    res = client.get("/api/health")
    assert res.status_code == 200
    body = res.json()
    assert body["app"] == "stepforge" and body["version"] == __version__
