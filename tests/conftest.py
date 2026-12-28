import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


@pytest.fixture(scope="session")
def client(tmp_path_factory):
    import os
    os.environ["STEPFORGE_DATA"] = str(tmp_path_factory.mktemp("data"))
    from fastapi.testclient import TestClient
    from stepforge.api.app import app
    return TestClient(app, base_url="http://127.0.0.1")


def upload(client, name, data, quality="medium"):
    reply = client.post("/api/projects", params={"name": name, "quality": quality}, content=data)
    assert reply.status_code == 200, reply.text
    key = reply.json()["id"]
    for _ in range(600):
        status = client.get(f"/api/projects/{key}/status").json()
        if status["state"] != "processing":
            return key, status
        time.sleep(0.1)
    raise AssertionError("processing did not finish")


@pytest.fixture(scope="session")
def demo_bytes(tmp_path_factory):
    target = tmp_path_factory.mktemp("step") / "demo.step"
    subprocess.run([sys.executable, "-m", "examples.make_demo_arm", str(target)], cwd=ROOT, check=True,
                   stdout=subprocess.DEVNULL)
    return target.read_bytes()


@pytest.fixture()
def demo(client, demo_bytes):
    key, status = upload(client, "demo_arm.STEP", demo_bytes)
    assert status["state"] == "ready", status
    return key


def configure(client, key):
    """The joint set-up a user would enter for the demo arm."""
    state = client.get(f"/api/projects/{key}").json()
    model = state["model"]
    name = {k["id"]: k["name"] for k in model["links"]}
    wanted = {
        "turret": ("revolute", [0, 0, 0.095], [0, 0, 1], (-3.0, 3.0, 40, 2)),
        "upper_arm": ("revolute", [0, 0, 0.175], [0, 1, 0], (-1.5, 1.5, 40, 2)),
        "forearm": ("revolute", [0, 0, 0.425], [0, 1, 0], (-2.0, 2.0, 20, 2)),
        "gripper_base": ("fixed", [0.21, 0, 0.425], None, None),
        "finger_left": ("prismatic", [0.235, 0, 0.425], [0, 1, 0], (0.0, 0.025, 10, 0.1)),
        "finger_right": ("prismatic", [0.235, 0, 0.425], [0, -1, 0], (0.0, 0.025, 10, 0.1)),
    }
    for joint in model["joints"]:
        kind, origin, axis, limit = wanted[name[joint["child"]]]
        joint.update(type=kind, origin=origin, axis=axis, confirmed=True)
        if limit:
            joint["limit"] = dict(zip(("lower", "upper", "effort", "velocity"), limit))
    forearm = next(c["id"] for c in state["components"] if c["name"] == "forearm-1")
    model["materials"][forearm] = {"name": "PLA", "density": 1240}
    model["rootConfirmed"] = True
    reply = client.put(f"/api/projects/{key}/model", json=model)
    assert reply.status_code == 200, reply.text
    return reply.json()
