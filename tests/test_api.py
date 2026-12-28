"""The server must survive bad input and refuse other websites."""
import copy
import io
import zipfile

import pytest

from stepforge.core.model import clean_name
from conftest import configure


@pytest.mark.parametrize("change", [
    lambda m: m.update(links=5),
    lambda m: m.update(maintainer=[1]),
    lambda m: m.update(materials={"c0": "steel"}),
    lambda m: m["joints"][0].update(limit="wide"),
    lambda m: m["joints"][0].pop("origin"),
])
def test_bad_models_are_refused(client, demo, change):
    before = client.get(f"/api/projects/{demo}").json()
    model = copy.deepcopy(before["model"])
    change(model)
    reply = client.put(f"/api/projects/{demo}/model", json=model)
    assert reply.status_code == 422 and reply.json()["detail"]
    assert client.get(f"/api/projects/{demo}").json() == before


def test_a_bad_undo_cannot_break_the_project(client, demo):
    before = client.get(f"/api/projects/{demo}").json()
    for change in ({"extras": ["<broken"]}, {"frame": {"up": "q", "origin": [0, 0, 0]}}, {"joints": 3}):
        assert client.put(f"/api/projects/{demo}/restore", json={**before["model"], **change}).status_code == 422
    assert client.get(f"/api/projects/{demo}").json() == before


def test_text_without_names_is_kept_and_reported(client, demo):
    text = client.get(f"/api/projects/{demo}").json()["urdf"].replace('<joint name="turret_joint" ', "<joint ")
    state = client.put(f"/api/projects/{demo}/urdf", json={"text": text}).json()
    assert state["model"]["override"] and "joint_name" in [i["code"] for i in state["issues"]]


def test_other_websites_are_refused(client):
    assert client.post("/api/sample", headers={"origin": "https://example.com"}).status_code == 403
    assert client.get("/api/projects", headers={"host": "example.com"}).status_code == 400
    assert client.get("/api/health", headers={"origin": "http://127.0.0.1:8000"}).json()["app"] == "stepforge"


@pytest.mark.parametrize("name,clean", [
    ("HC_SR04_UltraSonic_Sensor.step-1", "HC_SR04_UltraSonic_Sensor"), ("GA12-N20.stp-2", "GA12-N20-2"),
    ("arm:1", "arm"), ("footstep-1", "footstep"), ("step", "step"), ("motor step", "motor"),
])
def test_names_lose_their_file_endings(name, clean):
    assert clean_name(name) == clean


def test_package_follows_the_ros_version(client, demo):
    model = configure(client, demo)["model"]
    packages = {}
    for distro in ("humble", "jazzy"):
        model["distro"] = distro
        assert client.put(f"/api/projects/{demo}/model", json=model).json()["model"]["distro"] == distro
        reply = client.get(f"/api/projects/{demo}/export")
        assert f"robot_description_{distro}.zip" in reply.headers["content-disposition"]
        archive = zipfile.ZipFile(io.BytesIO(reply.content))
        packages[distro] = {n: archive.read(n).decode("utf-8", "ignore") for n in archive.namelist()}
        launch = packages[distro]["robot_description/launch/gazebo.launch.py"]
        compile(launch, "gazebo.launch.py", "exec")
        assert ("IGN_GAZEBO_RESOURCE_PATH" in launch) == (distro == "humble")
        assert f"/opt/ros/{distro}/" in packages[distro]["robot_description/README.md"]
    urdf = "robot_description/urdf/robot.urdf"
    assert packages["humble"][urdf] == packages["jazzy"][urdf]


def test_gazebo_launch_needs_every_mass(client, demo):
    def files():
        model = client.get(f"/api/projects/{demo}/export")
        archive = zipfile.ZipFile(io.BytesIO(model.content))
        return {n.split("/", 1)[1]: archive.read(n).decode("utf-8", "ignore") for n in archive.namelist()}

    before = files()
    assert "launch/gazebo.launch.py" not in before and "ros_gz_sim" not in before["package.xml"]
    state = configure(client, demo)
    state["model"]["license"] = "MIT"
    client.put(f"/api/projects/{demo}/model", json=state["model"])
    after = files()
    compile(after["launch/gazebo.launch.py"], "gazebo.launch.py", "exec")
    assert "ros_gz_sim" in after["package.xml"] and "<license>MIT</license>" in after["package.xml"]


def test_ros_version_keeps_hand_written_text(client, demo):
    state = configure(client, demo)
    text = state["urdf"].replace("</robot>", '  <link name="camera"/>\n  <joint name="camera_joint" type="fixed">'
                                 '<parent link="forearm"/><child link="camera"/></joint>\n</robot>')
    model = client.put(f"/api/projects/{demo}/urdf", json={"text": text}).json()["model"]
    model["distro"] = "jazzy"
    state = client.put(f"/api/projects/{demo}/model", json=model).json()
    assert state["model"]["distro"] == "jazzy" and state["urdf"] == text
    model["joints"][0]["type"] = "fixed"
    assert "camera" not in client.put(f"/api/projects/{demo}/model", json=model).json()["urdf"]
