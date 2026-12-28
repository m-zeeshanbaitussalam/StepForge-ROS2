"""Model, URDF, validation and package."""
import io
import math
import re
import zipfile

import numpy as np
import pytest

from stepforge.core.math3d import matrix_to_rpy, rpy_to_matrix
from stepforge.core.meshes import convex_hull
from stepforge.core.validate import validate
from conftest import configure


def codes(state, level="error"):
    return [i["code"] for i in state["issues"] if i["level"] == level]


def get(client, key):
    return client.get(f"/api/projects/{key}").json()


def op(client, key, name, **arguments):
    return client.post(f"/api/projects/{key}/operations", json={"name": name, "arguments": arguments})


def link_id(state, name):
    return next(k["id"] for k in state["model"]["links"] if k["name"] == name)


def joint_to(state, name):
    return next(j for j in state["model"]["joints"] if j["child"] == link_id(state, name))


def test_rpy_round_trip():
    rng = np.random.default_rng(1)
    for rpy in [*rng.uniform(-3, 3, (200, 3)), [0.4, math.pi / 2, 0.2], [0, -math.pi / 2, 1]]:
        m = rpy_to_matrix(rpy)
        assert rpy_to_matrix(matrix_to_rpy(m)) == pytest.approx(m, abs=1e-7)


def test_nothing_is_invented(client, demo):
    state = get(client, demo)
    assert {j["type"] for j in state["model"]["joints"]} == {"fixed"}
    assert not any(j["confirmed"] for j in state["model"]["joints"])
    assert codes(state, "warning").count("unconfirmed") == 6
    assert state["urdf"].count("ASSUMPTION") == 7
    forearm = re.search(r'<link name="forearm">.*?</link>', state["urdf"], re.S).group(0)
    assert "<inertial>" not in forearm and "No inertial" in forearm


def test_moving_joints_need_axis_and_limits(client, demo):
    model = get(client, demo)["model"]
    model["joints"][0].update(type="revolute", confirmed=True)
    state = client.put(f"/api/projects/{demo}/model", json=model).json()
    assert {"axis_missing", "limit_missing"} <= set(codes(state))
    assert client.get(f"/api/projects/{demo}/export").status_code == 409


def load(client, key, tmp_path):
    reply = client.get(f"/api/projects/{key}/export")
    assert reply.status_code == 200, reply.text
    zipfile.ZipFile(io.BytesIO(reply.content)).extractall(tmp_path)
    import yourdfpy
    top = tmp_path / "robot_description"
    return top, yourdfpy.URDF.load(
        str(top / "urdf" / "robot.urdf"), build_collision_scene_graph=True, load_collision_meshes=True,
        filename_handler=lambda fname: fname.replace("package://robot_description", str(top)))


@pytest.mark.parametrize("fmt", ["dae", "stl"])
def test_exported_package_reproduces_the_assembly(client, demo, tmp_path, fmt):
    """An independent URDF loader must put every link where the CAD had it, and move it correctly."""
    state = configure(client, demo)
    state["model"]["visualFormat"] = fmt
    state = client.put(f"/api/projects/{demo}/model", json=state["model"]).json()
    assert codes(state) == [] and codes(state, "warning") == []
    top, robot = load(client, demo, tmp_path)
    for name in ("package.xml", "CMakeLists.txt", "README.md", "launch/display.launch.py", "rviz/display.rviz"):
        assert (top / name).stat().st_size > 0

    cad = np.array([c["bbox"] for c in state["components"]])
    lo, hi = robot.scene.bounds
    assert lo == pytest.approx(cad[:, 0].min(0), abs=2e-4)
    assert hi == pytest.approx(cad[:, 1].max(0), abs=2e-4)

    # Shoulder +90 deg about Y: the elbow goes from 250 mm above the shoulder to 250 mm in front of it.
    names = robot.actuated_joint_names
    q = np.zeros(len(names))
    q[names.index("upper_arm_joint")] = math.pi / 2
    robot.update_cfg(q)
    assert robot.get_transform("forearm")[:3, 3] == pytest.approx([0.25, 0, 0.175], abs=1e-6)
    q[:] = 0
    q[names.index("finger_left_joint")] = 0.02
    robot.update_cfg(q)
    assert robot.get_transform("finger_left")[:3, 3] == pytest.approx([0.235, 0.02, 0.425], abs=1e-6)


def test_inertia_matches_independent_mesh_integration(client, demo, tmp_path):
    configure(client, demo)
    _, robot = load(client, demo, tmp_path)
    import trimesh
    link = robot.link_map["upper_arm"]
    mesh = trimesh.load(tmp_path / "robot_description/meshes/upper_arm.dae", force="mesh")
    mesh.merge_vertices(merge_norm=True)
    assert mesh.is_watertight
    mesh.density = 2700
    mesh.apply_transform(link.visuals[0].origin)
    assert link.inertial.mass == pytest.approx(mesh.mass, rel=0.01)
    assert link.inertial.origin[:3, 3] == pytest.approx(mesh.center_mass, abs=3e-4)
    assert np.diag(link.inertial.inertia) == pytest.approx(np.diag(mesh.moment_inertia), rel=0.02)


def test_y_up_assembly_is_turned(client, demo):
    before = configure(client, demo)
    after = op(client, demo, "set_frame", up="y").json()
    old, new = joint_to(before, "forearm"), joint_to(after, "forearm")
    x, y, z = old["origin"]
    assert new["origin"] == pytest.approx([x, -z, y])
    x, y, z = old["axis"]
    assert new["axis"] == pytest.approx([x, -z, y])
    back = op(client, demo, "set_frame", up="z").json()
    assert back["urdf"] == before["urdf"]
    moved = op(client, demo, "set_frame", up="x", origin="base").json()
    root = [c for c in moved["components"] if c["id"] in moved["model"]["links"][0]["components"]]
    assert min(c["bbox"][0][2] for c in root) == pytest.approx(0, abs=1e-6)


def test_frame_choice_does_not_change_the_robot(client, demo, tmp_path):
    state = configure(client, demo)
    joint = joint_to(state, "forearm")
    joint["rpy"] = [0.3, -0.7, 1.1]  # any link frame orientation is allowed
    state = client.put(f"/api/projects/{demo}/model", json=state["model"]).json()
    _, robot = load(client, demo, tmp_path)
    cad = np.array([c["bbox"] for c in state["components"]])
    assert robot.scene.bounds[1] == pytest.approx(cad[:, 1].max(0), abs=2e-4)
    q = np.zeros(robot.num_actuated_joints)
    q[robot.actuated_joint_names.index("forearm_joint")] = math.pi / 2
    robot.update_cfg(q)  # forearm (along +X) turns about +Y and points down
    assert robot.get_transform("gripper_base")[:3, 3] == pytest.approx([0, 0, 0.215], abs=1e-6)


def test_change_of_base_keeps_axes(client, demo):
    configure(client, demo)
    state = op(client, demo, "set_root", link=link_id(get(client, demo), "forearm")).json()
    assert codes(state) == []
    joint = joint_to(state, "upper_arm")
    assert joint["parent"] == link_id(state, "forearm")
    assert joint["axis"] == pytest.approx([0, -1, 0]) and joint["type"] == "revolute"


def test_merge_move_and_loops(client, demo):
    state = configure(client, demo)
    refused = op(client, demo, "set_parent", link=link_id(state, "turret"), parent=link_id(state, "forearm"))
    assert refused.status_code == 422 and "loop" in refused.json()["detail"]
    state = op(client, demo, "merge", links=[link_id(state, "forearm"), link_id(state, "gripper_base")]).json()
    assert len(state["model"]["links"]) == 6 and codes(state) == []
    assert joint_to(state, "finger_left")["parent"] == link_id(state, "forearm")
    rod = next(c["id"] for c in state["components"] if c["name"] == "guide_rod-1")
    state = op(client, demo, "move", components=[rod], link=None).json()
    assert link_id(state, "guide_rod") and codes(state) == []
    state = op(client, demo, "regroup", mode="part").json()
    assert len(state["model"]["links"]) == 14 and codes(state) == []
    assert client.put(f"/api/projects/{demo}/restore", json=state["model"]).status_code == 200


def test_text_edits_reach_the_model(client, demo):
    state = configure(client, demo)
    text = state["urdf"].replace('lower="-1.5"', 'lower="-0.5"').replace(
        "</robot>", '  <gazebo reference="turret"><mu1>0.2</mu1></gazebo>\n</robot>')
    reply = client.put(f"/api/projects/{demo}/urdf", json={"text": text}).json()
    assert reply["onlyInText"] == [] and not reply["model"]["override"]
    assert joint_to(reply, "upper_arm")["limit"]["lower"] == -0.5
    assert "<mu1>0.2</mu1>" in reply["urdf"]
    # Moving a parent joint in the text carries the links behind it.
    text = reply["urdf"].replace('<origin xyz="0 0 0.095" rpy="0 0 0"/>', '<origin xyz="0 0 0.195" rpy="0 0 0"/>')
    reply = client.put(f"/api/projects/{demo}/urdf", json={"text": text}).json()
    assert joint_to(reply, "forearm")["origin"] == pytest.approx([0, 0, 0.525])


def test_text_the_model_cannot_express_is_kept(client, demo, tmp_path):
    state = configure(client, demo)
    text = state["urdf"].replace("</robot>", '  <link name="camera"/>\n  <joint name="camera_joint" type="fixed">'
                                 '<parent link="forearm"/><child link="camera"/></joint>\n</robot>')
    reply = client.put(f"/api/projects/{demo}/urdf", json={"text": text}).json()
    assert reply["model"]["override"] and "link camera" in reply["onlyInText"]
    _, robot = load(client, demo, tmp_path)
    assert "camera" in robot.link_map


def test_typed_inertial_follows_its_body(client, demo):
    state = configure(client, demo)
    link = next(k for k in state["model"]["links"] if k["name"] == "forearm")
    link["inertial"] = {"mass": 1.0, "com": [0.1, 0, 0], "inertia": [1e-3, 0, 0, 2e-3, 0, 2e-3]}
    state = client.put(f"/api/projects/{demo}/model", json=state["model"]).json()
    joint_to(state, "forearm")["origin"] = [0.05, 0, 0.425]
    state = client.put(f"/api/projects/{demo}/model", json=state["model"]).json()
    link = next(k for k in state["model"]["links"] if k["name"] == "forearm")
    assert link["inertial"]["com"] == pytest.approx([0.05, 0, 0])


def test_absorb_small_parts(client, demo):
    state = configure(client, demo)
    state = op(client, demo, "regroup", mode="part").json()
    small = [k["id"] for k in state["model"]["links"] if re.match("bolt|guide", k["name"])]
    state = op(client, demo, "absorb", links=small).json()
    assert len(state["model"]["links"]) == 14 - len(small) and codes(state) == []
    assert sum(len(k["components"]) for k in state["model"]["links"]) == 14


def test_hull_per_part(client, demo, tmp_path):
    state = configure(client, demo)
    state["model"]["links"][0]["collision"] = "hulls"
    client.put(f"/api/projects/{demo}/model", json=state["model"])
    _, robot = load(client, demo, tmp_path)
    assert len(robot.link_map["base_assembly"].collisions) == 6


def test_robot_is_put_on_the_ground_by_its_wheels(client, tmp_path):
    from conftest import upload
    from examples.make_demo_arm import Assembly, box, cylinder, place
    asm = Assembly()
    group = asm.group("rover")
    asm.put(group, asm.part("base", box(0, 100, 0, 60, 0, 40), (1, 0, 0)), "base-1", place(z=300))
    asm.put(group, asm.part("wheel", cylinder((0, 0, 0), (0, 1, 0), 20, 10), (0, 0, 0)), "wheel-1", place(50, 60, 305))
    asm.write(tmp_path / "rover.step")
    key, _ = upload(client, "rover.step", (tmp_path / "rover.step").read_bytes())
    joint = joint_to(get(client, key), "wheel")["origin"]
    state = op(client, key, "set_frame", origin="ground").json()
    boxes = {c["name"]: c["bbox"] for c in state["components"]}
    assert boxes["wheel-1"][0][2] == pytest.approx(0, abs=1e-4)
    assert boxes["base-1"][0] == pytest.approx([-0.05, -0.03, 0.015], abs=1e-4)
    assert joint_to(state, "wheel")["origin"] == pytest.approx([joint[0] - 0.05, joint[1] - 0.03, 0.02], abs=1e-4)


GOOD = """<robot name="r"><link name="a"/><link name="b"/><link name="c"/>
<joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
<joint name="k" type="fixed"><parent link="b"/><child link="c"/></joint></robot>"""


@pytest.mark.parametrize("old,new,code", [
    ("</robot>", "", "xml"),
    ('<link name="c"/>', '<link name="c"/><link name="c"/>', "duplicate_link"),
    ('name="k"', 'name="j"', "duplicate_joint"),
    ('<parent link="a"/>', '<parent link="zzz"/>', "unknown_parent"),
    ('<parent link="a"/>', '<parent link="c"/>', "loop"),
    ('<parent link="b"/><child link="c"/>', '<parent link="c"/><child link="b"/>', "two_parents"),
    ('<link name="a"/>', '<link name="a"/><link name="lost"/>', "disconnected"),
    ('type="fixed"', 'type="hinge"', "joint_type"),
    ('<link name="a"/>', '<link name="a"><visual><geometry><mesh filename="package://p/meshes/no.stl"/></geometry></visual></link>', "mesh_missing"),
    ('<link name="a"/>', '<link name="a"><visual><geometry><mesh filename="meshes/a.stl"/></geometry></visual></link>', "mesh_path"),
    ('<link name="a"/>', '<link name="a"><visual><geometry><mesh filename="package://q/meshes/a.stl"/></geometry></visual></link>', "mesh_package"),
    ('<link name="a"/>', '<link name="a"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="5"/></inertial></link>', "inertia"),
])
def test_validator_finds(old, new, code):
    assert not [i for i in validate(GOOD, {"a.stl"}, "p") if i["level"] == "error"]
    found = [i["code"] for i in validate(GOOD.replace(old, new, 1), {"a.stl"}, "p") if i["level"] == "error"]
    assert code in found


def test_hull_is_closed_and_contains_the_points():
    rng = np.random.default_rng(0)
    points = rng.normal(size=(20000, 3))
    points /= np.linalg.norm(points, axis=1)[:, None]
    vertices, faces = convex_hull(points)
    assert len(faces) <= 1300
    a, b, c = (vertices[faces[:, k]] for k in range(3))
    assert np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6 == pytest.approx(4 / 3 * math.pi, rel=0.03)
