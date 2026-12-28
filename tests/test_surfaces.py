"""Parts that are surfaces instead of solids, as in many downloaded motor models."""
import numpy as np
import pytest
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound

from stepforge.cad.geometry import close_surfaces, faces_of, mass_properties
from stepforge.core.meshes import convex_hull, mesh_body
from conftest import upload
from examples.make_demo_arm import Assembly, box, cylinder, place


def loose(faces):
    compound, builder = TopoDS_Compound(), BRep_Builder()
    builder.MakeCompound(compound)
    for face in faces:
        builder.Add(compound, face)
    return compound


def test_loose_faces_are_closed_only_when_they_enclose_a_volume():
    faces = faces_of(box(0, 10, 0, 20, 0, 30))
    assert mass_properties(close_surfaces(loose(faces)))["volume"] == pytest.approx(6000)
    assert close_surfaces(loose(faces[:-1])) is None
    nested = loose([*faces, *faces_of(box(2, 8, 2, 8, 2, 8))])
    assert close_surfaces(nested) is None  # a cavity or a second body: unknown


def test_mesh_body_matches_a_box():
    corners = np.array([[x, y, z] for x in (1, 3) for y in (0, 4) for z in (5, 11)], dtype=float)
    body = mesh_body(*convex_hull(corners))
    assert body["volume"] == pytest.approx(48)
    assert body["com"] == pytest.approx([2, 2, 8])
    assert body["unitInertia"] == pytest.approx(np.diag([48 / 12 * (16 + 36), 48 / 12 * (4 + 36), 48 / 12 * (4 + 16)]))


@pytest.fixture()
def robot(client, tmp_path):
    asm = Assembly()
    group = asm.group("robot")
    asm.put(group, asm.part("base", box(0, 100, 0, 100, 0, 10), (1, 0, 0)), "base-1")
    asm.put(group, asm.part("GA12 N20", loose(faces_of(box(0, 10, 0, 12, 0, 25))[:-1]), (0, 1, 0)), "GA12 N20.stp-1", place(z=10))
    path = tmp_path / "surface.step"
    asm.write(path)
    key, status = upload(client, "surface.step", path.read_bytes())
    assert status["state"] == "ready", status
    return key


def motor(state):
    return next(k for k in state["model"]["links"] if k["name"] == "GA12_N20")


def test_surface_part_gets_a_mass_only_with_consent(client, robot):
    state = client.get(f"/api/projects/{robot}").json()
    link = motor(state)
    part = link["components"][0]
    state["model"]["materials"] = {c["id"]: {"name": "Steel", "density": 7850} for c in state["components"]}
    state = client.put(f"/api/projects/{robot}/model", json=state["model"]).json()
    assert state["inertials"][link["id"]]["missing"] == "not_solid"
    base = next(k["id"] for k in state["model"]["links"] if k["name"] == "base")
    assert "missing" not in state["inertials"][base]

    state["model"]["estimated"] = [part]
    state = client.put(f"/api/projects/{robot}/model", json=state["model"]).json()
    assert state["inertials"][link["id"]]["mass"] == pytest.approx(7850 * 3e-6, rel=1e-4)
    assert "convex hull" in state["urdf"]
    # Merged into the base, the base keeps its mass.
    state = client.post(f"/api/projects/{robot}/operations",
                        json={"name": "absorb", "arguments": {"links": [link["id"]]}}).json()
    assert state["inertials"][base]["mass"] == pytest.approx(7850 * (1e-4 + 3e-6), rel=1e-4)


def test_measured_mass_works_for_surface_parts(client, robot):
    state = client.get(f"/api/projects/{robot}").json()
    motor(state)["mass"] = 0.01
    state = client.put(f"/api/projects/{robot}/model", json=state["model"]).json()
    body = state["inertials"][motor(state)["id"]]
    assert body["mass"] == pytest.approx(0.01) and "convex hull" in body["assumption"]
    assert body["inertia"][5] == pytest.approx(0.01 / 12 * (0.01**2 + 0.012**2), rel=1e-4)
    assert not [i for i in state["issues"] if i["level"] == "error"]
