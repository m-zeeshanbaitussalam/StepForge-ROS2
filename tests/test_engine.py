"""CAD engine against geometry with known answers."""
import math

import numpy as np
import pytest

from stepforge.cad.geometry import analytic_faces, mass_properties, tessellate
from stepforge.cad.step_reader import StepReadError, check_file
from conftest import upload
from examples.make_demo_arm import Assembly, box, cut, cylinder, place


def test_cylinder_mass_properties_match_formula():
    r, h = 20.0, 70.0
    props = mass_properties(cylinder((5, 0, 0), (0, 0, 1), r, h))
    volume = math.pi * r * r * h
    assert props["volume"] == pytest.approx(volume, rel=1e-9)
    assert props["com"] == pytest.approx([5, 0, h / 2])
    assert props["inertia"][2, 2] == pytest.approx(volume * r * r / 2, rel=1e-6)
    assert props["inertia"][0, 0] == pytest.approx(volume * (3 * r * r + h * h) / 12, rel=1e-6)


def test_mesh_is_closed_and_points_outwards():
    shape = cut(box(0, 40, 0, 30, 0, 20), cylinder((20, 15, -5), (0, 0, 1), 6, 40))
    points, faces = tessellate(shape, 54, "high")
    a, b, c = (points[faces[:, k]] for k in range(3))
    signed = np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6
    assert signed == pytest.approx(40 * 30 * 20 - math.pi * 36 * 20, rel=2e-3)


def test_holes_and_shafts_are_told_apart():
    shape = cut(cylinder((0, 0, 0), (0, 0, 1), 30, 20), cylinder((0, 0, -1), (0, 0, 1), 10, 40))
    found = {round(c["radius"]): c["hole"] for c in analytic_faces(shape)[0]}
    assert found == {30: False, 10: True}


@pytest.mark.parametrize("unit", ["MM", "INCH", "M"])
def test_units_names_and_nested_placement(client, tmp_path, unit):
    asm = Assembly()
    block = asm.part("Bras inférieur", box(0, 100, 0, 20, 0, 10), (1, 0, 0))
    inner, outer = asm.group("poignet"), asm.group("robot")
    quarter_turn_z = ((0, -1, 0), (1, 0, 0), (0, 0, 1))
    asm.put(inner, block, "Bras inférieur-1", place(x=50))
    asm.put(outer, inner, "poignet-1", place(z=500, rows=quarter_turn_z))
    asm.put(outer, block, "Bras inférieur-2", place(y=-300))
    path = tmp_path / "unit.stp"
    asm.write(path, unit)
    key, status = upload(client, "unit.stp", path.read_bytes())
    assert status["state"] == "ready", status
    state = client.get(f"/api/projects/{key}").json()
    boxes = {c["name"]: np.array(c["bbox"]) for c in state["components"]}
    # x=50..150 turned by 90 deg about Z becomes y=50..150 and x=-20..0
    assert boxes["Bras inférieur-1"] == pytest.approx(np.array([[-0.02, 0.05, 0.5], [0, 0.15, 0.51]]), abs=1e-6)
    assert boxes["Bras inférieur-2"] == pytest.approx(np.array([[0, -0.3, 0], [0.1, -0.28, 0.01]]), abs=1e-6)
    assert {k["name"] for k in state["model"]["links"]} == {"poignet", "Bras_inferieur_2"}


def test_bad_files_give_clear_errors(client, tmp_path, demo_bytes):
    for data, words in ((b"", "empty"), (b"hello", "not a STEP file"), (demo_bytes[: len(demo_bytes) // 2], "truncated")):
        path = tmp_path / "bad.step"
        path.write_bytes(data)
        with pytest.raises(StepReadError, match=words):
            check_file(path)
    _, status = upload(client, "cut.step", demo_bytes[:40000])
    assert status["state"] == "error" and "truncated" in status["message"]
    garbage = b"ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=NONSENSE(;\nENDSEC;\nEND-ISO-10303-21;\n"
    _, status = upload(client, "garbage.step", garbage)
    assert status["state"] == "error" and status["message"]
    assert client.post("/api/projects", params={"name": "part.sldprt"}, content=b"x").status_code == 415


def test_demo_contacts(client, demo):
    state = client.get(f"/api/projects/{demo}").json()
    name = {k["id"]: k["name"] for k in state["model"]["links"]}
    pairs = {frozenset((name[c["a"]], name[c["b"]])): c for c in state["connections"]}
    elbow = pairs[frozenset(("upper_arm", "forearm"))]
    assert elbow["kind"] == "one_axis"
    assert elbow["axes"][0]["origin"] == pytest.approx([0, 0, 0.425], abs=1e-6)
    assert elbow["axes"][0]["axis"] == pytest.approx([0, 1, 0], abs=1e-6)
    assert pairs[frozenset(("gripper_base", "finger_left"))]["kind"] == "parallel_axes"
    assert pairs[frozenset(("forearm", "gripper_base"))]["kind"] == "faces"


@pytest.mark.parametrize("mass,length,value,kernel,expected", [
    (".KILO.", "$", 7850.0, 0.00785, 7850.0),  # Autodesk style, prefix ignored by the kernel
    ("$", ".CENTI.", 2.7, 2.7, 2700.0),
    ("$", ".MILLI.", 0.0027, 2.7, 2700.0),
])
def test_density_units_come_from_the_file(tmp_path, mass, length, value, kernel, expected):
    from stepforge.cad.densities import Densities
    path = tmp_path / "d.step"
    path.write_text(f"""#1=MEASURE_REPRESENTATION_ITEM('density measure',POSITIVE_RATIO_MEASURE({value}),#2);
#2=DERIVED_UNIT((#3,#4));
#3=DERIVED_UNIT_ELEMENT(#5,1.);
#4=DERIVED_UNIT_ELEMENT(#6,-3.);
#5=(MASS_UNIT()NAMED_UNIT(*)SI_UNIT({mass},.GRAM.));
#6=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT({length},.METRE.));
""")
    assert Densities(path).resolve(kernel) == pytest.approx(expected)
    assert Densities(path).resolve(1.234) is None


def test_mesh_gap_is_a_true_distance():
    from stepforge.cad.contacts import _mesh_gap
    a = tessellate(box(0, 10, 0, 10, 0, 10), 17, "medium")
    for gap in (0.0, 0.3):
        b = tessellate(cylinder((15 + gap, 5, 5), (0, 0, 1), 5, 20), 25, "high")
        boxes = [np.array([p.min(0), p.max(0)]) for p, _ in (a, b)]
        assert _mesh_gap(*a, boxes[0], *b, boxes[1]) == pytest.approx(gap, abs=0.03)
