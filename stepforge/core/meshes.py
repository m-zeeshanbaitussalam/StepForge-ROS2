"""Link meshes: merge components, build hulls, write STL and COLLADA.

All meshes are in metres and in the robot frame. The URDF visual origin places
them in the link frame, so moving a joint never requires new meshes.
"""
from __future__ import annotations

import struct
from xml.sax.saxutils import escape

import numpy as np

from .math3d import matrix_to_rpy
from .scene import Scene

DEFAULT_COLOR = [0.75, 0.77, 0.80]
MAX_HULL_FACES = 1200


def link_mesh(scene: Scene, model: dict, link: dict) -> tuple[np.ndarray, np.ndarray]:
    vertices, triangles, offset = [], [], 0
    for component in link["components"]:
        points, faces = scene.placed(component, model["frame"])
        vertices.append(points)
        triangles.append(faces + offset)
        offset += len(points)
    return np.concatenate(vertices), np.concatenate(triangles)


def link_box(scene: Scene, model: dict, link: dict) -> np.ndarray:
    boxes = np.array([scene.box(c, model["frame"]) for c in link["components"]])
    return np.array([boxes[:, 0].min(0), boxes[:, 1].max(0)])


def link_color(scene: Scene, link: dict) -> list[float]:
    """Colour of the bulkiest component."""
    def size(key):
        part = scene.parts[scene.components[key]["part"]]
        return part["volume"] or 0.0
    return scene.components[max(link["components"], key=size)]["color"] or DEFAULT_COLOR


def convex_hull(points: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    """Convex hull with outward triangles, or None for flat shapes."""
    from scipy.spatial import ConvexHull, QhullError

    points = np.unique(np.round(points, 7), axis=0)
    try:
        hull = ConvexHull(points)
        if len(hull.simplices) > MAX_HULL_FACES:
            # Keep the extreme points in evenly spread directions.
            count = MAX_HULL_FACES // 3
            k = np.arange(count) + 0.5
            phi, theta = np.arccos(1 - 2 * k / count), np.pi * (1 + 5**0.5) * k
            directions = np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], 1)
            directions = np.concatenate([directions, np.eye(3), -np.eye(3)])
            corners = points[hull.vertices]
            points = corners[np.unique(np.argmax(directions @ corners.T, axis=1))]
            hull = ConvexHull(points)
    except (QhullError, ValueError):
        return None
    faces = hull.simplices.copy()
    a, b, c = (points[faces[:, k]] for k in range(3))
    inward = np.einsum("ij,ij->i", np.cross(b - a, c - a), hull.equations[:, :3]) < 0
    faces[inward] = faces[inward][:, ::-1]
    used, flat = np.unique(faces, return_inverse=True)
    return points[used], flat.reshape(-1, 3)


def mesh_body(vertices: np.ndarray, triangles: np.ndarray) -> dict:
    """Volume, centre and inertia about the centre of a closed mesh with density 1."""
    origin = vertices.mean(0)  # integrate close to the body to keep the numbers accurate
    a, b, c = (vertices[triangles[:, k]] - origin for k in range(3))
    six = np.einsum("ij,ij->i", a, np.cross(b, c))
    volume = six.sum() / 6
    centre = (six[:, None] * (a + b + c)).sum(0) / 24 / volume
    total = a + b + c
    second = sum(np.einsum("i,ij,ik->jk", six, v, v) for v in (a, b, c, total)) / 120
    second = second - volume * np.outer(centre, centre)
    return {"volume": float(volume), "com": centre + origin, "unitInertia": np.trace(second) * np.eye(3) - second}


def _candidate_frames(points: np.ndarray) -> list[np.ndarray]:
    """Candidate orthonormal frames (column 2 = cylinder axis) across world and PCA axes."""
    frames: list[np.ndarray] = [
        np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]),  # X axis (rpy=[0, pi/2, 0])
        np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]),  # Y axis (rpy=[-pi/2, 0, 0])
        np.eye(3),  # Z axis (rpy=[0, 0, 0])
    ]
    centered = points - points.mean(0)
    if len(centered) >= 3:
        cov = centered.T @ centered
        _, eig_vecs = np.linalg.eigh(cov)
        for col in range(3):
            w = eig_vecs[:, col]
            norm = float(np.linalg.norm(w))
            if norm < 1e-9:
                continue
            w = w / norm
            ref = np.array([1.0, 0.0, 0.0]) if abs(w[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
            u = np.cross(ref, w)
            u /= float(np.linalg.norm(u))
            v = np.cross(w, u)
            frames.append(np.column_stack([u, v, w]))
    return frames


def fit_cylinder(points: np.ndarray) -> dict:
    """Smallest enclosing oriented cylinder across world and PCA principal axes."""
    best = None
    for idx, frame in enumerate(_candidate_frames(points)):
        proj = points @ frame
        w_lo, w_hi = float(proj[:, 2].min()), float(proj[:, 2].max())
        length = w_hi - w_lo
        cz = 0.5 * (w_lo + w_hi)
        uv = proj[:, :2]
        c_mid = 0.5 * (uv.min(0) + uv.max(0))
        c_mean = uv.mean(0)
        best_uv = min((c_mid, c_mean), key=lambda c: float(np.linalg.norm(uv - c, axis=1).max()))
        radius = float(np.linalg.norm(uv - best_uv, axis=1).max())
        vol = radius**2 * max(length, 1e-12)
        if best is None or vol < best["radius"] ** 2 * max(best["length"], 1e-12) * (1.0 - 1e-9):
            centre = frame @ np.array([float(best_uv[0]), float(best_uv[1]), cz])
            best = {
                "axis": idx if idx < 3 else 2,
                "rpy": matrix_to_rpy(frame),
                "radius": radius,
                "length": length,
                "centre": centre,
            }
    return best


def write_stl(vertices: np.ndarray, triangles: np.ndarray) -> bytes:
    corners = vertices[triangles].astype("<f4")
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, lengths, out=np.zeros_like(normals), where=lengths > 0)
    record = np.zeros(len(triangles), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    record["n"], record["v"] = normals, corners
    # The header must not start with "solid": some readers would take the file for ASCII.
    return b"binary STL, unit: metre".ljust(80, b"\0") + struct.pack("<I", len(triangles)) + record.tobytes()


def _smooth_normals(vertices, triangles):
    a, b, c = (vertices[triangles[:, k]] for k in range(3))
    face = np.cross(b - a, c - a)
    out = np.zeros_like(vertices)
    for k in range(3):
        np.add.at(out, triangles[:, k], face)
    lengths = np.linalg.norm(out, axis=1, keepdims=True)
    return np.divide(out, lengths, out=np.zeros_like(out), where=lengths > 0)


def write_dae(groups: list[tuple[list[float], np.ndarray, np.ndarray]]) -> bytes:
    """COLLADA 1.4.1 with one coloured geometry per group, Z up, metres."""
    def floats(array):
        return " ".join(f"{v:.7g}" for v in array.ravel())

    effects, materials, geometries, nodes = [], [], [], []
    for index, (color, vertices, triangles) in enumerate(groups):
        rgba = " ".join(f"{v:.4g}" for v in [*color, 1.0])
        effects.append(
            f'<effect id="e{index}"><profile_COMMON><technique sid="common"><phong>'
            f'<diffuse><color>{rgba}</color></diffuse><specular><color>0.2 0.2 0.2 1</color></specular>'
            f'<shininess><float>20</float></shininess></phong></technique></profile_COMMON></effect>')
        materials.append(f'<material id="m{index}" name="m{index}"><instance_effect url="#e{index}"/></material>')
        normals = _smooth_normals(vertices, triangles)
        accessor = '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
        count = len(vertices)
        geometries.append(
            f'<geometry id="g{index}"><mesh>'
            f'<source id="g{index}p"><float_array id="g{index}pa" count="{count * 3}">{floats(vertices)}</float_array>'
            f'<technique_common><accessor source="#g{index}pa" count="{count}" stride="3">{accessor}</accessor></technique_common></source>'
            f'<source id="g{index}n"><float_array id="g{index}na" count="{count * 3}">{floats(normals)}</float_array>'
            f'<technique_common><accessor source="#g{index}na" count="{count}" stride="3">{accessor}</accessor></technique_common></source>'
            f'<vertices id="g{index}v"><input semantic="POSITION" source="#g{index}p"/></vertices>'
            f'<triangles material="s{index}" count="{len(triangles)}"><input semantic="VERTEX" source="#g{index}v" offset="0"/>'
            f'<input semantic="NORMAL" source="#g{index}n" offset="0"/>'
            f'<p>{" ".join(map(str, triangles.ravel().tolist()))}</p></triangles></mesh></geometry>')
        nodes.append(
            f'<node id="n{index}"><instance_geometry url="#g{index}"><bind_material><technique_common>'
            f'<instance_material symbol="s{index}" target="#m{index}"/></technique_common></bind_material></instance_geometry></node>')
    text = (
        '<?xml version="1.0" encoding="utf-8"?>\n'
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
        f'<asset><contributor><authoring_tool>{escape("StepForge-ROS2")}</authoring_tool></contributor>'
        '<created>2024-01-01T00:00:00</created><modified>2024-01-01T00:00:00</modified>'
        '<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
        f'<library_effects>{"".join(effects)}</library_effects>'
        f'<library_materials>{"".join(materials)}</library_materials>'
        f'<library_geometries>{"".join(geometries)}</library_geometries>'
        f'<library_visual_scenes><visual_scene id="scene">{"".join(nodes)}</visual_scene></library_visual_scenes>'
        '<scene><instance_visual_scene url="#scene"/></scene></COLLADA>\n')
    return text.encode("utf-8")


def mesh_files(model: dict) -> dict[str, tuple[str, str]]:
    """File name -> (link id, kind) for everything the generated URDF refers to."""
    out = {}
    for link in model["links"]:
        out[f"{link['name']}.{model['visualFormat']}"] = (link["id"], model["visualFormat"])
        if link["collision"] == "mesh":
            out[f"{link['name']}.stl"] = (link["id"], "stl")
        elif link["collision"] == "hull":
            out[f"{link['name']}_collision.stl"] = (link["id"], "hull")
        elif link["collision"] == "hulls":
            for index, component in enumerate(link["components"], 1):
                out[f"{link['name']}_collision_{index}.stl"] = (link["id"], f"hull:{component}")
    return out


def build_mesh(scene: Scene, model: dict, link: dict, kind: str) -> bytes:
    if kind == "dae":
        groups: dict[tuple, list] = {}
        for component in link["components"]:
            color = tuple(scene.components[component]["color"] or DEFAULT_COLOR)
            groups.setdefault(color, []).append(component)
        return write_dae([(list(color), *link_mesh(scene, model, {"components": members}))
                          for color, members in groups.items()])
    if kind.startswith("hull:"):
        link, kind = {"components": [kind[5:]]}, "hull"
    vertices, triangles = link_mesh(scene, model, link)
    if kind == "hull":
        vertices, triangles = convex_hull(vertices) or (vertices, triangles)
    return write_stl(vertices, triangles)
