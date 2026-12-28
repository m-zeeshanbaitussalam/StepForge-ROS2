"""Geometric evidence for mechanical connections between components.

This module reports facts ("a 20 mm shaft sits in a 20 mm bore, on this
axis"). It never decides that something is a joint: a press-fit pin and a
bearing look identical in a STEP file.
"""
from __future__ import annotations

import math
import time

import numpy as np

AXIS_ANGLE = math.radians(0.3)
AXIS_OFFSET = 0.15  # mm between the two axes
PLANE_GAP = 0.05  # mm
NEAR = 0.5  # mm, boxes closer than this are examined
TOUCH = 0.1  # mm
MAX_SAMPLES = 1500
TIME_BUDGET = 60.0  # seconds for the mesh fallback


def _placed(component, cylinders, planes):
    rotation, shift = component.transform[:3, :3], component.transform[:3, 3]
    placed_cylinders = []
    for c in cylinders:
        direction = rotation @ c["direction"]
        placed_cylinders.append({**c, "direction": direction, "base": rotation @ c["base"] + shift})
    placed_planes = []
    for p in planes:
        corners = np.array([[x, y, z] for x in (p["lo"][0], p["hi"][0])
                            for y in (p["lo"][1], p["hi"][1]) for z in (p["lo"][2], p["hi"][2])])
        corners = corners @ rotation.T + shift
        placed_planes.append({
            "normal": rotation @ p["normal"], "centre": rotation @ p["centre"] + shift,
            "lo": corners.min(0), "hi": corners.max(0), "area": p["area"],
        })
    return placed_cylinders, placed_planes


def _shaft_in_bore(a: dict, b: dict) -> dict | None:
    if a["hole"] == b["hole"]:
        return None
    bore, shaft = (a, b) if a["hole"] else (b, a)
    clearance = bore["radius"] - shaft["radius"]
    if clearance < -0.06 or clearance > max(0.6, 0.06 * bore["radius"]):
        return None
    if np.linalg.norm(np.cross(bore["direction"], shaft["direction"])) > math.sin(AXIS_ANGLE):
        return None
    direction = bore["direction"]
    offset = shaft["base"] - bore["base"]
    if np.linalg.norm(offset - direction * (offset @ direction)) > AXIS_OFFSET:
        return None
    span = sorted(float((shaft["base"] + shaft["direction"] * shaft[k] - bore["base"]) @ direction)
                  for k in ("start", "end"))
    low, high = max(span[0], bore["start"]), min(span[1], bore["end"])
    if high - low < 0.2:
        return None
    return {
        "origin": bore["base"] + direction * (low + high) / 2,
        "direction": direction,
        "radius": bore["radius"],
        "clearance": clearance,
        "overlap": high - low,
    }


def _faces_touch(a: dict, b: dict) -> float:
    """Upper bound of the shared area of two opposed coplanar faces, in mm2."""
    if a["normal"] @ b["normal"] > -0.99999:
        return 0.0
    if abs((b["centre"] - a["centre"]) @ a["normal"]) > PLANE_GAP:
        return 0.0
    size = np.minimum(a["hi"], b["hi"]) - np.maximum(a["lo"], b["lo"])
    flat = int(np.argmax(np.abs(a["normal"])))
    in_plane = [size[k] for k in range(3) if k != flat]
    if min(in_plane) <= 0.05 or size[flat] < -PLANE_GAP * 4:
        return 0.0
    return float(min(in_plane[0] * in_plane[1], a["area"], b["area"]))


def _mesh_gap(points_a, faces_a, box_a, points_b, faces_b, box_b) -> float:
    """Distance between two meshes near their overlap, in mm, at a bounded cost.

    Exact B-rep distance can take minutes for one pair of threaded parts.
    """
    lo, hi = np.maximum(box_a[0], box_b[0]) - NEAR, np.minimum(box_a[1], box_b[1]) + NEAR
    best = np.inf
    for points, faces, other, other_faces in ((points_a, faces_a, points_b, faces_b), (points_b, faces_b, points_a, faces_a)):
        corners = points[faces]
        samples = np.concatenate([corners.reshape(-1, 3), corners.mean(1), (corners[:, 0] + corners[:, 1]) / 2])
        samples = np.unique(np.round(samples[((samples >= lo) & (samples <= hi)).all(1)], 4), axis=0)
        triangles = other[other_faces]
        near = ((triangles.min(1) <= hi) & (triangles.max(1) >= lo)).all(1)
        triangles = triangles[near]
        if not len(samples) or not len(triangles):
            continue
        samples = samples[:: max(1, len(samples) // MAX_SAMPLES)]
        # Closest triangles by centre are enough once their size is taken into account.
        centres = triangles.mean(1)
        reach = np.linalg.norm(triangles - centres[:, None], axis=2).max(1)
        for block in range(0, len(samples), 64):
            chunk = samples[block:block + 64]
            bound = np.linalg.norm(chunk[:, None] - centres[None], axis=2) - reach[None]
            rows, columns = np.nonzero(bound < NEAR)
            if len(rows):
                best = min(best, float(_point_triangle(chunk[rows], triangles[columns]).min()))
            if best <= TOUCH / 4:
                return best
    return best


def _point_triangle(p, t) -> np.ndarray:
    """Distances from points (n, 3) to triangles (n, 3, 3)."""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    normal = np.cross(b - a, c - a)
    length = np.linalg.norm(normal, axis=1)
    normal = normal / np.maximum(length, 1e-12)[:, None]
    height = np.einsum("ij,ij->i", p - a, normal)
    inside = length > 1e-12
    edges = np.full(len(p), np.inf)
    for start, end in ((a, b), (b, c), (c, a)):
        side = end - start
        inside &= np.einsum("ij,ij->i", np.cross(side, p - start), normal) >= 0
        where = np.clip(np.einsum("ij,ij->i", p - start, side) / np.maximum(np.einsum("ij,ij->i", side, side), 1e-12), 0, 1)
        edges = np.minimum(edges, np.linalg.norm(p - start - side * where[:, None], axis=1))
    return np.where(inside, np.abs(height), edges)


def find_contacts(components, boxes, features, meshes, progress=lambda fraction: None) -> list[dict]:
    """Pairs of components with their connection evidence, in assembly millimetres.

    boxes: (n, 2, 3) placed bounding boxes. features: part key -> (cylinders, planes).
    meshes: part key -> (vertices, triangles) in the part frame.
    """
    count = len(components)
    placed = [_placed(c, *features[c.part]) for c in components]
    pairs = []
    for i in range(count - 1):
        lo = np.maximum(boxes[i, 0], boxes[i + 1:, 0]) - np.minimum(boxes[i, 1], boxes[i + 1:, 1])
        pairs.extend((i, i + 1 + int(j)) for j in np.nonzero((lo < NEAR).all(axis=1))[0])

    contacts, undecided = [], []
    for done, (i, j) in enumerate(pairs):
        if done % 50 == 0:
            progress(0.7 * done / len(pairs))
        near = np.array([np.maximum(boxes[i, 0], boxes[j, 0]) - NEAR, np.minimum(boxes[i, 1], boxes[j, 1]) + NEAR])
        axes = [hit for a in _axes_near(placed[i][0], near) for b in _axes_near(placed[j][0], near)
                if (hit := _shaft_in_bore(a, b))]
        area = _touching_area(placed[i][1], placed[j][1], near)
        if axes or area > 0:
            contacts.append({"a": components[i].id, "b": components[j].id, "axes": axes, "area": area, "gap": 0.0})
        else:
            undecided.append((i, j))

    # Freeform contacts have no simple signature, so look at the meshes, within a time budget.
    deadline = time.monotonic() + TIME_BUDGET
    cache: dict[int, np.ndarray] = {}

    def points_of(index):
        if index not in cache:
            c = components[index]
            cache[index] = meshes[c.part][0] @ c.transform[:3, :3].T + c.transform[:3, 3]
        return cache[index]

    for done, (i, j) in enumerate(undecided):
        if time.monotonic() > deadline:
            break
        if done % 20 == 0:
            progress(0.7 + 0.3 * done / len(undecided))
        gap = _mesh_gap(points_of(i), meshes[components[i].part][1], boxes[i],
                        points_of(j), meshes[components[j].part][1], boxes[j])
        if gap <= TOUCH:
            contacts.append({"a": components[i].id, "b": components[j].id, "axes": [], "area": 0.0, "gap": gap})
    return contacts


def _axes_near(cylinders: list[dict], near: np.ndarray) -> list[dict]:
    """Cylinders whose axis segment passes through the shared region."""
    out = []
    for c in cylinders:
        ends = np.array([c["base"] + c["direction"] * c[k] for k in ("start", "end")])
        if (ends.min(0) - c["radius"] <= near[1]).all() and (ends.max(0) + c["radius"] >= near[0]).all():
            out.append(c)
    return out


def _touching_area(a: list[dict], b: list[dict], near: np.ndarray) -> float:
    def pick(planes):
        return [p for p in planes if (p["lo"] <= near[1]).all() and (p["hi"] >= near[0]).all()]

    a, b = pick(a), pick(b)
    if not a or not b:
        return 0.0
    facing = np.array([p["normal"] for p in a]) @ np.array([p["normal"] for p in b]).T < -0.99999
    return sum(_faces_touch(a[i], b[j]) for i, j in zip(*np.nonzero(facing)))
