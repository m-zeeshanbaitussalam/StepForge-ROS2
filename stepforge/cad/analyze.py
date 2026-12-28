"""Turn a STEP file into plain data: `analysis.json` + `geometry.bin`, in metres.

geometry.bin holds, for every distinct part, float32 vertices followed by
uint32 triangle indices. Offsets are in analysis.json.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .contacts import find_contacts
from .geometry import analytic_faces, close_surfaces, mass_properties, rough_diagonal, tessellate
from .step_reader import StepReadError, read_step

MM = 0.001
FORMAT = 1


def _list(values, digits=9):
    return np.round(np.asarray(values, dtype=float), digits).tolist()


def analyze(path: Path, out: Path, quality: str = "medium", progress=lambda fraction, message: None) -> dict:
    model = read_step(path, progress)
    out.mkdir(parents=True, exist_ok=True)
    warnings: list[str] = []

    parts_out, features, meshes = {}, {}, {}
    offset = 0
    with (out / "geometry.bin").open("wb") as blob:
        for index, part in enumerate(model.parts.values()):
            progress(0.45 + 0.35 * index / len(model.parts), f"Meshing part {index + 1} of {len(model.parts)}")
            vertices, triangles = tessellate(part.shape, rough_diagonal(part.shape), quality)
            names = [c.name for c in model.components if c.part == part.key]
            if not len(triangles):
                warnings.append(f"'{names[0]}' could not be meshed and was skipped.")
                continue
            cylinders, planes = analytic_faces(part.shape)
            features[part.key] = (cylinders, planes)
            meshes[part.key] = (vertices, triangles)
            mass = mass_properties(part.shape)
            if mass is None:
                closed = close_surfaces(part.shape)
                mass = mass_properties(closed) if closed is not None else None
                if mass:
                    warnings.append(f"'{names[0]}' was a set of loose faces and was closed to compute its volume.")
            if mass is None:
                warnings.append(
                    f"'{names[0]}' is not a closed solid, so its volume and inertia cannot be computed."
                )
            vertex_bytes = (vertices * MM).astype("<f4").tobytes()
            index_bytes = triangles.astype("<u4").tobytes()
            blob.write(vertex_bytes)
            blob.write(index_bytes)
            parts_out[part.key] = {
                "vertexOffset": offset, "vertexCount": len(vertices),
                "indexOffset": offset + len(vertex_bytes), "triangleCount": len(triangles),
                "color": part.color, "material": part.material, "density": part.density,
                "volume": mass["volume"] * MM**3 if mass else None,
                "com": _list(mass["com"] * MM) if mass else None,
                "unitInertia": (mass["inertia"] * MM**5).tolist() if mass else None,
                "cylinders": [{
                    "base": _list(c["base"] * MM), "direction": _list(c["direction"]),
                    "radius": round(c["radius"] * MM, 9), "start": round(c["start"] * MM, 9),
                    "end": round(c["end"] * MM, 9), "hole": bool(c["hole"]),
                } for c in cylinders],
            }
            offset += len(vertex_bytes) + len(index_bytes)

    components = [c for c in model.components if c.part in parts_out]
    if not components:
        raise StepReadError("None of the parts in this file could be meshed.")

    boxes = np.empty((len(components), 2, 3))
    for index, component in enumerate(components):
        points = meshes[component.part][0] @ component.transform[:3, :3].T + component.transform[:3, 3]
        boxes[index] = points.min(0), points.max(0)

    progress(0.82, "Looking for shafts, bores and contact faces")

    contacts = find_contacts(
        components, boxes, features, meshes,
        lambda fraction: progress(0.82 + 0.15 * fraction, "Looking for shafts, bores and contact faces"),
    )

    kept = {c.node for c in components}
    nodes = {k: n for k, n in model.nodes.items() if n.kind == "assembly" or k in kept}

    def alive(key):
        node = nodes.get(key)
        return node is not None and (node.kind == "part" or any(alive(c) for c in node.children))

    tree = {
        k: {"id": k, "name": n.name, "parent": n.parent, "kind": n.kind, "component": n.component,
            "children": [c for c in n.children if alive(c)]}
        for k, n in nodes.items() if alive(k)
    }

    analysis = {
        "format": FORMAT,
        "file": path.name,
        "header": model.header,
        "quality": quality,
        "root": model.root,
        "nodes": tree,
        "parts": parts_out,
        "components": [{
            "id": c.id, "name": c.name, "node": c.node, "part": c.part,
            "transform": _rigid_metres(c.transform),
            "color": c.color or parts_out[c.part]["color"],
            "bbox": [_list(boxes[i, 0] * MM, 7), _list(boxes[i, 1] * MM, 7)],
        } for i, c in enumerate(components)],
        "contacts": [{
            "a": c["a"], "b": c["b"], "area": c["area"] * MM**2, "gap": c["gap"] * MM,
            "axes": [{
                "origin": _list(x["origin"] * MM), "direction": _list(x["direction"]),
                "radius": round(x["radius"] * MM, 9), "clearance": round(x["clearance"] * MM, 9),
                "overlap": round(x["overlap"] * MM, 9),
            } for x in c["axes"]],
        } for c in contacts],
        "warnings": warnings,
    }
    temporary = out / "analysis.json.tmp"
    temporary.write_text(json.dumps(analysis), encoding="utf-8")
    temporary.replace(out / "analysis.json")
    progress(1.0, "Done")
    return analysis


def _rigid_metres(matrix: np.ndarray) -> list[list[float]]:
    out = matrix.copy()
    out[:3, 3] *= MM
    return out.tolist()
