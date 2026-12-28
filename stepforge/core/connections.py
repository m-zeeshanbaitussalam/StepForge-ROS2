"""Summarise CAD contacts between links as evidence the user can judge."""
from __future__ import annotations

import numpy as np

from .scene import Scene, frame_matrix


def _merge_axes(axes: list[dict]) -> list[dict]:
    """Bores on the same line count as one axis."""
    lines: list[dict] = []
    for axis in axes:
        origin, direction = np.array(axis["origin"]), np.array(axis["direction"])
        lead = int(np.argmax(np.abs(direction) > 1e-6))
        if direction[lead] < 0:
            direction = -direction
        for line in lines:
            offset = origin - line["points"][0]
            if (np.linalg.norm(np.cross(direction, line["direction"])) < 0.006
                    and np.linalg.norm(offset - direction * (offset @ direction)) < 2e-4):
                line["points"].append(origin)
                line["weights"].append(axis["overlap"])
                line["radius"] = max(line["radius"], axis["radius"])
                line["clearance"] = min(line["clearance"], axis["clearance"])
                break
        else:
            lines.append({"points": [origin], "weights": [axis["overlap"]], "direction": direction,
                          "radius": axis["radius"], "clearance": axis["clearance"]})
    out = [{
        "origin": (np.round(np.average(x["points"], axis=0, weights=x["weights"]), 7) + 0.0).tolist(),
        "axis": (np.round(x["direction"], 7) + 0.0).tolist(),
        "radius": x["radius"], "clearance": x["clearance"], "length": float(sum(x["weights"])),
    } for x in lines]
    return sorted(out, key=lambda x: -x["radius"] * x["length"])


def link_connections(scene: Scene, model: dict) -> list[dict]:
    owner = {c: k["id"] for k in model["links"] for c in k["components"]}
    matrix = frame_matrix(model["frame"])
    pairs: dict[tuple[str, str], dict] = {}
    for contact in scene.analysis["contacts"]:
        a, b = owner.get(contact["a"]), owner.get(contact["b"])
        if a is None or b is None or a == b:
            continue
        pair = pairs.setdefault((min(a, b), max(a, b)), {"axes": [], "area": 0.0})
        pair["area"] += contact["area"]
        for axis in contact["axes"]:
            pair["axes"].append({
                **axis,
                "origin": (matrix[:3, :3] @ axis["origin"] + matrix[:3, 3]).tolist(),
                "direction": (matrix[:3, :3] @ axis["direction"]).tolist(),
            })
    out = []
    for (a, b), pair in pairs.items():
        axes = _merge_axes(pair["axes"])
        parallel = len(axes) > 1 and all(
            np.linalg.norm(np.cross(axes[0]["axis"], x["axis"])) < 0.006 for x in axes[1:])
        if len(axes) == 1:
            kind, text = "one_axis", (
                "One shaft sits in a bore. This fits a hinge, but also a press fit or a screw.")
            options, strength = ["revolute", "continuous", "fixed"], 3.0
        elif parallel:
            kind, text = "parallel_axes", (
                f"{len(axes)} parallel shafts sit in bores, so rotation is blocked. "
                "This fits a linear guide, but also bolts or dowel pins.")
            options = ["prismatic", "fixed"] if len(axes) == 2 else ["fixed", "prismatic"]
            strength = 2.5
        elif axes:
            kind, text = "crossed_axes", f"{len(axes)} shafts in different directions. This usually means a rigid connection."
            options, strength = ["fixed"], 2.5
        elif pair["area"] > 0:
            kind, text = "faces", "Flat faces touch. The STEP file does not say whether they are bolted or can slide."
            options, strength = ["fixed", "prismatic"], 2.0
        else:
            kind, text = "touching", "The surfaces touch, without a clear shaft or flat face."
            options, strength = ["fixed"], 1.0
        size = axes[0]["radius"] if axes else pair["area"] ** 0.5
        out.append({"a": a, "b": b, "kind": kind, "text": text, "options": options, "axes": axes[:12],
                    "area": pair["area"], "strength": strength + min(size, 0.4)})
    return out
