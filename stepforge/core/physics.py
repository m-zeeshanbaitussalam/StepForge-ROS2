"""Mass, centre of mass and inertia of links.

Rule: a value is only produced from a density that the STEP file states, a
density or mass that the user enters, or a full inertial typed by the user.
Anything else yields None together with the reason.
"""
from __future__ import annotations

import numpy as np

from .scene import Scene


def component_density(scene: Scene, model: dict, component: str) -> tuple[float | None, str | None, str]:
    """(density, material name, origin) where origin is 'user', 'step' or 'unknown'."""
    chosen = model["materials"].get(component)
    if chosen:
        return chosen["density"], chosen["name"], "user"
    part = scene.parts[scene.components[component]["part"]]
    if part["density"]:
        return part["density"], part["material"], "step"
    return None, part["material"], "unknown"


def _body(scene: Scene, component: str) -> dict | None:
    """The exact solid, or the convex hull of a part that is only a surface."""
    if scene.is_solid(component):
        return scene.parts[scene.components[component]["part"]]
    return scene.hull_body(component)


def _combine(scene: Scene, model: dict, items: list[tuple[str, float]]):
    """Mass, centre and inertia about the centre, in the robot frame."""
    bodies = []
    for component, density in items:
        part = _body(scene, component)
        matrix = scene.transform(component, model["frame"])
        rotation = matrix[:3, :3]
        bodies.append((
            density * part["volume"],
            rotation @ np.array(part["com"]) + matrix[:3, 3],
            density * rotation @ np.array(part["unitInertia"]) @ rotation.T,
        ))
    mass = sum(b[0] for b in bodies)
    centre = sum(b[0] * b[1] for b in bodies) / mass
    inertia = np.zeros((3, 3))
    for m, c, local in bodies:
        d = c - centre
        inertia += local + m * ((d @ d) * np.eye(3) - np.outer(d, d))
    return mass, centre, inertia


def link_inertial(scene: Scene, model: dict, link: dict, link_pose: np.ndarray) -> dict:
    """Inertial in the link frame.

    Returns {"mass", "com", "inertia"(3x3), "source", "assumption"} or
    {"missing": reason, "components": [...]}.
    """
    if link["inertial"]:
        value = link["inertial"]
        ixx, ixy, ixz, iyy, iyz, izz = value["inertia"]
        return {"mass": value["mass"], "com": np.array(value["com"]),
                "inertia": np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]),
                "source": "manual", "assumption": None}

    surfaces = [c for c in link["components"] if not scene.is_solid(c)]
    flat = [c for c in surfaces if scene.hull_body(c) is None]
    # A hull is only used when the user accepted it, or gave the total mass.
    refused = [c for c in surfaces if c in flat or (link["mass"] is None and c not in model["estimated"])]
    if refused:
        return {"missing": "not_solid", "components": refused}

    densities = {c: component_density(scene, model, c) for c in link["components"]}
    unknown = [c for c, d in densities.items() if d[0] is None]
    assumption = None
    if unknown and link["mass"] is None:
        return {"missing": "no_density", "components": unknown}
    if unknown:  # the total mass is known but its distribution is not
        items = [(c, 1.0) for c in link["components"]]
        assumption = "mass entered by the user, spread evenly over the CAD volume"
    else:
        items = [(c, densities[c][0]) for c in link["components"]]
    mass, centre, inertia = _combine(scene, model, items)
    if link["mass"] is not None:
        inertia = inertia * link["mass"] / mass
        mass = link["mass"]
        assumption = assumption or "mass entered by the user, distributed like the CAD materials"
        source = "mass"
    else:
        source = "step" if all(d[2] == "step" for d in densities.values()) else "user"
    if surfaces:
        names = ", ".join(scene.components[c]["name"] for c in surfaces[:3]) + (" and others" if len(surfaces) > 3 else "")
        note = f"the CAD of {names} is not a closed solid, so its filled outer shape (convex hull) was used"
        assumption = f"{assumption}; {note}" if assumption else note
    rotation = link_pose[:3, :3]
    return {
        "mass": float(mass),
        "com": rotation.T @ (centre - link_pose[:3, 3]),
        "inertia": rotation.T @ inertia @ rotation,
        "source": source,
        "assumption": assumption,
    }
