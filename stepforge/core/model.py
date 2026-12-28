"""The editable robot model: which components form a link, and how links are joined.

The model is plain JSON. Joint origins and axes are stored in the robot frame,
not relative to the parent, so changing one joint never moves another.
"""
from __future__ import annotations

import copy
import functools
import re

import numpy as np

from .connections import link_connections
from .math3d import inverse, matrix_to_rpy, pose, rpy_to_matrix
from .names import link_name, package_name, unique
from .scene import UP, Scene, frame_matrix

# Fields added after the first release, so that older projects still open.
DEFAULTS = {"license": "", "distro": "humble", "estimated": [], "ros2Control": False}
DISTROS = ("humble", "jazzy")
LICENSES = ("", "Apache-2.0", "BSD-3-Clause", "MIT", "Proprietary")
JOINT_TYPES = ("fixed", "revolute", "continuous", "prismatic")
COLLISIONS = ("hull", "hulls", "mesh", "box", "cylinder", "none")
_BASE = re.compile(r"(^|[_\W])(base|basis|socle|chassis|ground|fixe|frame|bati|embase|pedestal|sockel|stand)", re.I)


class ModelError(ValueError):
    """A requested change is not possible. The message is shown to the user."""


def _checked(function):
    """Malformed input becomes a message for the user, never a crash."""
    @functools.wraps(function)
    def wrapper(*args, **kwargs):
        try:
            return function(*args, **kwargs)
        except ModelError:
            raise
        except (AttributeError, IndexError, KeyError, StopIteration, TypeError, ValueError) as error:
            raise ModelError("The app received incomplete or invalid data, so nothing was changed.") from error
    return wrapper


# ---------------------------------------------------------------- creation

def clean_name(text: str) -> str:
    """'HC-SR04.step-1' -> 'HC-SR04': instance numbers and file endings say nothing about the part."""
    text = re.sub(r"[-:]1$", "", text)
    shorter = re.sub(r"[ ._](step|stp|sldprt|sldasm|igs|iges)(?=$|[-:]\d+$)", "", text, flags=re.I)
    return shorter or text


def _groups(scene: Scene, mode: str) -> list[tuple[str, list[str]]]:
    nodes = scene.analysis["nodes"]
    if mode == "part":
        return [(c["name"], [c["id"]]) for c in scene.analysis["components"]]

    def leaves(key):
        node = nodes[key]
        if node["component"]:
            return [node["component"]]
        return [leaf for child in node["children"] for leaf in leaves(child)]

    top = scene.analysis["root"]
    while len(nodes[top]["children"]) == 1 and nodes[nodes[top]["children"][0]]["kind"] == "assembly":
        top = nodes[top]["children"][0]
    children = nodes[top]["children"] or [top]
    return [(nodes[key]["name"], leaves(key)) for key in children]


def create(scene: Scene, mode: str = "subassembly", previous: dict | None = None) -> dict:
    """First model for a scene. Joints are fixed placeholders, never guesses."""
    root_name = scene.analysis["nodes"][scene.analysis["root"]]["name"]
    model = {
        "package": previous["package"] if previous else "robot_description",
        "robot": previous["robot"] if previous else link_name(root_name, "robot"),
        "license": previous["license"] if previous else "",
        # Parts without a closed volume for which the user accepted the convex hull as a stand-in.
        "estimated": previous["estimated"] if previous else [],
        "distro": previous["distro"] if previous else "humble",
        "ros2Control": bool(previous.get("ros2Control", False)) if previous else False,
        "maintainer": previous["maintainer"] if previous else {"name": "Your Name", "email": "you@example.com"},
        "visualFormat": previous["visualFormat"] if previous else "dae",
        "dummyRoot": previous["dummyRoot"] if previous else "",
        "frame": previous["frame"] if previous else {"up": "z", "origin": [0.0, 0.0, 0.0]},
        "materials": previous["materials"] if previous else {},
        "grouping": mode,
        "root": "",
        "rootConfirmed": False,
        "links": [],
        "joints": [],
        "extras": [],
        "override": None,
    }
    taken: set[str] = set()
    for index, (name, members) in enumerate(_groups(scene, mode)):
        # SolidWorks appends "-1" to the first instance of a part, Fusion ":1".
        name = clean_name(name)
        model["links"].append({
            "id": f"l{index}", "name": unique(link_name(name), taken), "components": members,
            "collision": "hull", "mass": None, "inertial": None,
        })
    model["root"] = _guess_root(scene, model)
    rebuild_tree(scene, model, keep=False)
    return model


def _guess_root(scene: Scene, model: dict) -> str:
    named = [k for k in model["links"] if _BASE.search(k["name"])]
    pool = named or model["links"]

    def rank(link):
        boxes = np.array([scene.box(c, model["frame"]) for c in link["components"]])
        lo, hi = boxes[:, 0].min(0), boxes[:, 1].max(0)
        return round(float(lo[2]), 4), -float(np.prod(hi - lo))

    return min(pool, key=rank)["id"]


# ---------------------------------------------------------------- lookups

def link_by_id(model: dict, key: str) -> dict:
    for link in model["links"]:
        if link["id"] == key:
            return link
    raise ModelError("This link no longer exists.")


def joint_of_child(model: dict, key: str) -> dict | None:
    return next((j for j in model["joints"] if j["child"] == key), None)


def _new_id(items: list[dict], prefix: str) -> str:
    used = {i["id"] for i in items}
    index = len(items)
    while f"{prefix}{index}" in used:
        index += 1
    return f"{prefix}{index}"


def link_poses(model: dict) -> dict[str, np.ndarray]:
    """Link frames in the robot frame. A child link's frame is its joint's frame."""
    poses = {model["root"]: np.eye(4)}
    for joint in model["joints"]:
        poses[joint["child"]] = pose(joint["origin"], joint["rpy"])
    return poses


def carry_inertials(before: dict, after: dict) -> None:
    """Typed inertials are written in the link frame. When that frame moves, convert them."""
    old, new = link_poses(before), link_poses(after)
    change = frame_matrix(after["frame"]) @ inverse(frame_matrix(before["frame"]))
    typed_before = {k["id"]: k["inertial"] for k in before["links"]}
    for link in after["links"]:
        value = link["inertial"]
        if not value or value != typed_before.get(link["id"]) or link["id"] not in old:
            continue
        move = inverse(new[link["id"]]) @ change @ old[link["id"]]
        if np.allclose(move, np.eye(4), atol=1e-10):
            continue
        ixx, ixy, ixz, iyy, iyz, izz = value["inertia"]
        m = move[:3, :3] @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ move[:3, :3].T
        link["inertial"] = {
            "mass": value["mass"], "com": (move[:3, :3] @ value["com"] + move[:3, 3]).tolist(),
            "inertia": [m[0, 0], m[0, 1], m[0, 2], m[1, 1], m[1, 2], m[2, 2]]}


# ---------------------------------------------------------------- joint tree

def placeholder(scene: Scene, model: dict, parent: str, child: str) -> dict:
    """A fixed joint that only holds the CAD pose until the user decides."""
    first = link_by_id(model, child)["components"][0]
    names = {j["name"] for j in model["joints"]}
    return {
        "id": _new_id(model["joints"], "j"),
        "name": unique(f"{link_by_id(model, child)['name']}_joint", names),
        "parent": parent, "child": child, "type": "fixed",
        "origin": np.round(scene.transform(first, model["frame"])[:3, 3], 9).tolist(), "rpy": [0.0, 0.0, 0.0],
        "axis": None, "limit": {"lower": None, "upper": None, "effort": None, "velocity": None},
        "confirmed": False, "extras": [],
    }


def rebuild_tree(scene: Scene, model: dict, keep: bool = True) -> None:
    """Give every link except the root exactly one parent.

    Existing joints survive when they still make sense. Missing ones follow the
    strongest contact evidence and are marked unconfirmed.
    """
    ids = {k["id"] for k in model["links"]}
    joints: list[dict] = []
    seen_children = {model["root"]}
    if keep:
        for joint in model["joints"]:
            if joint["parent"] in ids and joint["child"] in ids and joint["child"] not in seen_children \
                    and joint["parent"] != joint["child"]:
                joints.append(joint)
                seen_children.add(joint["child"])
    model["joints"] = joints

    strength = {}
    for pair in link_connections(scene, model):
        strength[(pair["a"], pair["b"])] = strength[(pair["b"], pair["a"])] = pair["strength"]

    order = [k["id"] for k in model["links"]]
    while True:
        reached = {model["root"]}
        grew = True
        while grew:
            grew = False
            for joint in model["joints"]:
                if joint["parent"] in reached and joint["child"] not in reached:
                    reached.add(joint["child"])
                    grew = True
        missing = [k for k in order if k not in reached]
        if not missing:
            return
        # A detached loop has a parent for every member: cut it at its first link.
        orphans = [k for k in missing if not joint_of_child(model, k)]
        if not orphans:
            model["joints"] = [j for j in model["joints"] if j["child"] != missing[0]]
            orphans = [missing[0]]
        options = [(strength.get((p, c), 0.0), -order.index(p), -order.index(c), p, c)
                   for p in reached for c in orphans]
        best = max(options)
        parent = best[3] if best[0] > 0 else model["root"]
        model["joints"].append(placeholder(scene, model, parent, best[4]))


def _is_ancestor(model: dict, ancestor: str, key: str) -> bool:
    steps = 0
    while key != model["root"] and steps <= len(model["links"]):
        if key == ancestor:
            return True
        joint = joint_of_child(model, key)
        if joint is None:
            return False
        key, steps = joint["parent"], steps + 1
    return key == ancestor


# ---------------------------------------------------------------- operations

def op_set_root(scene: Scene, model: dict, link: str) -> None:
    link_by_id(model, link)
    path, key = [], link
    while key != model["root"]:
        joint = joint_of_child(model, key)
        path.append(joint)
        key = joint["parent"]
    for joint in path:  # reverse the chain between the old and the new root
        joint["parent"], joint["child"] = joint["child"], joint["parent"]
        if joint["axis"]:
            joint["axis"] = [0.0 - v for v in joint["axis"]]
    model["root"] = link
    model["rootConfirmed"] = True


def op_set_parent(scene: Scene, model: dict, link: str, parent: str) -> None:
    link_by_id(model, parent)
    joint = joint_of_child(model, link)
    if joint is None:
        raise ModelError("The base link has no parent. Choose another base link first.")
    if _is_ancestor(model, link, parent):
        raise ModelError(
            f"'{link_by_id(model, parent)['name']}' already hangs from '{link_by_id(model, link)['name']}'. "
            "This choice would close a loop, and URDF only supports trees."
        )
    joint["parent"] = parent


def op_merge(scene: Scene, model: dict, links: list[str]) -> None:
    links = list(dict.fromkeys(links))
    if len(links) < 2:
        raise ModelError("Select at least two links to merge.")
    keep = model["root"] if model["root"] in links else links[0]
    target = link_by_id(model, keep)
    for key in links:
        if key != keep:
            target["components"].extend(link_by_id(model, key)["components"])
    target["mass"], target["inertial"] = None, None
    gone = set(links) - {keep}
    # Joints that enter the merged group from outside: keep the one that belongs to the kept link.
    inside = set(links)
    model["joints"] = [j for j in model["joints"] if not (j["child"] in inside and j["parent"] in inside)]
    entering = [j for j in model["joints"] if j["child"] in inside]
    if keep == model["root"]:
        entering_keep = None
    else:
        entering_keep = next((j for j in entering if j["child"] == keep), entering[0] if entering else None)
    model["joints"] = [j for j in model["joints"] if j not in entering or j is entering_keep]
    for joint in model["joints"]:
        joint["parent"] = keep if joint["parent"] in gone else joint["parent"]
        joint["child"] = keep if joint["child"] in gone else joint["child"]
    model["links"] = [k for k in model["links"] if k["id"] not in gone]
    rebuild_tree(scene, model)


def op_absorb(scene: Scene, model: dict, links: list[str]) -> None:
    """Merge every given link into the nearest ancestor that is not in the list (screws, covers...)."""
    chosen = set(links) - {model["root"]}
    if not chosen:
        raise ModelError("The base link has no parent to merge into.")
    parent = {j["child"]: j["parent"] for j in model["joints"]}
    targets: dict[str, list[str]] = {}
    for key in chosen:
        link_by_id(model, key)
        up = parent[key]
        while up in chosen:
            up = parent[up]
        targets.setdefault(up, []).append(key)
    for keep, members in targets.items():
        target = link_by_id(model, keep)
        for key in sorted(members):
            target["components"].extend(link_by_id(model, key)["components"])
        target["mass"], target["inertial"] = None, None
    owner = {key: keep for keep, members in targets.items() for key in members}
    model["joints"] = [j for j in model["joints"] if j["child"] not in chosen]
    for joint in model["joints"]:
        joint["parent"] = owner.get(joint["parent"], joint["parent"])
    model["links"] = [k for k in model["links"] if k["id"] not in chosen]
    rebuild_tree(scene, model)


def op_move(scene: Scene, model: dict, components: list[str], link: str | None) -> None:
    """Move components to another link, or to a new one when `link` is None."""
    chosen = [c for c in dict.fromkeys(components) if c in scene.components]
    if not chosen:
        raise ModelError("Select at least one component.")
    if link is None:
        source = next(k for k in model["links"] if chosen[0] in k["components"])
        if set(source["components"]) == set(chosen):
            raise ModelError("These components already are a link of their own.")
        name = clean_name(scene.components[chosen[0]]["name"])
        target = {
            "id": _new_id(model["links"], "l"),
            "name": unique(link_name(name), {k["name"] for k in model["links"]}),
            "components": [], "collision": source["collision"], "mass": None, "inertial": None,
        }
        model["links"].append(target)
    else:
        target = link_by_id(model, link)
    for other in model["links"]:
        if other is not target and set(other["components"]) & set(chosen):
            other["components"] = [c for c in other["components"] if c not in chosen]
            other["mass"], other["inertial"] = None, None
    target["components"] = list(dict.fromkeys(target["components"] + chosen))
    target["mass"], target["inertial"] = None, None

    for key in [k["id"] for k in model["links"] if not k["components"]]:
        joint = joint_of_child(model, key)
        heirs = [j for j in model["joints"] if j["parent"] == key]
        if key == model["root"]:
            model["root"] = target["id"]
            model["joints"] = [j for j in model["joints"] if j["child"] != target["id"]]
        for heir in heirs:
            heir["parent"] = joint["parent"] if joint else target["id"]
        model["joints"] = [j for j in model["joints"] if key not in (j["child"], j["parent"])]
    model["links"] = [k for k in model["links"] if k["components"]]
    rebuild_tree(scene, model)


def op_set_frame(scene: Scene, model: dict, up: str | None = None, origin: str | list | None = None) -> None:
    """Re-orient or move the robot frame and carry every joint along."""
    old = frame_matrix(model["frame"])
    frame = copy.deepcopy(model["frame"])
    if up is not None:
        if up not in UP:
            raise ModelError("Unknown up axis.")
        frame["up"] = up
    if isinstance(origin, list):
        origin = _vector(origin, "Origin")
    if origin == "cad":
        frame["origin"] = [0.0, 0.0, 0.0]
    elif origin in ("base", "ground"):
        # Under the centre of the base link: on its own lowest point, or on that of the whole robot (its wheels).
        probe = {"up": frame["up"], "origin": [0.0, 0.0, 0.0]}
        boxes = np.array([scene.box(c, probe) for c in link_by_id(model, model["root"])["components"]])
        lo, hi = boxes[:, 0].min(0), boxes[:, 1].max(0)
        floor = lo[2] if origin == "base" else min(scene.box(c, probe)[0, 2] for c in scene.components)
        point = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, floor])
        frame["origin"] = np.round(frame_matrix(probe)[:3, :3].T @ point, 9).tolist()
    elif isinstance(origin, list):
        frame["origin"] = [float(v) for v in origin]
    change = frame_matrix(frame) @ np.linalg.inv(old)
    turn = change[:3, :3]
    for joint in model["joints"]:
        joint["origin"] = np.round(turn @ joint["origin"] + change[:3, 3], 9).tolist()
        if joint["axis"]:
            joint["axis"] = np.round(turn @ joint["axis"], 9).tolist()
        if any(abs(v) > 1e-9 for v in joint["rpy"]):  # frames parallel to the robot frame stay parallel
            joint["rpy"] = np.round(matrix_to_rpy(turn @ rpy_to_matrix(joint["rpy"])), 9).tolist()
    model["frame"] = frame


OPERATIONS = {
    "set_root": op_set_root,
    "set_parent": op_set_parent,
    "merge": op_merge,
    "absorb": op_absorb,
    "move": op_move,
    "set_frame": op_set_frame,
}


@_checked
def operate(scene: Scene, model: dict, name: str, arguments: dict) -> dict:
    if name not in OPERATIONS:
        raise ModelError("Unknown operation.")
    changed = copy.deepcopy(model)
    changed["override"] = None
    try:
        OPERATIONS[name](scene, changed, **arguments)
    except TypeError as error:
        raise ModelError(f"Wrong arguments for {name}.") from error
    carry_inertials(model, changed)
    return changed


# ---------------------------------------------------------------- input checking

def _number(value, what: str, optional=True):
    if value is None and optional:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value):
        raise ModelError(f"{what} must be a number.")
    return float(value)


def _vector(value, what: str, size=3):
    if not isinstance(value, list) or len(value) != size:
        raise ModelError(f"{what} needs {size} numbers.")
    return [_number(v, what, optional=False) for v in value]


@_checked
def normalise(scene: Scene, current: dict, incoming: dict) -> dict:
    """Accept field edits from the client while protecting the structure.

    Grouping, parents and the root only change through operations.
    """
    model = copy.deepcopy(current)
    model["package"] = package_name(str(incoming.get("package", model["package"])))
    model["robot"] = link_name(str(incoming.get("robot", model["robot"])), "robot")
    maintainer = incoming.get("maintainer") or {}
    for key in ("name", "email"):
        model["maintainer"][key] = str(maintainer.get(key, model["maintainer"][key])).strip()[:200]
    if incoming.get("license") in LICENSES:
        model["license"] = incoming["license"]
    if incoming.get("distro") in DISTROS:
        model["distro"] = incoming["distro"]
    if "ros2Control" in incoming:
        model["ros2Control"] = bool(incoming["ros2Control"])
    if incoming.get("visualFormat") in ("dae", "stl"):
        model["visualFormat"] = incoming["visualFormat"]
    dummy = str(incoming.get("dummyRoot") or "").strip()
    model["dummyRoot"] = link_name(dummy, "world") if dummy else ""
    model["rootConfirmed"] = bool(incoming.get("rootConfirmed", model["rootConfirmed"]))

    materials = {}
    for key, value in (incoming.get("materials") or {}).items():
        if key in scene.components and value:
            density = _number(value.get("density"), "Density", optional=False)
            if not 0 < density < 30000:
                raise ModelError("Density must be between 0 and 30000 kg/m3.")
            materials[key] = {"name": str(value.get("name") or "Custom")[:80], "density": density}
    model["materials"] = materials

    model["estimated"] = sorted({c for c in incoming.get("estimated", model["estimated"])
                                 if c in scene.components and not scene.is_solid(c)})

    edits = {k.get("id"): k for k in incoming.get("links", [])}
    taken = {model["dummyRoot"]} - {""}
    for link in model["links"]:
        edit = edits.get(link["id"], link)
        link["name"] = unique(link_name(str(edit.get("name", link["name"]))), taken)
        if edit.get("collision") in COLLISIONS:
            link["collision"] = edit["collision"]
        mass = _number(edit.get("mass"), f"Mass of {link['name']}")
        if mass is not None and mass <= 0:
            raise ModelError(f"Mass of {link['name']} must be positive.")
        link["mass"] = mass
        inertial = edit.get("inertial")
        if inertial:
            value = {
                "mass": _number(inertial.get("mass"), "Mass", optional=False),
                "com": _vector(inertial.get("com"), "Centre of mass"),
                "inertia": _vector(inertial.get("inertia"), "Inertia", 6),
            }
            if value["mass"] <= 0:
                raise ModelError(f"Mass of {link['name']} must be positive.")
            inertial = value
        link["inertial"] = inertial or None

    edits = {k.get("id"): k for k in incoming.get("joints", [])}
    taken = set()
    for joint in model["joints"]:
        edit = edits.get(joint["id"], joint)
        joint["name"] = unique(link_name(str(edit.get("name", joint["name"])), "joint"), taken)
        if edit.get("type") in JOINT_TYPES:
            joint["type"] = edit["type"]
        joint["origin"] = _vector(edit.get("origin"), "Joint origin")
        joint["rpy"] = _vector(edit.get("rpy"), "Joint orientation")
        axis = edit.get("axis")
        if axis is not None:
            axis = _vector(axis, "Joint axis")
            length = float(np.linalg.norm(axis))
            if length < 1e-9:
                raise ModelError(f"The axis of {joint['name']} cannot be 0 0 0.")
            axis = [round(v / length, 12) for v in axis]
        joint["axis"] = axis
        limit = edit.get("limit") or {}
        joint["limit"] = {k: _number(limit.get(k), f"Limit '{k}' of {joint['name']}")
                          for k in ("lower", "upper", "effort", "velocity")}
        joint["confirmed"] = bool(edit.get("confirmed"))
    model["override"] = None
    carry_inertials(current, model)
    return model
