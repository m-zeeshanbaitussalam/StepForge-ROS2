"""Check URDF text. Works on any URDF, generated or edited by hand."""
from __future__ import annotations

import math
import re

import numpy as np
from lxml import etree

from .urdf import parse

TYPES = {"fixed", "revolute", "continuous", "prismatic", "floating", "planar"}


class Issues(list):
    def add(self, level, code, message, node=None, element=None):
        self.append({"level": level, "code": code, "message": message,
                     "line": node.sourceline if node is not None else None, "element": element})


def _numbers(text, count):
    try:
        values = [float(v) for v in (text or "").split()]
    except ValueError:
        return None
    return values if len(values) == count and all(map(math.isfinite, values)) else None


def validate(text: str, meshes: set[str], package: str) -> list[dict]:
    """Issues with level 'error' (the URDF will not load or is wrong), 'warning' or 'info'.

    `meshes` are the file names that will exist in the package's meshes folder.
    """
    issues = Issues()
    try:
        root = parse(text)
    except etree.XMLSyntaxError as error:
        issues.append({"level": "error", "code": "xml", "message": f"XML syntax: {error.msg}",
                       "line": error.lineno, "element": None})
        return issues
    if root.tag != "robot":
        issues.add("error", "root", f"The root element must be <robot>, not <{root.tag}>.", root)
        return issues
    if not (root.get("name") or "").strip():
        issues.add("error", "robot_name", "<robot> needs a name.", root)

    links: dict[str, etree._Element] = {}
    joints: dict[str, etree._Element] = {}
    for tag, table in (("link", links), ("joint", joints)):
        for node in root.findall(tag):
            name = node.get("name")
            if not name:
                issues.add("error", f"{tag}_name", f"A <{tag}> has no name.", node)
            elif name in table:
                issues.add("error", f"duplicate_{tag}",
                           f"Duplicate {tag} name '{name}' (first used on line {table[name].sourceline}).", node, name)
            else:
                table[name] = node
                if not re.fullmatch(r"[A-Za-z0-9_\-./]+", name):
                    issues.add("warning", "name_characters",
                               f"'{name}' contains characters that TF and many ROS tools reject.", node, name)
    if not links:
        issues.add("error", "no_links", "The robot has no links.", root)
        return issues

    _check_tree(issues, root, links, joints)
    for name, node in joints.items():
        _check_joint(issues, name, node, joints)
    for name, node in links.items():
        _check_link(issues, name, node, meshes, package)
    for node in root.iter("origin"):
        for key in ("xyz", "rpy"):
            if node.get(key) is not None and _numbers(node.get(key), 3) is None:
                issues.add("error", "origin", f"origin {key}=\"{node.get(key)}\" must be three numbers.", node)
    order = {"error": 0, "warning": 1, "info": 2}
    return sorted(issues, key=lambda i: (order[i["level"]], i["line"] or 0))


def _check_tree(issues, root, links, joints):
    parent_of: dict[str, tuple[str, str]] = {}
    for name, node in joints.items():
        ends = {}
        for tag in ("parent", "child"):
            end = node.find(tag)
            target = end.get("link") if end is not None else None
            if not target:
                issues.add("error", f"missing_{tag}", f"Joint '{name}' has no <{tag} link=\"...\"/>.", node, name)
            elif target not in links:
                issues.add("error", f"unknown_{tag}", f"Joint '{name}': {tag} link '{target}' does not exist.", end, name)
            else:
                ends[tag] = target
        if len(ends) < 2:
            continue
        if ends["parent"] == ends["child"]:
            issues.add("error", "self_parent", f"Joint '{name}' connects '{ends['child']}' to itself.", node, name)
        elif ends["child"] in parent_of:
            issues.add("error", "two_parents",
                       f"Link '{ends['child']}' has two parents: joints '{parent_of[ends['child']][1]}' and '{name}'.",
                       node, name)
        else:
            parent_of[ends["child"]] = (ends["parent"], name)

    looped = set()
    for start in links:
        path, key = [], start
        while key in parent_of and key not in path and key not in looped:
            path.append(key)
            key = parent_of[key][0]
        if key in path:
            loop = path[path.index(key):]
            looped.update(loop)
            issues.add("error", "loop", "Closed loop: " + " > ".join(reversed(loop + [key]))
                       + ". URDF only supports trees.", joints[parent_of[key][1]], parent_of[key][1])
        elif key in looped:
            looped.update(path)
    roots = [k for k in links if k not in parent_of]
    if len(roots) > 1:
        for extra in roots[1:]:
            issues.add("error", "disconnected",
                       f"Link '{extra}' is not connected. A URDF needs exactly one base link, "
                       f"and '{roots[0]}' already is one.", links[extra], extra)
    if len(roots) == 1 and links[roots[0]].find("inertial") is not None and len(links) > 1:
        issues.add("info", "root_inertia",
                   f"The base link '{roots[0]}' has an inertia. robot_state_publisher prints a harmless KDL warning; "
                   "set a dummy root link to avoid it.", links[roots[0]], roots[0])


def _check_joint(issues, name, node, joints):
    kind = node.get("type")
    if kind not in TYPES:
        issues.add("error", "joint_type", f"Joint '{name}' has an unknown type '{kind}'.", node, name)
        return
    if kind not in ("revolute", "continuous", "prismatic"):
        return
    axis = node.find("axis")
    values = _numbers(axis.get("xyz"), 3) if axis is not None else None
    if axis is None:
        issues.add("error", "axis_missing", f"Joint '{name}' ({kind}) has no axis. Choose one in the joint panel.",
                   node, name)
    elif values is None:
        issues.add("error", "axis", f"Joint '{name}': the axis must be three numbers.", axis, name)
    elif abs(np.linalg.norm(values) - 1) > 1e-3:
        level = "error" if np.linalg.norm(values) < 1e-9 else "warning"
        issues.add(level, "axis", f"Joint '{name}': the axis is {'zero' if level == 'error' else 'not a unit vector'}.",
                   axis, name)
    limit = node.find("limit")
    if kind != "continuous":
        required = ("lower", "upper", "effort", "velocity")
        missing = [k for k in required if limit is None or limit.get(k) is None]
        if missing:
            issues.add("error", "limit_missing",
                       f"Joint '{name}' ({kind}) needs limits. Missing: {', '.join(missing)}.",
                       limit if limit is not None else node, name)
    if limit is not None:
        numbers = {k: _numbers(limit.get(k), 1) for k in ("lower", "upper", "effort", "velocity") if limit.get(k) is not None}
        for key, value in numbers.items():
            if value is None:
                issues.add("error", "limit", f"Joint '{name}': limit {key} is not a number.", limit, name)
        low, high = numbers.get("lower"), numbers.get("upper")
        if low and high and low[0] >= high[0]:
            issues.add("error", "limit_order", f"Joint '{name}': the lower limit must be below the upper limit.", limit, name)
        if kind == "prismatic" and low and high and high[0] - low[0] > 10:
            issues.add("warning", "limit_units", f"Joint '{name}' travels more than 10 m. Prismatic limits are in metres.",
                       limit, name)
        if kind == "revolute" and low and high and high[0] - low[0] > 4 * math.pi + 1e-6:
            issues.add("warning", "limit_units", f"Joint '{name}' turns more than two revolutions. Limits are in radians.",
                       limit, name)
        for key in ("effort", "velocity"):
            if numbers.get(key) and numbers[key][0] <= 0:
                issues.add("warning", "limit_zero", f"Joint '{name}': {key} is {numbers[key][0]:g}, so controllers cannot move it.",
                           limit, name)
    mimic = node.find("mimic")
    if mimic is not None and mimic.get("joint") not in joints:
        issues.add("error", "mimic", f"Joint '{name}' mimics '{mimic.get('joint')}', which does not exist.", mimic, name)


def _check_link(issues, name, node, meshes, package):
    for tag in ("visual", "collision"):
        for shape in node.findall(tag):
            geometry = shape.find("geometry")
            body = next((c for c in geometry if isinstance(c.tag, str)), None) if geometry is not None else None
            if body is None:
                issues.add("error", "geometry", f"Link '{name}': <{tag}> has no geometry.", shape, name)
            elif body.tag == "mesh":
                _check_mesh(issues, name, body, meshes, package)
            elif body.tag in ("box", "cylinder", "sphere"):
                needed = {"box": [("size", 3)], "cylinder": [("radius", 1), ("length", 1)], "sphere": [("radius", 1)]}
                for key, count in needed[body.tag]:
                    values = _numbers(body.get(key), count)
                    if values is None or min(values) <= 0:
                        issues.add("error", "size", f"Link '{name}': {body.tag} needs a positive {key}.", body, name)
            else:
                issues.add("error", "geometry", f"Link '{name}': unknown geometry <{body.tag}>.", body, name)

    inertial = node.find("inertial")
    if inertial is None:
        if node.find("visual") is not None:
            issues.add("warning", "no_inertial",
                       f"Link '{name}' has no inertial. RViz works, but physics simulators ignore or reject this link.",
                       node, name)
        return
    mass_node, tensor = inertial.find("mass"), inertial.find("inertia")
    mass = _numbers(mass_node.get("value"), 1) if mass_node is not None else None
    if mass is None or mass[0] <= 0:
        issues.add("error", "mass", f"Link '{name}': the mass must be a positive number.", inertial, name)
    keys = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
    values = [_numbers(tensor.get(k), 1) if tensor is not None else None for k in keys]
    if any(v is None for v in values):
        issues.add("error", "inertia", f"Link '{name}': the inertia needs numeric {', '.join(keys)}.", inertial, name)
        return
    ixx, ixy, ixz, iyy, iyz, izz = (v[0] for v in values)
    principal = np.linalg.eigvalsh([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    if principal[0] <= 0:
        issues.add("error", "inertia", f"Link '{name}': the inertia matrix is not positive definite.", tensor, name)
    elif principal[0] + principal[1] < principal[2] * (1 - 1e-6):
        issues.add("error", "inertia",
                   f"Link '{name}': no real body can have this inertia (triangle inequality).", tensor, name)


def _check_mesh(issues, name, body, meshes, package):
    filename = body.get("filename") or ""
    match = re.fullmatch(r"package://([^/]+)/(.+)", filename)
    if not match:
        issues.add("error", "mesh_path",
                   f"Link '{name}': mesh path '{filename}' must look like package://{package}/meshes/file.stl.", body, name)
    elif match.group(1) != package:
        issues.add("error", "mesh_package",
                   f"Link '{name}': the mesh points to package '{match.group(1)}', but this package is '{package}'.", body, name)
    elif not match.group(2).startswith("meshes/") or match.group(2)[7:] not in meshes:
        issues.add("error", "mesh_missing", f"Link '{name}': mesh file '{match.group(2)}' does not exist.", body, name)
    if body.get("scale") is not None:
        scale = _numbers(body.get("scale"), 3)
        if scale is None:
            issues.add("error", "scale", f"Link '{name}': mesh scale must be three numbers.", body, name)
        elif any(abs(v - 1) > 1e-9 for v in scale):
            issues.add("warning", "scale", f"Link '{name}': the exported meshes are already in metres, so a scale of "
                       f"{body.get('scale')} makes them the wrong size.", body, name)


def model_issues(scene, model) -> list[dict]:
    """Decisions the user still has to take. They never block the export."""
    issues = Issues()
    root = next(k["name"] for k in model["links"] if k["id"] == model["root"])
    if not model["rootConfirmed"] and len(model["links"]) > 1:
        issues.add("info", "root_assumed", f"'{root}' was assumed to be the base link. Confirm it or choose another one.",
                   element=root)
    for joint in model["joints"]:
        if not joint["confirmed"]:
            issues.add("warning", "unconfirmed",
                       f"Joint '{joint['name']}' is an unconfirmed fixed placeholder.", element=joint["name"])
    for text in scene.analysis["warnings"]:
        issues.add("info", "cad", text)
    return issues
