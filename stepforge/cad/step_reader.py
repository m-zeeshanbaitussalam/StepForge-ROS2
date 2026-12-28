"""Read a STEP assembly with Open CASCADE's XCAF reader.

Everything OCCT returns here is in millimetres, whatever unit the file was
written in (OCCT converts on import). The conversion to metres happens once,
in `analyze.py`.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from OCP.IFSelect import IFSelect_ReturnStatus
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name, TDataStd_TreeNode
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_ShapeEnum
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFDoc import (
    XCAFDoc,
    XCAFDoc_ColorType,
    XCAFDoc_DocumentTool,
    XCAFDoc_Material,
    XCAFDoc_ShapeTool,
)

from .densities import Densities


class StepReadError(Exception):
    """The file cannot be used. The message is shown to the user as is."""


@dataclass
class Part:
    """One distinct part shape. Several components can share it."""

    key: str
    shape: TopoDS_Shape
    color: list[float] | None = None
    material: str | None = None
    density: float | None = None  # kg/m3, only when the STEP file states it


@dataclass
class Component:
    """One placed occurrence of a part in the assembly."""

    id: str
    name: str
    node: str
    part: str
    transform: np.ndarray  # 4x4, part frame -> assembly frame, millimetres
    color: list[float] | None = None


@dataclass
class Node:
    """One row of the CAD tree (assembly or part occurrence)."""

    id: str
    name: str
    parent: str | None
    kind: str  # "assembly" | "part"
    children: list[str] = field(default_factory=list)
    component: str | None = None


@dataclass
class StepModel:
    parts: dict[str, Part]
    components: list[Component]
    nodes: dict[str, Node]
    root: str
    header: dict


# Occurrence names that CAD exporters generate and that carry no meaning.
_MEANINGLESS = re.compile(
    r"^(NAUO\d+|=>\[.*\]|SOLID|COMPOUND|SHELL|ASSEMBLY|NONE|Open CASCADE STEP translator.*|\d+|\s*)$",
    re.I,
)


def check_file(path: Path) -> None:
    """Cheap checks that give a clear message before the CAD kernel runs."""
    size = path.stat().st_size
    if size == 0:
        raise StepReadError("The file is empty.")
    with path.open("rb") as handle:
        head = handle.read(4096)
        handle.seek(max(0, size - 4096))
        tail = handle.read()
    if b"ISO-10303-21" not in head:
        raise StepReadError(
            "This is not a STEP file: the ISO-10303-21 header is missing. "
            "In SolidWorks use File > Save As > STEP AP214 (*.step)."
        )
    if b"END-ISO-10303-21" not in tail:
        raise StepReadError(
            "The STEP file is truncated: its end marker is missing. Export it again from SolidWorks."
        )


def read_header(path: Path) -> dict:
    with path.open("rb") as handle:
        head = handle.read(16384).decode("latin-1")
    schema = re.search(r"FILE_SCHEMA\s*\(\s*\(\s*'([^']*)'", head)
    body = re.search(r"FILE_NAME\s*\((.*?)\)\s*;\s*FILE_SCHEMA", head, re.S)
    strings = re.findall(r"'((?:[^']|'')*)'", body.group(1)) if body else []
    origin = next((s for s in strings if "solidworks" in s.lower()), None)
    return {
        "schema": schema.group(1).strip() if schema else None,
        "system": origin or (strings[-2] if len(strings) >= 3 else None),
    }


def _label_name(label: TDF_Label) -> str:
    attribute = TDataStd_Name()
    if label.IsAttribute(TDataStd_Name.GetID_s()) and label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString().strip()
    return ""


def _matrix(location: TopLoc_Location) -> np.ndarray:
    trsf = location.Transformation()
    out = np.eye(4)
    for row in range(3):
        for col in range(4):
            out[row, col] = trsf.Value(row + 1, col + 1)
    return out


def _color(label: TDF_Label, tool) -> list[float] | None:
    color = Quantity_Color()
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if tool.GetColor_s(label, kind, color):
            return [round(v, 4) for v in color.Values(Quantity_TOC_sRGB)]
    return None


def _shape_color(shape: TopoDS_Shape, tool) -> list[float] | None:
    """Colours are often attached to the solid or to its faces, not to the product."""
    color = Quantity_Color()
    for level in (TopAbs_ShapeEnum.TopAbs_SOLID, TopAbs_ShapeEnum.TopAbs_FACE):
        votes: dict[tuple, int] = {}
        explorer = TopExp_Explorer(shape, level)
        while explorer.More():
            for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
                if tool.GetColor(explorer.Current(), kind, color):
                    key = tuple(round(v, 4) for v in color.Values(Quantity_TOC_sRGB))
                    votes[key] = votes.get(key, 0) + 1
                    break
            explorer.Next()
        if votes:
            return list(max(votes, key=votes.get))
    return None


def _material(label: TDF_Label, densities: Densities) -> tuple[str | None, float | None]:
    """Material name and density (kg/m3) when the exporter wrote them.

    SolidWorks normally writes neither.
    """
    # FindAttribute crashes the kernel bindings when the attribute is absent, so ask first.
    if not label.IsAttribute(XCAFDoc.MaterialRefGUID_s()):
        return None, None
    node = TDataStd_TreeNode()
    if not label.FindAttribute(XCAFDoc.MaterialRefGUID_s(), node) or not node.HasFather():
        return None, None
    father = node.Father()  # keep every intermediate object referenced from Python
    owner = father.Label()
    attribute = XCAFDoc_Material()
    if not owner.IsAttribute(XCAFDoc_Material.GetID_s()) or not owner.FindAttribute(XCAFDoc_Material.GetID_s(), attribute):
        return None, None
    text = attribute.GetName()
    density = attribute.GetDensity()
    name = text.ToCString().strip() if text is not None else ""
    return name or None, densities.resolve(density)


def _has_faces(shape: TopoDS_Shape) -> bool:
    return not shape.IsNull() and TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE).More()


def read_step(path: Path, progress=lambda fraction, message: None) -> StepModel:
    check_file(path)
    progress(0.02, "Reading STEP entities")

    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    reader.SetMatMode(True)
    Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
    if reader.ReadFile(str(path)) != IFSelect_ReturnStatus.IFSelect_RetDone:
        raise StepReadError("Open CASCADE could not parse this STEP file. It is corrupted or not a valid STEP file.")

    progress(0.25, "Building CAD geometry")
    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(document, 0.001)
    if not reader.Transfer(document):
        raise StepReadError("The STEP file was read, but it contains no geometry that can be converted.")

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    free = TDF_LabelSequence()
    shape_tool.GetFreeShapes(free)
    if free.Length() == 0:
        raise StepReadError("The STEP file contains no shapes.")

    densities = Densities(path)
    parts: dict[str, Part] = {}
    components: list[Component] = []
    nodes: dict[str, Node] = {}

    def new_node(name: str, parent: str | None, kind: str) -> Node:
        node = Node(id=f"n{len(nodes)}", name=name, parent=parent, kind=kind)
        nodes[node.id] = node
        if parent is not None:
            nodes[parent].children.append(node.id)
        return node

    def add_part_occurrence(key, shape, label, name, parent, matrix, color):
        if key not in parts:
            material, density = _material(label, densities) if label is not None else (None, None)
            own = _color(label, color_tool) if label is not None else None
            parts[key] = Part(key, shape, own or _shape_color(shape, color_tool), material, density)
        node = new_node(name, parent, "part")
        component = Component(f"c{len(components)}", name, node.id, key, matrix, color)
        node.component = component.id
        components.append(component)

    def walk(label: TDF_Label, parent: str | None, matrix: np.ndarray, color):
        target = label
        occurrence_name = _label_name(label)
        color = _color(label, color_tool) or color
        if XCAFDoc_ShapeTool.IsReference_s(label):
            target = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(label, target)
            matrix = matrix @ _matrix(XCAFDoc_ShapeTool.GetLocation_s(label))
        product_name = _label_name(target)
        name = occurrence_name if not _MEANINGLESS.match(occurrence_name) else product_name
        if _MEANINGLESS.match(name):
            name = path.stem if parent is None else f"part_{len(components) + 1}"

        if XCAFDoc_ShapeTool.IsAssembly_s(target):
            node = new_node(name, parent, "assembly")
            children = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(target, children, False)
            for index in range(1, children.Length() + 1):
                walk(children.Value(index), node.id, matrix, color)
            return

        shape = XCAFDoc_ShapeTool.GetShape_s(target)
        if not _has_faces(shape):
            return  # sketches, axes and reference geometry have no surface to mesh
        # A part label may carry its own placement; fold it into the transform.
        matrix = matrix @ _matrix(shape.Location())
        shape = shape.Located(TopLoc_Location())
        entry = str(target.Tag())
        solids = _solids(shape)
        if len(solids) > 1:
            # Multi-body part, or an assembly flattened on export. Keep bodies apart so
            # that they can be assigned to different links.
            node = new_node(name, parent, "assembly")
            for index, solid in enumerate(solids, 1):
                local = matrix @ _matrix(solid.Location())
                key = f"{entry}.{index}"
                add_part_occurrence(
                    key, solid.Located(TopLoc_Location()), target, f"{name}_body{index}", node.id, local, color
                )
                if parts[key].color is None or _color(target, color_tool) is None:
                    parts[key].color = _shape_color(solid, color_tool) or parts[key].color
            return
        add_part_occurrence(entry, shape, target, name, parent, matrix, color)

    if free.Length() == 1:
        walk(free.Value(1), None, np.eye(4), None)
        root = "n0"
    else:
        root = new_node(path.stem, None, "assembly").id
        for index in range(1, free.Length() + 1):
            walk(free.Value(index), root, np.eye(4), None)

    if not components:
        raise StepReadError(
            "The STEP file contains no solid or surface geometry. "
            "Check that the SolidWorks export was set to 'Solid/Surface geometry', not 'Wireframe'."
        )
    return StepModel(parts, components, nodes, root, read_header(path))


def _solids(shape: TopoDS_Shape) -> list[TopoDS_Shape]:
    out = []
    explorer = TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID)
    while explorer.More():
        out.append(explorer.Current())
        explorer.Next()
    return out
