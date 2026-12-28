"""Per-part geometry: tessellation, mass properties and analytic surfaces."""
from __future__ import annotations

import math

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_SurfaceType
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_Orientation, TopAbs_ShapeEnum
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound, TopoDS_Face, TopoDS_Shape

# Chord error as a fraction of the part's diagonal, limits in mm, angle in rad.
QUALITY = {
    "low": (0.006, 0.05, 2.0, 0.6),
    "medium": (0.002, 0.02, 0.8, 0.35),
    "high": (0.0007, 0.01, 0.25, 0.18),
}


def faces_of(shape: TopoDS_Shape) -> list[TopoDS_Face]:
    out = []
    explorer = TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE)
    while explorer.More():
        out.append(TopoDS.Face_s(explorer.Current()))
        explorer.Next()
    return out


def rough_diagonal(shape: TopoDS_Shape) -> float:
    """Fast size estimate used to pick the mesh tolerance, in mm."""
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    return 0.0 if box.IsVoid() else box.CornerMin().Distance(box.CornerMax())


def tessellate(shape: TopoDS_Shape, diagonal: float, quality: str) -> tuple[np.ndarray, np.ndarray]:
    """Triangles of a shape in mm. Vertices are not shared between faces, so edges stay crisp."""
    ratio, low, high, angle = QUALITY[quality]
    deflection = min(max(diagonal * ratio, low), high)
    BRepMesh_IncrementalMesh(shape, deflection, False, angle, True)
    vertices, triangles, offset = [], [], 0
    for face in faces_of(shape):
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None:
            continue
        trsf = location.Transformation()
        identity = location.IsIdentity()
        points = np.empty((mesh.NbNodes(), 3))
        for index in range(1, mesh.NbNodes() + 1):
            node = mesh.Node(index)
            if not identity:
                node = node.Transformed(trsf)
            points[index - 1] = (node.X(), node.Y(), node.Z())
        flip = face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED
        indices = np.empty((mesh.NbTriangles(), 3), dtype=np.int64)
        for index in range(1, mesh.NbTriangles() + 1):
            a, b, c = mesh.Triangle(index).Get()
            indices[index - 1] = (a, c, b) if flip else (a, b, c)
        vertices.append(points)
        triangles.append(indices - 1 + offset)
        offset += len(points)
    if not vertices:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64)
    points, indices = np.concatenate(vertices), np.concatenate(triangles)
    a, b, c = (points[indices[:, k]] for k in range(3))
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    return points, indices[area > 1e-9]


def close_surfaces(shape: TopoDS_Shape) -> TopoDS_Shape | None:
    """Sew loose faces into solids when they really enclose a volume, else None.

    Downloaded models of motors and sensors are often a set of faces without a solid.
    """
    if TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID).More():
        return None
    sewing = BRepBuilderAPI_Sewing(0.02)  # mm
    sewing.Add(shape)
    sewing.Perform()
    explorer = TopExp_Explorer(sewing.SewedShape(), TopAbs_ShapeEnum.TopAbs_FACE)
    count = 0
    while explorer.More():
        count, _ = count + 1, explorer.Next()
    compound, builder, boxes, used = TopoDS_Compound(), BRep_Builder(), [], 0
    builder.MakeCompound(compound)
    explorer = TopExp_Explorer(sewing.SewedShape(), TopAbs_ShapeEnum.TopAbs_SHELL)
    while explorer.More():
        shell = TopoDS.Shell_s(explorer.Current())
        explorer.Next()
        if not BRep_Tool.IsClosed_s(shell):
            return None
        solid = BRepBuilderAPI_MakeSolid(shell).Solid()
        BRepLib.OrientClosedSolid_s(solid)
        builder.Add(compound, solid)
        used += len(faces_of(shell))
        box = Bnd_Box()
        BRepBndLib.Add_s(shell, box)
        low, high = box.CornerMin(), box.CornerMax()
        boxes.append(((low.X(), low.Y(), low.Z()), (high.X(), high.Y(), high.Z())))
    if not boxes or used < count:
        return None
    for i, (low, high) in enumerate(boxes):  # one shell inside another may be a cavity: do not guess
        for j, (other_low, other_high) in enumerate(boxes):
            if i != j and all(a >= b for a, b in zip(low, other_low)) and all(a <= b for a, b in zip(high, other_high)):
                return None
    return compound


def mass_properties(shape: TopoDS_Shape) -> dict | None:
    """Exact volume (mm3), centroid (mm) and unit-density inertia (mm5) of a closed solid.

    Returns None when the shape is not a solid: a surface model has no volume,
    and inventing one would give false inertia.
    """
    if not TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID).More():
        return None
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props, True)  # closed shells only
    volume = props.Mass()
    if not math.isfinite(volume) or volume <= 1e-6:
        return None
    centre = props.CentreOfMass()
    matrix = props.MatrixOfInertia()  # about the centre of mass
    inertia = np.array([[matrix.Value(r, c) for c in (1, 2, 3)] for r in (1, 2, 3)])
    return {
        "volume": volume,
        "com": np.array([centre.X(), centre.Y(), centre.Z()]),
        "inertia": (inertia + inertia.T) / 2,
    }


def analytic_faces(shape: TopoDS_Shape) -> tuple[list[dict], list[dict]]:
    """Cylinders and planes of a part, in mm in the part frame.

    Half cylinders (SolidWorks splits every full cylinder in two) are merged.
    """
    cylinders: list[dict] = []
    planes: list[dict] = []
    for face in faces_of(shape):
        surface = BRepAdaptor_Surface(face, True)
        kind = surface.GetType()
        reversed_face = face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED
        if kind == GeomAbs_SurfaceType.GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            axis = cylinder.Axis()
            origin = np.array([axis.Location().X(), axis.Location().Y(), axis.Location().Z()])
            direction = np.array([axis.Direction().X(), axis.Direction().Y(), axis.Direction().Z()])
            u0, u1, v0, v1 = BRepTools.UVBounds_s(face)
            # The natural normal points away from the axis for a direct frame.
            outward = cylinder.Position().Direct() != reversed_face
            _merge_cylinder(cylinders, origin, direction, cylinder.Radius(), v0, v1, abs(u1 - u0), not outward)
        elif kind == GeomAbs_SurfaceType.GeomAbs_Plane:
            plane = surface.Plane()
            normal = plane.Axis().Direction()
            normal = np.array([normal.X(), normal.Y(), normal.Z()])
            if plane.Position().Direct() == reversed_face:
                normal = -normal
            props = GProp_GProps()
            BRepGProp.SurfaceProperties_s(face, props)
            box = Bnd_Box()
            BRepBndLib.Add_s(face, box)
            centre, lo, hi = props.CentreOfMass(), box.CornerMin(), box.CornerMax()
            planes.append({
                "normal": normal,
                "centre": np.array([centre.X(), centre.Y(), centre.Z()]),
                "area": props.Mass(),
                "lo": np.array([lo.X(), lo.Y(), lo.Z()]),
                "hi": np.array([hi.X(), hi.Y(), hi.Z()]),
            })
    # Fillets are partial cylinders. Only near-complete ones can guide a rotation.
    cylinders = [c for c in cylinders if c["sweep"] > math.radians(200)]
    return cylinders, planes


def _merge_cylinder(cylinders, origin, direction, radius, v0, v1, sweep, hole):
    # Canonical direction so that identical axes compare equal.
    lead = next(k for k in range(3) if abs(direction[k]) > 1e-6)
    if direction[lead] < 0:
        direction, v0, v1 = -direction, -v1, -v0
    base = origin - direction * float(origin @ direction)
    start, end = float(origin @ direction) + v0, float(origin @ direction) + v1
    for other in cylinders:
        if (
            other["hole"] == hole
            and abs(other["radius"] - radius) < 1e-3
            and np.linalg.norm(other["direction"] - direction) < 1e-4
            and np.linalg.norm(other["base"] - base) < 1e-2
            and start <= other["end"] + 1e-3
            and end >= other["start"] - 1e-3
        ):
            overlap = min(end, other["end"]) - max(start, other["start"])
            if overlap > 0.5 * min(end - start, other["end"] - other["start"]):
                other["sweep"] = min(other["sweep"] + sweep, 2 * math.pi)
            other["start"], other["end"] = min(start, other["start"]), max(end, other["end"])
            return
    cylinders.append({
        "base": base, "direction": direction, "radius": radius,
        "start": start, "end": end, "sweep": sweep, "hole": hole,
    })
