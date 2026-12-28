"""Build examples/demo_arm.step: a small arm with a two-finger gripper.

Run from the project folder:  python -m examples.make_demo_arm

The robot, all in millimetres, Z up:
  J1  base housing -> turret      rotates about Z   through (0, 0)
  J2  turret -> upper arm         rotates about Y   through x=0, z=175
  J3  upper arm -> forearm        rotates about Y   through x=0, z=425
  J4  gripper -> left finger      slides along Y
  J5  gripper -> right finger     slides along Y

The STEP file does not contain this list, as no STEP file does. Every part is
modelled in its own frame and then placed, as in a real CAD assembly. The
forearm deliberately has no material.
"""
from __future__ import annotations

import sys
from pathlib import Path

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf
from OCP.IFSelect import IFSelect_ReturnStatus
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

ALUMINIUM = ("Aluminium 6061", 2.70)
STEEL = ("Steel", 7.85)


def box(x0, x1, y0, y1, z0, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def cylinder(origin, direction, radius, height):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*origin), gp_Dir(*direction)), radius, height).Shape()


def fuse(first, *others):
    for other in others:
        first = BRepAlgoAPI_Fuse(first, other).Shape()
    clean = ShapeUpgrade_UnifySameDomain(first, True, True, False)
    clean.Build()
    return clean.Shape()


def cut(first, *others):
    for other in others:
        first = BRepAlgoAPI_Cut(first, other).Shape()
    return first


def place(x=0, y=0, z=0, rows=((1, 0, 0), (0, 1, 0), (0, 0, 1))):
    trsf = gp_Trsf()
    (a, b, c), (d, e, f), (g, h, i) = rows
    trsf.SetValues(a, b, c, x, d, e, f, y, g, h, i, z)
    return TopLoc_Location(trsf)


class Assembly:
    """Minimal helper around an XCAF document."""

    def __init__(self):
        self.document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
        XCAFDoc_DocumentTool.SetLengthUnit_s(self.document, 0.001)
        main = self.document.Main()
        self.shapes = XCAFDoc_DocumentTool.ShapeTool_s(main)
        self.colors = XCAFDoc_DocumentTool.ColorTool_s(main)
        self.materials = XCAFDoc_DocumentTool.MaterialTool_s(main)

    @staticmethod
    def name(label, text):
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(text, True))
        return label

    def part(self, name, shape, rgb, material=None):
        label = self.name(self.shapes.AddShape(shape, False), name)
        self.colors.SetColor(label, Quantity_Color(*rgb, Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorSurf)
        if material:
            self.materials.SetMaterial(
                label, TCollection_HAsciiString(material[0]), TCollection_HAsciiString(material[0]), material[1],
                TCollection_HAsciiString("density measure"), TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"))
        return label

    def group(self, name):
        return self.name(self.shapes.NewShape(), name)

    def put(self, parent, child, name, location=None):
        return self.name(self.shapes.AddComponent(parent, child, location or TopLoc_Location()), name)

    def write(self, path: Path, unit="MM"):
        self.shapes.UpdateAssemblies()
        Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
        writer = STEPCAFControl_Writer()
        Interface_Static.SetCVal_s("write.step.unit", unit)
        writer.SetNameMode(True)
        writer.SetColorMode(True)
        writer.SetMaterialMode(True)
        writer.Transfer(self.document)
        if writer.Write(str(path)) != IFSelect_ReturnStatus.IFSelect_RetDone:
            raise RuntimeError(f"could not write {path}")


def build() -> Assembly:
    asm = Assembly()
    graphite, orange, light, steel = (0.20, 0.23, 0.27), (0.93, 0.45, 0.13), (0.80, 0.83, 0.86), (0.62, 0.65, 0.69)

    corners = [(x, y) for x in (-90, 90) for y in (-90, 90)]
    plate = cut(box(-110, 110, -110, 110, 0, 15), *(cylinder((x, y, -1), (0, 0, 1), 4.5, 20) for x, y in corners))
    housing = cut(cylinder((0, 0, 0), (0, 0, 1), 60, 80), cylinder((0, 0, 30), (0, 0, 1), 25, 60))
    bolt = fuse(cylinder((0, 0, -15), (0, 0, 1), 4, 15), cylinder((0, 0, 0), (0, 0, 1), 7, 5))
    turret = cut(
        fuse(cylinder((0, 0, 0), (0, 0, 1), 55, 20), cylinder((0, 0, -45), (0, 0, 1), 25, 45),
             box(-30, 30, 25, 40, 20, 110), box(-30, 30, -40, -25, 20, 110)),
        cylinder((0, -50, 80), (0, 1, 0), 12, 100))
    upper_arm = cut(
        fuse(cylinder((0, 0, -24), (0, 0, 1), 28, 48), cylinder((0, 0, -39), (0, 0, 1), 12, 78),
             box(20, 232, -15, 15, -12, 12), cylinder((250, 0, -12), (0, 0, 1), 24, 24)),
        cylinder((250, 0, -20), (0, 0, 1), 10, 40))
    forearm = fuse(
        box(-20, 60, 13, 25, -20, 20), box(-20, 60, -25, -13, -20, 20), cylinder((0, -25, 0), (0, 1, 0), 10, 50),
        box(50, 200, -25, 25, -18, 18), box(200, 210, -50, 50, -25, 25))
    bracket = cut(fuse(box(0, 4, -50, 50, -25, 25), box(0, 40, 45, 50, -25, 25), box(0, 40, -50, -45, -25, 25)),
                  *(cylinder((25, -60, z), (0, 1, 0), 4, 120) for z in (-12, 12)))
    rod = cylinder((0, -50, 0), (0, 1, 0), 4, 100)
    finger = cut(fuse(box(-13, 13, 5, 20, -25, 25), box(13, 75, 5, 12, -8, 8)),
                 *(cylinder((0, 0, z), (0, 1, 0), 4, 30) for z in (-12, 12)))

    p_plate = asm.part("base_plate", plate, graphite, ALUMINIUM)
    p_housing = asm.part("base_housing", housing, graphite, ALUMINIUM)
    p_bolt = asm.part("bolt_M8x15", bolt, steel, STEEL)
    p_turret = asm.part("turret", turret, orange, ALUMINIUM)
    p_upper = asm.part("upper_arm", upper_arm, light, ALUMINIUM)
    p_forearm = asm.part("forearm", forearm, orange)  # no material on purpose
    p_bracket = asm.part("gripper_bracket", bracket, graphite, ALUMINIUM)
    p_rod = asm.part("guide_rod", rod, steel, STEEL)
    p_finger = asm.part("finger", finger, light, ALUMINIUM)

    base = asm.group("base_assembly")
    asm.put(base, p_plate, "base_plate-1")
    asm.put(base, p_housing, "base_housing-1", place(z=15))
    for index, (x, y) in enumerate(corners, 1):
        asm.put(base, p_bolt, f"bolt_M8x15-{index}", place(x, y, 15))

    gripper = asm.group("gripper_base")
    asm.put(gripper, p_bracket, "gripper_bracket-1")
    asm.put(gripper, p_rod, "guide_rod-1", place(25, 0, 12))
    asm.put(gripper, p_rod, "guide_rod-2", place(25, 0, -12))

    robot = asm.group("demo_arm")
    asm.put(robot, base, "base_assembly-1")
    asm.put(robot, p_turret, "turret-1", place(z=95))
    # The upper arm is modelled lying along its own X axis and is placed upright.
    asm.put(robot, p_upper, "upper_arm-1", place(z=175, rows=((0, -1, 0), (0, 0, -1), (1, 0, 0))))
    asm.put(robot, p_forearm, "forearm-1", place(z=425))
    asm.put(robot, gripper, "gripper_base-1", place(x=210, z=425))
    asm.put(robot, p_finger, "finger_left-1", place(x=235, z=425))
    asm.put(robot, p_finger, "finger_right-1", place(x=235, z=425, rows=((1, 0, 0), (0, -1, 0), (0, 0, -1))))
    return asm


if __name__ == "__main__":
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).with_name("demo_arm.step")
    build().write(target)
    print(f"wrote {target}")
