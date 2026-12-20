"""Split the robot-head STEP assembly into one STL per part instance.

    python step_to_parts.py fully-assembled-head.step --list         # print the tree
    python step_to_parts.py fully-assembled-head.step --out meshes   # write STLs + parts.json

Every STL is written in ASSEMBLY (world) coordinates, in millimetres, so the
Simscape model can place all of them at the same frame and only the joints move.
Needs OpenCASCADE:  pip install cadquery-ocp
"""
import argparse
import json
import os
import re
import sys

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID


def label_name(lab):
    attr = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return "?"


def bbox(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b)
    if b.IsVoid():
        return None
    lo, hi = b.CornerMin(), b.CornerMax()
    return [lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z()]


def get_color(ctool, lab, shape):
    c = Quantity_Color()
    for typ in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        try:
            found = ctool.GetColor_s(lab, typ, c)
        except Exception:
            found = False
        if found or ctool.GetColor(shape, typ, c):
            return [round(c.Red(), 3), round(c.Green(), 3), round(c.Blue(), 3)]
    return None


def walk(stool, ctool, lab, loc, path, out, inherited_color):
    """Depth-first walk; collects leaf parts with their world placement."""
    name = label_name(lab)
    if stool.IsReference_s(lab):
        ref = TDF_Label()
        stool.GetReferredShape_s(lab, ref)
        loc = loc.Multiplied(stool.GetLocation_s(lab))
        inst = name
        lab = ref
        name = label_name(lab)
    else:
        inst = name
    shape = stool.GetShape_s(lab)
    col = get_color(ctool, lab, shape) or inherited_color
    if stool.IsAssembly_s(lab):
        kids = TDF_LabelSequence()
        stool.GetComponents_s(lab, kids)
        for i in range(1, kids.Length() + 1):
            walk(stool, ctool, kids.Value(i), loc, path + [inst], out, col)
    else:
        world = shape.Moved(loc)
        solids = []
        exp = TopExp_Explorer(world, TopAbs_SOLID)
        while exp.More():
            solids.append(exp.Current())
            exp.Next()
        if len(solids) > 1:                       # multi-body part: one entry per body
            for k, so in enumerate(solids):
                out.append(dict(path=path + ["%s#%d" % (inst, k)], product=name,
                                shape=so, color=col))
        else:
            out.append(dict(path=path + [inst], product=name, shape=world, color=col))


def slug(s):
    return re.sub(r"[^A-Za-z0-9]+", "_", s).strip("_")[:60]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--out", default="meshes")
    ap.add_argument("--deflection", type=float, default=0.25, help="mesh tolerance, mm")
    a = ap.parse_args()

    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    rd.SetNameMode(True)
    if rd.ReadFile(a.step) != IFSelect_RetDone:
        sys.exit("cannot read " + a.step)
    rd.Transfer(doc)
    stool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ctool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    roots = TDF_LabelSequence()
    stool.GetFreeShapes(roots)
    parts = []
    for i in range(1, roots.Length() + 1):
        walk(stool, ctool, roots.Value(i), TopLoc_Location(), [], parts, None)

    for p in parts:
        p["bbox"] = bbox(p["shape"])

    if a.list:
        for i, p in enumerate(parts):
            b = p["bbox"]
            bs = "none" if b is None else "x[%7.1f %7.1f] y[%7.1f %7.1f] z[%7.1f %7.1f]" % (
                b[0], b[3], b[1], b[4], b[2], b[5])
            print("%3d %-70s %s %s" % (i, " / ".join(p["path"])[-70:], bs, p["color"]))
        return

    os.makedirs(a.out, exist_ok=True)
    meta, used = [], set()
    for i, p in enumerate(parts):
        if p["bbox"] is None:
            continue
        base = "%03d_%s" % (i, slug(p["path"][-1]))
        while base in used:
            base += "_"
        used.add(base)
        shp = p["shape"]
        BRepMesh_IncrementalMesh(shp, a.deflection, False, 0.5, True)
        w = StlAPI_Writer()
        w.ASCIIMode = False
        fn = os.path.join(a.out, base + ".stl")
        w.Write(shp, fn)
        meta.append(dict(index=i, file=base + ".stl", path=p["path"],
                         product=p["product"], bbox_mm=p["bbox"], color=p["color"]))
        print("wrote", fn)
    with open(os.path.join(a.out, "parts.json"), "w") as f:
        json.dump(meta, f, indent=1)


if __name__ == "__main__":
    main()
