"""Geometry helpers shared by the MASCOT CAD scripts (OCP 8.0.1, units mm).

Copied unchanged from the original R14 build library; only the helpers used by
the current audits, exports, revisions and simulation asset export are kept."""
import math
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax1, gp_Ax2, gp_Vec, gp_Trsf
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone, BRepPrimAPI_MakePrism
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location

def box(x0, x1, y0, y1, z0, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(min(x0, x1), min(y0, y1), min(z0, z1)), abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)).Shape()
def cylz(x, y, z0, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r, h).Shape()
def cyly(x, y0, z, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y0, z), gp_Dir(0, 1, 0)), r, h).Shape()
def cylx(x0, y, z, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x0, y, z), gp_Dir(1, 0, 0)), r, h).Shape()
def conex(x0, y, z, r0, r1, h): return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x0, y, z), gp_Dir(1, 0, 0)), r0, r1, h).Shape()
def conez(x, y, z0, r0, r1, h): return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r0, r1, h).Shape()
def prism(pts, vec):
    pg = BRepBuilderAPI_MakePolygon()
    for p in pts: pg.Add(gp_Pnt(*p))
    pg.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(pg.Wire()).Face(), gp_Vec(*vec)).Shape()
def prism_xz(pts, y0, y1): return prism([(x, y0, z) for x, z in pts], (0, y1 - y0, 0))
def prism_xy(pts, z0, z1): return prism([(x, y, z0) for x, y in pts], (0, 0, z1 - z0))
def _bool(a, b, cls):
    op = cls(a, b); op.Build()
    if not op.IsDone(): raise RuntimeError('boolean failed ' + cls.__name__)
    s = op.Shape()
    if not BRepCheck_Analyzer(s).IsValid(): raise RuntimeError('invalid boolean result ' + cls.__name__)
    return s
def fuse(a, *bs):
    for b in bs: a = _bool(a, b, BRepAlgoAPI_Fuse)
    return a
def cut(a, *bs):
    for b in bs: a = _bool(a, b, BRepAlgoAPI_Cut)
    return a
def common(a, b): return _bool(a, b, BRepAlgoAPI_Common)
def common_volume(a, b):
    op = BRepAlgoAPI_Common(a, b); op.SetRunParallel(False); op.Build()
    if not op.IsDone(): return None
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(op.Shape(), g); return g.Mass()
def move(s, dx=0, dy=0, dz=0):
    t = gp_Trsf(); t.SetTranslation(gp_Vec(dx, dy, dz)); return BRepBuilderAPI_Transform(s, t, True).Shape()
def rot(s, origin, axis, deg):
    t = gp_Trsf(); t.SetRotation(gp_Ax1(gp_Pnt(*origin), gp_Dir(*axis)), math.radians(deg)); return BRepBuilderAPI_Transform(s, t, True).Shape()
def mirror_y(s):
    t = gp_Trsf(); t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))); return BRepBuilderAPI_Transform(s, t, True).Shape()
def volume(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return g.Mass()
def bounds(s):
    b = Bnd_Box(); BRepBndLib.AddOptimal_s(s, b, False, False)
    return [b.GetXMin(), b.GetYMin(), b.GetZMin(), b.GetXMax(), b.GetYMax(), b.GetZMax()]
def n_solids(s):
    ex = TopExp_Explorer(s, TopAbs_SOLID); n = 0
    while ex.More(): n += 1; ex.Next()
    return n
def sy_range(sy, a, b):
    lo, hi = sorted((sy * a, sy * b)); return lo, hi
def export_step(path, shapes, label):
    """Write {name: shape} as one named STEP assembly (read back by step_io.read_parts).
    Same writer as the original build library, taking the shapes as a dict."""
    d = TDocStd_Document(TCollection_ExtendedString(label)); st = XCAFDoc_DocumentTool.ShapeTool_s(d.Main())
    top = st.NewShape(); TDataStd_Name.Set_s(top, TCollection_ExtendedString(label))
    for n, s in shapes.items():
        lab = st.AddShape(s, False); TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n)); st.AddComponent(top, lab, TopLoc_Location())
    st.UpdateAssemblies(); w = STEPCAFControl_Writer(); assert w.Transfer(d); tmp = path.with_suffix('.pending.step')
    assert int(w.Write(str(tmp))) == 1; tmp.replace(path)
