# Tessellate every leaf part of the STEP assembly into a mesh in the Gazebo frame
# (Z up, metres): G = (x, -z, y) / 1000. Saves meshes.pkl {name: (verts, faces, color, vol_mm3)}.
import sys, pickle, numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.Quantity import Quantity_Color
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True)
assert r.ReadFile(sys.argv[1]) == 1; r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

def name(lab):
    n = TDataStd_Name()
    return n.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"

def color(lab):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if ct.GetColor_s(lab, t, c): return (c.Red(), c.Green(), c.Blue())
    return None

def mesh(shape):
    BRepMesh_IncrementalMesh(shape, 0.08, False, 0.25, True)
    V, F, off = [], [], 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current()); loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            T = loc.Transformation()
            for i in range(1, tri.NbNodes()+1):
                p = tri.Node(i).Transformed(T); V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles()+1):
                a, b, c = tri.Triangle(i).Get()
                F.append((off+a-1, off+c-1, off+b-1) if rev else (off+a-1, off+b-1, off+c-1))
            off += tri.NbNodes()
        ex.Next()
    V = np.array(V) / 1000.0
    V = np.column_stack([V[:,0], -V[:,2], V[:,1]])   # CAD Y-up -> Gazebo Z-up
    return V, np.array(F, dtype=np.int64)

out = {}
def walk(lab, loc, inherited_col):
    if st.IsReference_s(lab):
        ref = TDF_Label(); st.GetReferredShape_s(lab, ref)
        walk(ref, loc.Multiplied(st.GetLocation_s(lab)), color(lab) or inherited_col); return
    if st.IsAssembly_s(lab):
        kids = TDF_LabelSequence(); st.GetComponents_s(lab, kids)
        for i in range(1, kids.Length()+1): walk(kids.Value(i), loc, color(lab) or inherited_col)
        return
    shp = st.GetShape_s(lab).Moved(loc)
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shp, g)
    nm = name(lab); k = nm; i = 1
    while k in out: k = f"{nm}#{i}"; i += 1
    V, F = mesh(shp)
    out[k] = (V, F, color(lab) or inherited_col, g.Mass())
    print(f"{k[:40]:40s} tris={len(F)}")

roots = TDF_LabelSequence(); st.GetFreeShapes(roots)
for i in range(1, roots.Length()+1): walk(roots.Value(i), TopLoc_Location(), None)
pickle.dump(out, open(sys.argv[2], "wb"))
