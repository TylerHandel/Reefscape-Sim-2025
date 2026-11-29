"""STEP assembly tree with each node's bounding box (CAD coords, m): cadtree.py <in.step> <depth>"""
import sys
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.Interface import Interface_Static
step, depth = sys.argv[1], int(sys.argv[2])
Interface_Static.SetCVal_s("xstep.cascade.unit", "M")
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
rd = STEPCAFControl_Reader(); rd.SetNameMode(True)
assert rd.ReadFile(step) == 1
rd.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    n = TDataStd_Name()
    return n.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"
def show(lab, loc, d):
    ref = TDF_Label(); nm = name(lab)
    if st.IsReference_s(lab) and st.GetReferredShape_s(lab, ref):
        loc = loc.Multiplied(st.GetLocation_s(lab)); target = ref
    else: target = lab
    shape = st.GetShape_s(target).Moved(loc)
    bb = Bnd_Box(); BRepBndLib.Add_s(shape, bb, False)
    x0, y0, z0, x1, y1, z1 = bb.Get() if not bb.IsVoid() else (0,) * 6
    kids = TDF_LabelSequence()
    n = 0
    if st.IsAssembly_s(target):
        st.GetComponents_s(target, kids); n = kids.Length()
    print(f"{'  ' * d}{nm[:60]}  [{n}] x {x0:.3f}..{x1:.3f} y {y0:.3f}..{y1:.3f} z {z0:.3f}..{z1:.3f}", flush=True)
    if d < depth:
        for i in range(1, n + 1): show(kids.Value(i), loc, d + 1)
roots = TDF_LabelSequence(); st.GetFreeShapes(roots)
for i in range(1, roots.Length() + 1): show(roots.Value(i), TopLoc_Location(), 0)
