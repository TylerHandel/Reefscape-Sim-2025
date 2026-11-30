"""STEP robot -> per-link visual GLBs (fine tessellation, normals from the true surfaces) and a
physics spec (convex hulls of rigid parts, detected rollers).

usage: cadimport.py <in.step> <spec.json> <outdir>

spec.json:
  {"frame": [[3x3 rows: robot axes in CAD coords]], "origin": [x,y,z] (CAD, robot center on carpet),
   "links": [{"name": "intake", "match": ["A-0300 Intake"], "origin": [x,y,z robot frame at CAD pose],
              "rot": angle about z (rad) of the link frame at CAD pose}],
   "skip": [regexes: hardware not worth drawing], "drop": [[regex, why, (box: x0,x1,y0,y1,z0,z1 robot
   frame, where its middle is)]: parts that aren't the robot's (a game piece, a field element, a
   placeholder) left out, each counted],
   "spin": [regexes: parts (full name path) that turn with a roller although not named as wheels],
   "drive": [regexes: parts that may be swerve wheels although not named as wheels],
   "steer": [regexes: the parts of a swerve module that steer with its wheel (its fork)],
   "spin_as": [[regex, the sim's roller group, +1/-1/"z"]: what runs a roller where the sim's rollers
   aren't laid out as the CAD's],
   "min_part": 0.012}

Every roller (a part named as a wheel, star, roller..., or matched by "spin"), with the round parts on
its axis next to it (hubs, hex shafts, pulleys, spacers, tubes), is a node of its own in its link's
GLB, its extras {"spin": {"axis", "center" (link frame), "radius", "half" (half its length along the
axis), "drive" (a swerve wheel), "parts", ...}}: the app turns it about that axis (spinparts.py). Its
vertices stay in the link's frame (the node's transform is the identity), so every tool treats all
meshes alike.
"""
import json, math, os, re, sys

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.Interface import Interface_Static
from OCP.BRepTools import BRepTools
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import glbio, spinparts

step, spec_path, outdir = sys.argv[1], sys.argv[2], sys.argv[3]
spec = json.load(open(spec_path))
os.makedirs(outdir, exist_ok=True)
F = spec["frame"]
O = spec["origin"]
skip = [re.compile(p, re.I) for p in spec.get("skip", [])]
drop = [(re.compile(d[0], re.I), d[1], d[2] if len(d) > 2 else None) for d in spec.get("drop", [])]
dropped_by = {d[1]: 0 for d in spec.get("drop", [])}
MIN_PART = spec.get("min_part", 0.012)

Interface_Static.SetCVal_s("xstep.cascade.unit", "M")
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
rd = STEPCAFControl_Reader()
rd.SetColorMode(True); rd.SetNameMode(True)
assert rd.ReadFile(step) == 1, "read failed"
rd.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

def name_of(lab):
    n = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), n):
        return n.Get().ToExtString()
    return "?"

def color_of(lab, shape=None):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if ct.GetColor_s(lab, t, c):
            return (c.Red(), c.Green(), c.Blue())
        if shape is not None and ct.GetColor(shape, t, c):
            return (c.Red(), c.Green(), c.Blue())
    return None

def to_robot(p):
    d = (p[0] - O[0], p[1] - O[1], p[2] - O[2])
    return tuple(F[i][0] * d[0] + F[i][1] * d[1] + F[i][2] * d[2] for i in range(3))

def rot_robot(v):
    return tuple(F[i][0] * v[0] + F[i][1] * v[1] + F[i][2] * v[2] for i in range(3))

links = spec["links"]
def link_affine(L):
    """CAD point -> link frame: q = A p + b"""
    Fm = np.array(F, dtype=float); lo = np.array(L["origin"], dtype=float); r = -L.get("rot", 0.0)
    Rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    A = Rz @ Fm
    return A, -Rz @ (Fm @ np.array(O, dtype=float) + lo)
HULL_DIRS = np.array([(math.cos(t) * math.cos(p), math.sin(p), math.sin(t) * math.cos(p)) for t in [i * math.pi / 6 for i in range(12)] for p in (-1.2, -0.6, 0, 0.6, 1.2)] + [(0, 1, 0), (0, -1, 0)])
heavy = []
kept = [0, 0]
rounds = [0, 0, 0]
# (a turning part's rim seen along its axis, kept as it is: its outermost vertex in each of this many
# sectors about its axis, where that's within RIM_BAND (m, share of its radius) of its radius)
RIM_BINS, RIM_BAND = 720, (0.0005, 0.03)
parts_out = []
PARTSONLY = bool(os.environ.get("PARTSONLY"))
import fast_simplification
from scipy.spatial import cKDTree
def decimate(P, N, T, target, agg=7.0, rim=None):
    """fewer triangles, keeping each surface's own normals: the part welded, simplified, and each new
    corner given the normal of the nearest original vertex on a surface facing the same way (so sharp
    edges stay sharp and curved surfaces stay smooth). The simplifier works in millimetres: it takes
    the cheapest collapses first only above an error threshold of its own (absolute, about 1e-9 at
    first), and in metres every collapse is under it, so it took them in any order (a 4 in wheel's rim
    came out a pentagon). `agg` lower: more of the error order kept (5 for a part that turns).
    rim (axis, middle, radius) of a part that turns: its rim seen along its axis (the outermost vertex
    in each of RIM_BINS sectors about it, where that's near its radius, with the triangles round it)
    kept as it is, so it stays round as it turns; the rest thinned up to it."""
    if len(T) <= target: return P, N, T
    key = np.round(P / 2e-5).astype(np.int64)
    _, inv, = np.unique(key, axis=0, return_inverse=True)[0:2]
    inv = inv.reshape(-1)
    W = np.zeros((inv.max() + 1, 3)); W[inv] = P
    TW = inv[T]
    TW = TW[(TW[:, 0] != TW[:, 1]) & (TW[:, 1] != TW[:, 2]) & (TW[:, 0] != TW[:, 2])]
    band = np.zeros((0, 3), np.int64)
    if rim is not None:
        ax, mid, rad = rim
        # (its rim seen along its axis: in each of RIM_BINS sectors about it, the vertex farthest from
        # it, and the triangles round each of those)
        X = W - mid; Q = X - np.outer(X @ ax, ax); rr = np.linalg.norm(Q, axis=1)
        u = np.cross(ax, [1.0, 0, 0] if abs(ax[0]) < 0.9 else [0, 1.0, 0]); u /= np.linalg.norm(u)
        b = ((np.arctan2(Q @ np.cross(ax, u), Q @ u) / (2 * np.pi) + 0.5) * RIM_BINS).astype(np.int64) % RIM_BINS
        o = np.lexsort((-rr, b)); first = o[np.r_[True, b[o][1:] != b[o][:-1]]]
        out = np.zeros(len(W), bool); out[first] = True
        # (those at its rim, within RIM_BAND of its radius: a star's tips, not its sides)
        out &= rr >= rad - max(RIM_BAND[0], RIM_BAND[1] * rad)
        inb = out[TW].any(axis=1)
        band, TW = TW[inb], TW[~inb]
        # (the rest to the budget, the band on top of it)
        if len(TW) <= target: return P, N, T
    def simp(W, TW, agg):
        # (the band's inner edge is the rest's border: kept where it is, so they still meet)
        P2, T2 = fast_simplification.simplify(W * 1000.0, TW.astype(np.int32), target_reduction=1.0 - target / len(TW), agg=agg, preserve_border=rim is not None)
        return P2.astype(np.float64) / 1000.0, T2.astype(np.int64)
    try:
        P2, T2 = simp(W, TW, agg)
        # (a turning part the simplifier can't thin (a finely meshed star's slivers: every collapse
        # would flip one): the rest's vertices welded on a grid (0.1 to 0.8 mm), the rim's left as
        # they are, and thinned again)
        for cell in ((0.0001, 0.0002, 0.0004, 0.0008) if rim is not None else ()):
            if len(T2) <= 1.25 * target: break
            keep = np.zeros(len(W), bool); keep[band.reshape(-1)] = True
            key = np.where(keep[:, None], -1 - np.arange(len(W))[:, None], np.floor(W / cell)).astype(np.int64)
            _, inv = np.unique(key, axis=0, return_inverse=True); inv = inv.reshape(-1)
            W1 = np.zeros((inv.max() + 1, 3)); np.add.at(W1, inv, W); W1 /= np.bincount(inv)[:, None]
            T1 = inv[TW]; T1 = T1[(T1[:, 0] != T1[:, 1]) & (T1[:, 1] != T1[:, 2]) & (T1[:, 0] != T1[:, 2])]
            T1 = T1[np.sort(np.unique(np.sort(T1, axis=1), axis=0, return_index=True)[1])]
            P1, T1 = simp(W1, T1, agg)
            if len(T1) < len(T2): P2, T2 = P1, T1
    except Exception:
        return P, N, T
    if len(T2) == 0: return P, N, T
    P2 = np.concatenate([W, P2]); T2 = np.concatenate([band, T2 + len(W)])
    fn = np.cross(P2[T2[:, 1]] - P2[T2[:, 0]], P2[T2[:, 2]] - P2[T2[:, 0]])
    fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    C = P2[T2].reshape(-1, 3); FN = np.repeat(fn, 3, axis=0)
    tree = cKDTree(P)
    k = min(12, len(P))
    d, idx = tree.query(C, k=k)
    if k == 1: d = d[:, None]; idx = idx[:, None]
    cand = N[idx]
    score = np.einsum("ijk,ik->ij", cand, FN) - d / (d[:, -1:] + 1e-9) * 0.3
    best = idx[np.arange(len(C)), np.argmax(score, axis=1)]
    NC = N[best]
    # (where no original normal faces the new face's way, its own flat normal)
    bad = np.einsum("ij,ij->i", NC, FN) < 0.5
    NC[bad] = FN[bad]
    # (a corner the simplifier flung off the surface, farther from every original vertex than that
    # vertex's own edges reach: its triangles are spikes, not the part)
    tl = np.linalg.norm(P[T] - P[T[:, [1, 2, 0]]], axis=2).max(axis=1)
    reach = np.zeros(len(P)); np.maximum.at(reach, T.reshape(-1), np.repeat(tl, 3))
    keep = (d[:, 0] < np.maximum(0.004, 1.2 * reach[idx[:, 0]])).reshape(-1, 3).all(axis=1)
    if rim is not None:
        # (a part that turns: a corner the simplifier put out past its rim or its ends brought back
        # onto them, where a spike would turn with it)
        X = C - mid; t = X @ ax; t0 = (P - mid) @ ax; R = X - np.outer(t, ax); rr = np.linalg.norm(R, axis=1)
        R *= (np.minimum(rr, rad) / np.maximum(rr, 1e-12))[:, None]
        C = mid + R + np.outer(np.clip(t, t0.min(), t0.max()), ax)
    C = C.reshape(-1, 3, 3)[keep].reshape(-1, 3); NC = NC.reshape(-1, 3, 3)[keep].reshape(-1, 3)
    return C, NC, np.arange(len(C)).reshape(-1, 3)
def link_for(path, center=None):
    """the first link whose names (any, if it gives none) and region (robot frame, the part's
    bounding box's middle; anywhere, if it gives none) both take the part"""
    for li, l in enumerate(links):
        names = l.get("match")
        if names is not None and not any(m in seg for m in names for seg in path): continue
        reg = l.get("region")
        if reg is not None:
            if center is None: continue
            if not all(reg[2 * i] <= center[i] <= reg[2 * i + 1] for i in range(3)): continue
        return li
    return None

# (leaves: every part instance with its accumulated location, its name path, its color)
leaves = []
def walk(lab, loc, path, col):
    nm = name_of(lab)
    ref = TDF_Label()
    if st.IsReference_s(lab) and st.GetReferredShape_s(lab, ref):
        l2 = loc.Multiplied(st.GetLocation_s(lab))
        walk(ref, l2, path + [nm], color_of(lab) or col)
        return
    if st.IsAssembly_s(lab):
        kids = TDF_LabelSequence()
        st.GetComponents_s(lab, kids)
        for i in range(1, kids.Length() + 1):
            walk(kids.Value(i), loc, path, color_of(lab) or col)
        return
    shape = st.GetShape_s(lab)
    leaves.append((shape.Moved(loc), path + [nm], color_of(lab, shape) or col))

roots = TDF_LabelSequence()
st.GetFreeShapes(roots)
# (the reader's length unit: mm unless the document says otherwise; a robot is a meter or so)
_bb = Bnd_Box()
for i in range(1, roots.Length() + 1): BRepBndLib.Add_s(st.GetShape_s(roots.Value(i)), _bb)
_c = _bb.Get(); U = 0.001 if math.dist(_c[:3], _c[3:]) > 20 else 1.0
print(f"unit {U} m", flush=True)
for i in range(1, roots.Length() + 1):
    walk(roots.Value(i), TopLoc_Location(), [], None)
print(f"{len(leaves)} parts", flush=True)

WHEEL = re.compile(r"(flex wheel|compliant|squish|star|stealth|colson|sushi|roller|wheel)", re.I)
def wheel_kind(name):
    n = name.lower()
    if "star" in n: return "star"
    if "flex" in n: return "flex"
    if "squish" in n: return "squish"
    if "compliant" in n or "stealth" in n: return "compliant"
    if "colson" in n: return "colson"
    return None

def durometer(name):
    m = re.search(r"(\d\d)\s*A\b", name)
    return int(m.group(1)) if m else None

def inches(name):
    m = re.search(r'(\d+(?:\.\d+)?)\s*(?:"|in\b|inch)', name, re.I)
    return float(m.group(1)) if m else None

out = {l["name"]: {"meshes": {}, "hulls": [], "rollers": []} for l in links}
recs = []
dropped = 0
for k, (shape, path, col) in enumerate(leaves):
    leaf = path[-1]
    full = " / ".join(path)
    if any(s.search(full) for s in skip):
        continue
    bb = Bnd_Box(); BRepBndLib.Add_s(shape, bb)
    if bb.IsVoid(): continue
    x0, y0, z0, x1, y1, z1 = [v * U for v in bb.Get()]
    diag = math.dist((x0, y0, z0), (x1, y1, z1))
    if diag < MIN_PART: continue
    rc = to_robot(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    # (not the robot: by name, and where a name isn't enough, where it is (robot frame, its middle))
    why = next((w for d, w, reg in drop if d.search(full) and (reg is None or all(reg[2 * i] <= rc[i] <= reg[2 * i + 1] for i in range(3)))), None)
    if why is not None:
        dropped_by[why] += 1; continue
    li = link_for(path, rc)
    parts_out.append({"path": full, "center": [round(v, 4) for v in rc], "size": [round(abs(v), 4) for v in rot_robot((x1 - x0, y1 - y0, z1 - z0))], "link": links[li]["name"] if li is not None else None})
    if li is None:
        dropped += 1; continue
    if PARTSONLY: continue
    L = links[li]
    lo = L["origin"]; ca, sa = math.cos(-L.get("rot", 0.0)), math.sin(-L.get("rot", 0.0))
    def to_link(p):
        r = to_robot(p); d = (r[0] - lo[0], r[1] - lo[1], r[2])
        return (ca * d[0] - sa * d[1], sa * d[0] + ca * d[1], d[2] - lo[2])
    def rot_link(v):
        r = rot_robot(v)
        return (ca * r[0] - sa * r[1], sa * r[0] + ca * r[1], r[2])
    # (a roller: by its name; its axis the bounding box's short side, round in the other two)
    kind = wheel_kind(leaf) if WHEEL.search(leaf) else None
    if kind:
        ex = (x1 - x0, y1 - y0, z1 - z0)
        ax = min(range(3), key=lambda i: ex[i])
        others = [ex[i] for i in range(3) if i != ax]
        axis = [0.0, 0.0, 0.0]; axis[ax] = 1.0
        c = to_link(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
        out[L["name"]]["rollers"].append({"name": leaf, "kind": kind, "durometer": durometer(leaf), "center": c,
            "axis": rot_link(axis), "radius": max(others) / 2, "half_width": ex[ax] / 2})
    # (mesh it: fine enough for round silhouettes, scaled to the part; each face's normals from its
    # own surface, so shading is smooth with no seams)
    lin = min(max(diag * 0.002, 0.0002), 0.002)
    BRepMesh_IncrementalMesh(shape, lin / U, False, 0.3, True)
    A, bvec = link_affine(L)
    rgb = tuple(round(v, 3) for v in (col or (0.6, 0.6, 0.62)))
    part_pts = []; part_tris = 0; part_P = []; part_N = []; part_T = []; part_n = 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face_s(ex.Current()); ex.Next()
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None: continue
        if not tri.HasNormals():
            BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
        tr = loc.Transformation()
        m = tr.VectorialPart(); t = tr.TranslationPart()
        R = np.array([[m.Value(r, c) for c in (1, 2, 3)] for r in (1, 2, 3)]) * tr.ScaleFactor()
        T0 = np.array([t.X(), t.Y(), t.Z()])
        nn = tri.NbNodes()
        P = np.array([(q.X(), q.Y(), q.Z()) for q in (tri.Node(i) for i in range(1, nn + 1))])
        N = np.array([(q.X(), q.Y(), q.Z()) for q in (tri.Normal(i) for i in range(1, nn + 1))])
        Ix = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], dtype=np.int64) - 1
        if len(Ix) == 0: continue
        P = ((P @ R.T + T0) * U) @ A.T + bvec
        N = N @ (A @ R).T
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
        if face.Orientation() == TopAbs_REVERSED:
            N = -N; Ix = Ix[:, [0, 2, 1]]
        part_P.append(P); part_N.append(N); part_T.append(Ix + part_n); part_n += nn
        part_pts.append(P); part_tris += len(Ix)
    BRepTools.Clean_s(shape)
    if part_P:
        P = np.concatenate(part_P)
        # (as many triangles as its size; a part that may turn (a roller, a wheel, a gear, a pulley, a
        # hub on its axis: round, or named as turning) keeps its rim seen along its axis as it is, so
        # it stays round as it turns, and two thirds as many besides)
        turns = spinparts.may_turn(leaf, full, P, spec)
        budget = max(800, int(30000 * diag)) if turns is None else max(500, int(20000 * diag))
        P, N, T = decimate(P, np.concatenate(part_N), np.concatenate(part_T), min(part_tris, budget), 7.0 if turns is None else 5.0, turns and turns[1])
        if turns is not None: rounds[0] += 1; rounds[1] += part_tris; rounds[2] += len(T)
        recs.append({"link": L["name"], "rgb": rgb, "P": P.astype(np.float32), "N": N.astype(np.float32), "T": T.astype(np.uint32),
                     "leaf": leaf, "full": full, "ra": turns and turns[0]})
        kept[0] += part_tris; kept[1] += len(T)
    heavy.append((part_tris, full[-90:]))
    if not kind and part_pts:
        # (a rigid part's collision shape: the hull of its mesh, thinned to its extremes)
        Pa = np.concatenate(part_pts)
        ext = np.unique(np.argmax(Pa @ HULL_DIRS.T, axis=0))
        out[L["name"]]["hulls"].append({"name": leaf, "points": Pa[ext].round(5).tolist()})
    if k % 100 == 0: print(f"  {k}/{len(leaves)} tris {kept[0]} -> {kept[1]}", flush=True)

if PARTSONLY:
    json.dump(parts_out, open(os.path.join(outdir, "parts.json"), "w")); print(f"{len(parts_out)} parts listed"); sys.exit(0)
phys = {l["name"]: {"hulls": out[l["name"]]["hulls"], "rollers": out[l["name"]]["rollers"]} for l in links}
if os.environ.get("RECDUMP"):
    # (everything the GLBs are made from, to make them again without the STEP: spinparts.py)
    import pickle
    pickle.dump({"recs": recs, "dropped_by": dropped_by}, open(os.path.join(outdir, "recs.pkl"), "wb"), protocol=4)
spinparts.write_links(recs, spec, outdir)
for why, n in dropped_by.items(): print(f"left out {n} parts: {why}")
json.dump(phys, open(os.path.join(outdir, "physics.json"), "w"))
json.dump(parts_out, open(os.path.join(outdir, "parts.json"), "w"))
print(f"dropped {dropped} parts outside any link; triangles {kept[0]} -> {kept[1]}")
print(f"{rounds[0]} parts that may turn: triangles {rounds[1]} -> {rounds[2]}")
for t, n in sorted(heavy, reverse=True)[:15]: print(f"  {t:8d} {n}")
