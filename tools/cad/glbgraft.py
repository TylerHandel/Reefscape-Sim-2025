"""Put a fresh import's turning nodes into a GLB made before (whose still node may have been adjusted by
hand since), after checking that they line up: the still node in the same frame (its vertices on the
fresh import's surfaces), the same turning nodes, each with the same parts, near the same axis and
middle, its vertices on the fresh one's. The old GLB's still node and every node's extras are kept
exactly as they are (the app turns each node by its extras); only the turning nodes' meshes change.
usage: glbgraft.py <old.glb> <fresh.glb> <fresh_slim.glb> [<out.glb>]
fresh.glb: cadimport.py's GLB of the link (in the old GLB's frame: glbxform.py it first if the old one
was turned after its import); fresh_slim.glb: it through glbslim.py, the meshes put in. Without
out.glb, it only checks."""
import os, sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import glbio

old, _ = glbio.read_glb(sys.argv[1]); fresh, _ = glbio.read_glb(sys.argv[2]); slim, asset = glbio.read_glb(sys.argv[3])
outp = sys.argv[4] if len(sys.argv) > 4 else None
def pts(nd): return np.concatenate([P[np.unique(T)] for _, P, _, T in nd["prims"]])
def surface(nd):
    """points over a node's triangles (corners, edge middles, middles): the fresh mesh's surface, so a
    thinned one's sparse corners don't read as the old one being off"""
    W = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [.5, .5, 0], [0, .5, .5], [.5, 0, .5], [1 / 3, 1 / 3, 1 / 3]])
    return np.concatenate([np.einsum("wk,tkj->twj", W, P[T]).reshape(-1, 3) for _, P, _, T in nd["prims"]])
def spin(nd): return (nd.get("extras") or {}).get("spin")
ok = True
# (the still node: the old one's vertices on the fresh one's surfaces)
so = [n for n in old if not spin(n)]; sf = [n for n in fresh if not spin(n)]
Po, Pf = pts(so[0]), surface(sf[0])
d = cKDTree(Pf).query(Po)[0]
print(f"still node: old vertices from the fresh ones: median {np.median(d) * 1000:.2f} mm, 95% {np.percentile(d, 95) * 1000:.2f} mm")
if np.median(d) > 0.0005: ok = False; print("  not in the same frame")
# (the turning nodes: by name, the same parts, axis within 2.5 deg, middle within 6 mm (both measured
# off the mesh, which the old thinning had crushed), its vertices on the fresh ones)
on = {n["name"]: n for n in old if spin(n)}; fn = {n["name"]: n for n in fresh if spin(n)}; sn = {n["name"]: n for n in slim if spin(n)}
if set(fn) != set(sn): ok = False; print("fresh and slim GLBs' turning nodes differ")
# (a node numbered differently (the groups are numbered as found, the ones left out too): the fresh one
# with the same parts, its middle within 6 mm)
for k in sorted(set(on) - set(fn)):
    a = spin(on[k])
    m = [f for f in sorted(set(fn) - set(on)) if spin(fn[f]).get("steer_only") == a.get("steer_only") and spin(fn[f])["parts"] == a["parts"]
         and np.linalg.norm(np.subtract(spin(fn[f])["center"], a["center"])) < 0.006]
    if len(m) == 1:
        print(f"  {k}: the fresh {m[0]}"); fn[k] = fn.pop(m[0]); sn[k] = sn.pop(m[0])
if set(on) != set(fn): ok = False; print("turning nodes differ:", sorted(set(on) ^ set(fn)))
for k in sorted(set(on) & set(fn) & set(sn)):
    a, b = spin(on[k]), spin(fn[k]); bad = []; note = []
    for f in sorted(set(a) | set(b)):
        if f == "axis":
            e = np.degrees(np.arccos(min(1.0, abs(np.dot(a[f], b[f])) / np.linalg.norm(a[f]) / np.linalg.norm(b[f]))))
            (bad if e > 2.5 else note).append(f"axis {e:.2f} deg")
        elif f == "center":
            e = np.linalg.norm(np.subtract(a[f], b[f]))
            (bad if e > 0.006 else note).append(f"middle {e * 1000:.1f} mm")
        elif f in ("radius", "half"):
            note.append(f"{f} {a[f] * 1000:.1f} (fresh {b[f] * 1000:.1f}) mm")
        elif a.get(f) != b.get(f): bad.append(f"{f} {a.get(f)} vs {b.get(f)}")
    dd = cKDTree(surface(fn[k])).query(pts(on[k]))[0]
    if np.median(dd) > 0.001: bad.append(f"its vertices {np.median(dd) * 1000:.1f} mm off")
    to, ts = sum(len(T) for *_, T in on[k]["prims"]), sum(len(T) for *_, T in sn[k]["prims"])
    print(f"  {k:8s} {to:6d} -> {ts:6d} triangles; vertices median {np.median(dd) * 1000:.2f} mm off; " + ("DIFFERS: " + ", ".join(bad) if bad else "agrees") + " (" + ", ".join(note) + ")")
    ok &= not bad
print("lines up" if ok else "DOESN'T LINE UP: nothing written")
if outp and ok:
    for n in old:
        if spin(n): n["prims"] = sn[n["name"]]["prims"]
    tris, size = glbio.write_glb(outp, old, asset)
    print(f"{outp}: {tris} triangles, {size / 1e6:.2f} MB")
sys.exit(0 if ok else 1)
