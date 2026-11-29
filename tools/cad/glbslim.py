"""Thin a cadimport GLB: each primitive (one color, in each node) decimated to a share of its triangles, keeping
each surface's own normals, and its vertices shared where position and normal agree.
usage: glbslim.py <in.glb> <out.glb> <keep 0..1>"""
import json, struct, sys
import numpy as np
sys.path.insert(0, __import__("os").path.dirname(__file__))
import glbio
src = open(__import__("os").path.join(__import__("os").path.dirname(__file__), "cadimport.py")).read()
a = src.index("import fast_simplification"); b = src.index("    return C, NC, np.arange(len(C)).reshape(-1, 3)\n") + len("    return C, NC, np.arange(len(C)).reshape(-1, 3)\n")
exec(src[a:b])
inp, outp, keep = sys.argv[1], sys.argv[2], float(sys.argv[3])
def cluster(P, N, T, target):
    """vertex clustering on a grid as coarse as it takes (1 to 4 mm), each new corner given the
    normal of the nearest original vertex on a surface facing its face's way"""
    for cell in (0.001, 0.0014, 0.002, 0.0028, 0.004):
        key = np.floor(P / cell).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True); inv = inv.reshape(-1)
        cnt = np.bincount(inv); W = np.zeros((len(cnt), 3))
        np.add.at(W, inv, P); W /= cnt[:, None]
        TW = inv[T]
        TW = TW[(TW[:, 0] != TW[:, 1]) & (TW[:, 1] != TW[:, 2]) & (TW[:, 0] != TW[:, 2])]
        TW = np.unique(np.sort(TW, axis=1), axis=0, return_index=True)[1]
        TW = inv[T][(inv[T][:, 0] != inv[T][:, 1]) & (inv[T][:, 1] != inv[T][:, 2]) & (inv[T][:, 0] != inv[T][:, 2])][np.sort(TW)]
        if len(TW) <= 1.3 * target: break
    fn = np.cross(W[TW[:, 1]] - W[TW[:, 0]], W[TW[:, 2]] - W[TW[:, 0]])
    ok = np.linalg.norm(fn, axis=1) > 1e-14
    TW = TW[ok]; fn = fn[ok] / np.linalg.norm(fn[ok], axis=1, keepdims=True)
    C = W[TW].reshape(-1, 3); FN = np.repeat(fn, 3, axis=0)
    tree = cKDTree(P); k = min(12, len(P))
    dd, idx = tree.query(C, k=k)
    if k == 1: dd = dd[:, None]; idx = idx[:, None]
    score = np.einsum("ijk,ik->ij", N[idx], FN) - dd / (dd[:, -1:] + 1e-9) * 0.3
    NC = N[idx[np.arange(len(C)), np.argmax(score, axis=1)]]
    bad = np.einsum("ij,ij->i", NC, FN) < 0.5
    NC[bad] = FN[bad]
    return C, NC, np.arange(len(C)).reshape(-1, 3)
nodes, asset = glbio.read_glb(inp)
# (each color thinned as one, whichever nodes its parts are in, so the simplifier spends its triangles
# where the detail is (a compliant star's spokes) as it would on the whole link; then each triangle back
# to the node of the part it came from)
mats = {}
for k, nd in enumerate(nodes):
    for m, P, N, T in nd["prims"]:
        mats.setdefault(json.dumps(m, sort_keys=True), []).append((k, P, N, T))
out = [[] for _ in nodes]
for mk, parts in mats.items():
    off = np.cumsum([0] + [len(p[1]) for p in parts])[:-1]
    P = np.concatenate([p[1] for p in parts]); N = np.concatenate([p[2] for p in parts])
    T = np.concatenate([p[3] + o for p, o in zip(parts, off)])
    label = np.concatenate([np.full(len(p[1]), p[0]) for p in parts])
    target = max(200, int(len(T) * keep))
    if len(T) > target:
        P1, N1, T1 = decimate(P, N, T, target)
        if len(T1) > 1.6 * target:
            P1, N1, T1 = cluster(P, N, T, target)
        lab = label[cKDTree(P).query(P1[T1].mean(axis=1))[1]] if len(nodes) > 1 else np.zeros(len(T1), int)
        P, N, T = P1, N1, T1
    else:
        lab = label[T[:, 0]]
    for k in np.unique(lab):
        t = T[lab == k]
        # (share vertices: same place, same normal)
        key = np.concatenate([np.round(P[t.reshape(-1)] / 1e-5), np.round(N[t.reshape(-1)] * 500)], axis=1).astype(np.int64)
        _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
        out[k].append((json.loads(mk), P[t.reshape(-1)][first], N[t.reshape(-1)][first], inv.reshape(-1, 3)))
for nd, prims in zip(nodes, out): nd["prims"] = prims
tris, size = glbio.write_glb(outp, nodes, asset)
print(f"{outp}: {tris} triangles, {len(nodes)} nodes, {size / 1e6:.1f} MB")
