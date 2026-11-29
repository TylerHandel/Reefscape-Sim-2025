"""Thin a cadimport GLB: each primitive (one color) decimated to a share of its triangles, keeping
each surface's own normals, and its vertices shared where position and normal agree.
usage: glbslim.py <in.glb> <out.glb> <keep 0..1>"""
import json, struct, sys
import numpy as np
sys.path.insert(0, __import__("os").path.dirname(__file__))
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
d = open(inp, "rb").read()
jl = struct.unpack("<I", d[12:16])[0]
g = json.loads(d[20:20 + jl]); binoff = 20 + jl + 8
def arr(ai, dt, w):
    a = g["accessors"][ai]; v = g["bufferViews"][a["bufferView"]]
    o = binoff + v["byteOffset"] + a.get("byteOffset", 0)
    return np.frombuffer(d, dtype=dt, count=a["count"] * w, offset=o).reshape(-1, w) if w > 1 else np.frombuffer(d, dtype=dt, count=a["count"], offset=o)
prims = []
for pr in g["meshes"][0]["primitives"]:
    P = arr(pr["attributes"]["POSITION"], "<f4", 3).astype(np.float64)
    N = arr(pr["attributes"]["NORMAL"], "<f4", 3).astype(np.float64)
    T = arr(pr["indices"], "<u4", 1).reshape(-1, 3).astype(np.int64)
    target = max(200, int(len(T) * keep))
    if len(T) > target:
        P1, N1, T1 = decimate(P, N, T, target)
        if len(T1) > 1.6 * target:
            P1, N1, T1 = cluster(P, N, T, target)
        P, N, T = P1, N1, T1
    # (share vertices: same place, same normal)
    key = np.concatenate([np.round(P / 1e-5), np.round(N * 500)], axis=1).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    P, N, T = P[first], N[first], inv.reshape(-1)[T]
    prims.append((g["materials"][pr["material"]], P.astype("<f4"), N.astype("<f4"), T.astype("<u4")))
bins = bytearray(); views = []; accs = []; out_prims = []; mats = []
def add(data, target, count, ctype, typ, mn=None, mx=None):
    while len(bins) % 4: bins.append(0)
    views.append({"buffer": 0, "byteOffset": len(bins), "byteLength": len(data), "target": target}); bins.extend(data)
    a = {"bufferView": len(views) - 1, "componentType": ctype, "count": count, "type": typ}
    if mn is not None: a["min"] = mn; a["max"] = mx
    accs.append(a); return len(accs) - 1
tris = 0
for m, P, N, T in prims:
    pa = add(P.tobytes(), 34962, len(P), 5126, "VEC3", P.min(0).tolist(), P.max(0).tolist())
    na = add(N.tobytes(), 34962, len(N), 5126, "VEC3")
    ia = add(T.tobytes(), 34963, T.size, 5125, "SCALAR")
    mats.append(m); out_prims.append({"attributes": {"POSITION": pa, "NORMAL": na}, "indices": ia, "material": len(mats) - 1})
    tris += len(T)
g2 = {"asset": g["asset"], "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}], "meshes": [{"primitives": out_prims}],
      "materials": mats, "accessors": accs, "bufferViews": views, "buffers": [{"byteLength": len(bins)}]}
js = json.dumps(g2).encode()
while len(js) % 4: js += b" "
while len(bins) % 4: bins.append(0)
with open(outp, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(bins)))
    f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js)
    f.write(struct.pack("<II", len(bins), 0x004E4942)); f.write(bins)
print(f"{outp}: {tris} triangles, {len(bins) / 1e6:.1f} MB")
