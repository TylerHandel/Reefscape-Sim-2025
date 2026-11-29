"""Reading and writing the GLBs the CAD tools make: a list of nodes, each its extras (or None) and its
primitives (material, positions, normals, triangle indices), its vertices in the file's own frame (the
nodes' transforms are the identity). Node 0 is what doesn't move on its own; the others turn (cadimport.py)."""
import json, struct
import numpy as np


def read_glb(path):
    d = open(path, "rb").read()
    jl = struct.unpack("<I", d[12:16])[0]
    g = json.loads(d[20:20 + jl]); bo = 20 + jl + 8

    def arr(ai, dt, w):
        a = g["accessors"][ai]; v = g["bufferViews"][a["bufferView"]]
        o = bo + v["byteOffset"] + a.get("byteOffset", 0)
        return np.frombuffer(d, dtype=dt, count=a["count"] * w, offset=o).reshape(-1, w)
    nodes = []
    for nd in g["nodes"]:
        if "mesh" not in nd: continue
        prims = []
        for pr in g["meshes"][nd["mesh"]]["primitives"]:
            P = arr(pr["attributes"]["POSITION"], "<f4", 3).astype(np.float64)
            N = arr(pr["attributes"]["NORMAL"], "<f4", 3).astype(np.float64)
            T = arr(pr["indices"], "<u4", 1).reshape(-1, 3).astype(np.int64)
            prims.append((g["materials"][pr["material"]], P, N, T))
        nodes.append({"name": nd.get("name"), "extras": nd.get("extras"), "prims": prims})
    return nodes, g.get("asset", {"version": "2.0"})


def write_glb(path, nodes, asset=None):
    """nodes: [{"name", "extras", "prims": [(material, P, N, T)]}]; a node with no primitives is left out"""
    bins = bytearray(); views = []; accs = []; mats = []; meshes = []; gnodes = []

    def add(data, target, count, ctype, typ, mn=None, mx=None):
        while len(bins) % 4: bins.append(0)
        views.append({"buffer": 0, "byteOffset": len(bins), "byteLength": len(data), "target": target}); bins.extend(data)
        a = {"bufferView": len(views) - 1, "componentType": ctype, "count": count, "type": typ}
        if mn is not None: a["min"] = mn; a["max"] = mx
        accs.append(a); return len(accs) - 1
    tris = 0
    for nd in nodes:
        prims = []
        for m, P, N, T in nd["prims"]:
            if len(T) == 0: continue
            P = np.asarray(P, dtype="<f4"); N = np.asarray(N, dtype="<f4"); T = np.asarray(T, dtype="<u4")
            pa = add(P.tobytes(), 34962, len(P), 5126, "VEC3", P.min(0).tolist(), P.max(0).tolist())
            na = add(N.tobytes(), 34962, len(N), 5126, "VEC3")
            ia = add(T.tobytes(), 34963, T.size, 5125, "SCALAR")
            mats.append(m); prims.append({"attributes": {"POSITION": pa, "NORMAL": na}, "indices": ia, "material": len(mats) - 1})
            tris += T.size // 3
        if not prims: continue
        meshes.append({"primitives": prims})
        n = {"mesh": len(meshes) - 1}
        if nd.get("name"): n["name"] = nd["name"]
        if nd.get("extras") is not None: n["extras"] = nd["extras"]
        gnodes.append(n)
    g = {"asset": asset or {"version": "2.0", "generator": "reefscape-sim cadimport"}, "scene": 0, "scenes": [{"nodes": list(range(len(gnodes)))}],
         "nodes": gnodes, "meshes": meshes, "materials": mats, "accessors": accs, "bufferViews": views, "buffers": [{"byteLength": len(bins)}]}
    js = json.dumps(g).encode()
    while len(js) % 4: js += b" "
    while len(bins) % 4: bins.append(0)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(bins)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js)
        f.write(struct.pack("<II", len(bins), 0x004E4942)); f.write(bins)
    return tris, len(bins)


def material(rgb):
    metal = 0.6 if max(rgb) - min(rgb) < 0.08 and sum(rgb) / 3 > 0.45 else 0.1
    return {"pbrMetallicRoughness": {"baseColorFactor": [*rgb, 1.0], "metallicFactor": metal, "roughnessFactor": 0.55}}
