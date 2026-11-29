"""Move a cadimport GLB's vertices into another frame: v' = Rz(deg) v + (dx,dy,dz), normals turned too.
usage: glbxform.py <in.glb> <out.glb> <deg> <dx> <dy> <dz>"""
import json, struct, sys
import numpy as np
inp, outp = sys.argv[1], sys.argv[2]
a = np.radians(float(sys.argv[3])); dv = np.array([float(v) for v in sys.argv[4:7]], dtype=np.float32)
R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]], dtype=np.float32)
d = bytearray(open(inp, "rb").read())
jl = struct.unpack("<I", d[12:16])[0]; g = json.loads(d[20:20 + jl]); bo = 20 + jl + 8
for pr in g["meshes"][0]["primitives"]:
    for key, move in (("POSITION", True), ("NORMAL", False)):
        acc = g["accessors"][pr["attributes"][key]]; v = g["bufferViews"][acc["bufferView"]]
        o = bo + v["byteOffset"]; n = acc["count"]
        A = np.frombuffer(bytes(d[o:o + n * 12]), dtype="<f4").reshape(-1, 3) @ R.T
        if move:
            A = A + dv; acc["min"] = A.min(0).tolist(); acc["max"] = A.max(0).tolist()
        d[o:o + n * 12] = A.astype("<f4").tobytes()
js = json.dumps(g).encode()
while len(js) % 4: js += b" "
binp = bytes(d[bo - 8:])
with open(outp, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + len(binp)))
    f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js); f.write(binp)
print(outp, "y range", min(g["accessors"][p["attributes"]["POSITION"]]["min"][1] for p in g["meshes"][0]["primitives"]))
