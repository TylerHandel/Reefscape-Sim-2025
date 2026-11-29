"""Move a cadimport GLB's vertices into another frame: v' = Rz(deg) v + (dx,dy,dz), normals turned too,
and its turning nodes' axes and middles with them.
usage: glbxform.py <in.glb> <out.glb> <deg> <dx> <dy> <dz>"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import glbio
inp, outp = sys.argv[1], sys.argv[2]
a = np.radians(float(sys.argv[3])); dv = np.array([float(v) for v in sys.argv[4:7]])
R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
nodes, asset = glbio.read_glb(inp)
for nd in nodes:
    nd["prims"] = [(m, P @ R.T + dv, N @ R.T, T) for m, P, N, T in nd["prims"]]
    sp = (nd.get("extras") or {}).get("spin")
    if sp:
        sp["axis"] = [round(float(v), 5) for v in R @ np.array(sp["axis"])]
        sp["center"] = [round(float(v), 5) for v in R @ np.array(sp["center"]) + dv]
glbio.write_glb(outp, nodes, asset)
print(outp, "y range", min(P[:, 1].min() for nd in nodes for _, P, _, _ in nd["prims"]))
