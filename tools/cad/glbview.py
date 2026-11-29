"""Orthographic render of GLBs (z-buffer, lit by their normals): glbview.py <out.png> <view> <px/m>
<glb[@dx,dy,dz]>... ; view: side (looking -z: x right, y up), top (x right, -z up), front (looking -x).
Optional env GRID=1 draws a 5 cm grid, ORIGIN=x,y marks a point; SPINCOLOR=1 draws the turning nodes
(every mesh after the first) orange, SPINONLY=1 only them."""
import json, struct, sys, os
import numpy as np
from PIL import Image, ImageDraw
out, view, scale = sys.argv[1], sys.argv[2], float(sys.argv[3])
tris = []
for spec in sys.argv[4:]:
    path, _, off = spec.partition("@")
    off = np.array([float(v) for v in off.split(",")]) if off else np.zeros(3)
    d = open(path, "rb").read(); jl = struct.unpack("<I", d[12:16])[0]; g = json.loads(d[20:20 + jl]); bo = 20 + jl + 8
    def arr(ai, dt, w):
        a = g["accessors"][ai]; v = g["bufferViews"][a["bufferView"]]
        return np.frombuffer(d, dtype=dt, count=a["count"] * w, offset=bo + v["byteOffset"]).reshape(-1, w)
    for pr in [pr for mi, m in enumerate(g["meshes"]) for pr in m["primitives"] if not (os.environ.get("SPINONLY") and mi == 0)]:
        P = arr(pr["attributes"]["POSITION"], "<f4", 3).astype(np.float64) + off
        N = arr(pr["attributes"]["NORMAL"], "<f4", 3).astype(np.float64)
        T = arr(pr["indices"], "<u4", 1).reshape(-1, 3)
        col = np.array(g["materials"][pr["material"]]["pbrMetallicRoughness"]["baseColorFactor"][:3])
        if os.environ.get("SPINCOLOR") and pr not in g["meshes"][0]["primitives"]: col = np.array([1.0, 0.45, 0.05])
        if os.environ.get("ROTZ"):
            a = np.radians(float(os.environ["ROTZ"])); Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
            P = P @ Rz.T; N = N @ Rz.T
        PT = P[T]
        if os.environ.get("BOX"):
            b = [float(v) for v in os.environ["BOX"].split(",")]
            k = np.ones(len(PT), bool)
            for i in range(3):
                k &= (PT[..., i].max(axis=1) > b[2 * i]) & (PT[..., i].min(axis=1) < b[2 * i + 1])
            PT = PT[k]; T = T[k]
        if os.environ.get("ZCLIP"):
            z0, z1 = [float(v) for v in os.environ["ZCLIP"].split(",")]
            k = (PT[..., 2].max(axis=1) > z0) & (PT[..., 2].min(axis=1) < z1)
            PT = PT[k]; T = T[k]
        tris.append((PT, N[T].mean(axis=1), col))
P = np.concatenate([t[0] for t in tris]); N = np.concatenate([t[1] for t in tris]); C = np.concatenate([np.tile(t[2], (len(t[0]), 1)) for t in tris])
if view == "side": U, V, D = P[..., 0], P[..., 1], P[..., 2]; L = np.array([0.3, 0.5, 0.81])
elif view == "top": U, V, D = P[..., 0], -P[..., 2], P[..., 1]; L = np.array([0.3, 0.81, -0.5])
elif view == "front": U, V, D = -P[..., 2], P[..., 1], P[..., 0]; L = np.array([0.81, 0.5, -0.3])
else:
    # (yaw,pitch in degrees: the camera turned from looking down -z)
    yw, pt = [np.radians(float(v)) for v in view.split(",")]
    Ry = np.array([[np.cos(yw), 0, np.sin(yw)], [0, 1, 0], [-np.sin(yw), 0, np.cos(yw)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(pt), -np.sin(pt)], [0, np.sin(pt), np.cos(pt)]])
    M = Rx @ Ry
    Q = P @ M.T; U, V, D = Q[..., 0], Q[..., 1], Q[..., 2]; N = N @ M.T; L = np.array([0.3, 0.5, 0.81])
L /= np.linalg.norm(L)
u0, u1, v0, v1 = U.min() - 0.03, U.max() + 0.03, V.min() - 0.03, V.max() + 0.03
W, H = int((u1 - u0) * scale), int((v1 - v0) * scale)
img = np.full((H, W, 3), 245.0); zb = np.full((H, W), -1e9)
px = (U - u0) * scale; py = (v1 - V) * scale
shade = 0.35 + 0.65 * np.clip(np.abs(N @ L), 0, 1)
order = np.argsort(D.mean(axis=1))
for i in order:
    x, y, z = px[i], py[i], D[i]
    xa, xb = int(max(0, np.floor(x.min()))), int(min(W - 1, np.ceil(x.max())))
    ya, yb = int(max(0, np.floor(y.min()))), int(min(H - 1, np.ceil(y.max())))
    if xa > xb or ya > yb: continue
    gx, gy = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
    den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
    if abs(den) < 1e-12: continue
    a = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / den
    b = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / den
    c = 1 - a - b
    m = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6)
    if not m.any(): continue
    zz = a * z[0] + b * z[1] + c * z[2]
    sub = zb[ya:yb + 1, xa:xb + 1]
    w = m & (zz > sub)
    sub[w] = zz[w]
    img[ya:yb + 1, xa:xb + 1][w] = np.clip(C[i] * 255 * shade[i] + 30 * shade[i], 0, 255)
im = Image.fromarray(img.astype(np.uint8)); dr = ImageDraw.Draw(im)
if os.environ.get("GRID"):
    for gu in np.arange(np.ceil(u0 / 0.05) * 0.05, u1, 0.05):
        X = (gu - u0) * scale; dr.line([(X, 0), (X, H)], fill=(200, 200, 255) if abs(gu) > 1e-6 else (255, 0, 0))
    for gv in np.arange(np.ceil(v0 / 0.05) * 0.05, v1, 0.05):
        Y = (v1 - gv) * scale; dr.line([(0, Y), (W, Y)], fill=(200, 200, 255) if abs(gv) > 1e-6 else (255, 0, 0))
    im = Image.blend(im, Image.fromarray(img.astype(np.uint8)), 0.6)
    dr = ImageDraw.Draw(im)
if os.environ.get("ORIGIN"):
    for pt in os.environ["ORIGIN"].split(";"):
        ox, oy = [float(v) for v in pt.split(",")]
        X, Y = (ox - u0) * scale, (v1 - oy) * scale; dr.ellipse([X - 4, Y - 4, X + 4, Y + 4], outline=(255, 0, 0), width=2)
im.save(out); print(out, W, H, f"u {u0:.3f}..{u1:.3f} v {v0:.3f}..{v1:.3f}")
