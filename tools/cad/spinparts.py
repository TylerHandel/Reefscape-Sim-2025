"""The parts of a robot's links that turn: its rollers and wheels, and the round parts on their axes
beside them, each group a node of its own in its link's GLB (cadimport.py writes them; the app turns
them as the sim runs its rollers). Run on its own, it makes the GLBs again from what cadimport.py
saved with RECDUMP=1, without the STEP:  spinparts.py <recs.pkl> <spec.json> <outdir>"""
import math, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import glbio

# (what turns: named as a wheel, a roller, a tread (not a chain, a fork or a mount of one), or picked
# by the spec's "spin" (or "drive": a swerve wheel's parts); what may turn with it, being round on its
# axis beside it: not a motor, a bearing or a sensor)
SEED = re.compile(r"flex wheel|compliant|squish|star|stealth|colson|sushi|roller|wheel|tread|\btire", re.I)
NOT_SEED = re.compile(r"chain|fork|bracket|mount|plate|guard|shroud|cover|axle|frame|motor|kraken|falcon", re.I)
STILL = re.compile(r"motor|kraken|falcon|\bneo\b|vortex|minion|bearing|bushing|encoder|canrange|sensor|bracket|plate|mount|cover|guard|shroud|standoff|stndf|tube plug|\bnut|chain", re.I)

def round_about(P, need=0.83, snap=True):
    """a part's axis if it's round (a wheel, a disc, a tube, a hex): its axis (unit), its middle, its
    radius, its half length along the axis; None if it isn't (as wide every way as `need` of its
    diameter: a square isn't, a hex is). Tried about the link's own axes and its principal axes."""
    P = P.astype(np.float64)
    cands = [np.eye(3)[i] for i in range(3)]
    X = P - P.mean(0)
    w, V = np.linalg.eigh(X.T @ X / max(len(X), 1))
    cands += [V[:, i] for i in range(3)]
    found = []
    for ci, ax in enumerate(cands):
        u = np.cross(ax, [1.0, 0, 0] if abs(ax[0]) < 0.9 else [0, 1.0, 0]); u /= np.linalg.norm(u); v = np.cross(ax, u)
        Q = np.stack([P @ u, P @ v], 1)
        qc = (Q.min(0) + Q.max(0)) / 2
        r = np.linalg.norm(Q - qc, axis=1).max()
        if r < 1e-4: continue
        # (as wide every way as it is round: a square or a plate isn't)
        ws = [np.ptp(Q @ np.array([math.cos(t), math.sin(t)])) for t in np.linspace(0, math.pi, 12, endpoint=False)]
        score = min(ws) / (2 * r)
        if score < need: continue
        t = P @ ax
        found.append((score, ci < 3, ax, qc[0] * u + qc[1] * v + (t.min() + t.max()) / 2 * ax, r, (t.max() - t.min()) / 2))
    if not found: return None
    best = max(found, key=lambda f: f[0])
    # (the link's own axis where it's nearly as round about it and near the roundest: rollers mostly
    # lie along the link's axes, and a part's own shape can tip its principal axes a little)
    near = [f for f in found if f[1] and abs(f[2] @ best[2]) > 0.978 and f[0] >= best[0] - 0.06]
    if near and snap: best = max(near, key=lambda f: f[0])
    return best[2], best[3], best[4], best[5]

def may_turn(leaf, full, P, spec):
    """whether a part may turn (one of spinners' candidates, before they're grouped): named or picked
    as turning, or round and not a part that stays still. None if not; else (its round_about as
    spinners takes it, measured on the full mesh (a thinned one's principal axes can tip several
    degrees), and (axis, middle, radius) about its own axis, not snapped to the link's, for its rim:
    cadimport.py thins these only as far as keeps them round)."""
    seed = seed_kind({"leaf": leaf, "full": full}, spec)
    if not seed and STILL.search(leaf): return None
    ra = round_about(P, 0.6 if seed else 0.83)
    if ra is None: return None
    own = round_about(P, 0.6 if seed else 0.83, snap=False)
    return ra, own[:3]

def spinners(recs):
    """the rollers of a link: its turning parts (seeds) and the round parts on their axes beside them,
    as groups [(axis, center, radius, half, drive, [rec indices])]"""
    cand = []
    for i, r in enumerate(recs):
        if not r["seed"] and STILL.search(r["leaf"]): continue
        # (a part named as a wheel needn't be as round: a compliant wheel's fins, a star's points)
        # (as cadimport.py measured it on the full mesh, where it did)
        ra = r["ra"] if "ra" in r else round_about(r["P"], 0.6 if r["seed"] else 0.83)
        if ra is None: continue
        ax, c, rad, half = ra
        if rad < 0.004: continue
        cand.append((i, ax, c, rad, half))
    # (on one line: the same axis, through the same point)
    n = len(cand); parent = list(range(n))
    def find(a):
        while parent[a] != a: parent[a] = parent[parent[a]]; a = parent[a]
        return a
    for a in range(n):
        for b in range(a + 1, n):
            ia, axa, ca, ra_, ha = cand[a]; ib, axb, cb, rb, hb = cand[b]
            if abs(axa @ axb) < 0.996: continue
            d = cb - ca; perp = d - axa * (d @ axa)
            if np.linalg.norm(perp) > 0.006: continue
            # (beside each other along it: touching, or nearly)
            if abs(d @ axa) > ha + hb + 0.02: continue
            parent[find(a)] = find(b)
    groups = {}
    for a in range(n): groups.setdefault(find(a), []).append(a)
    out_g = []
    for mem in groups.values():
        seeds = [m for m in mem if recs[cand[m][0]]["seed"]]
        if not seeds: continue
        rmax = max(cand[m][3] for m in seeds)
        mem = [m for m in mem if recs[cand[m][0]]["seed"] or cand[m][3] <= 1.15 * rmax]
        ax = cand[seeds[0]][1]
        # (pointing the way most of its parts' axes do, by the link's axes' signs)
        if ax[int(np.argmax(np.abs(ax)))] < 0: ax = -ax
        pts = np.concatenate([[cand[m][2] + ax * cand[m][4], cand[m][2] - ax * cand[m][4]] for m in mem])
        t = pts @ ax
        c0 = cand[seeds[0]][2]
        c = c0 - ax * (c0 @ ax) + ax * (t.min() + t.max()) / 2
        out_g.append([ax, c, rmax, (t.max() - t.min()) / 2, [cand[m][0] for m in mem], [recs[cand[m][0]]["seed"] for m in seeds]])
    return out_g

def seed_kind(r, spec):
    if SEED.search(r["leaf"]) and not NOT_SEED.search(r["leaf"]): return "wheel"
    if any(re.search(x, r["full"], re.I) for x in spec.get("spin", [])): return "spin"
    if any(re.search(x, r["full"], re.I) for x in spec.get("drive", [])): return "drive"
    return None

def write_links(recs, spec, outdir):
    """each link's GLB: node 0 what doesn't turn, then a node per turning group (and, for a swerve
    wheel, a node of what steers with it: its fork, by the spec's "steer" names)"""
    steer_rx = [re.compile(p, re.I) for p in spec.get("steer", [])]
    log = []
    for l in spec["links"]:
        R = [{**r, "seed": seed_kind(r, spec)} for r in recs if r["link"] == l["name"]]
        node_of = {}
        nodes = [{"name": l["name"], "extras": None, "parts": []}]
        def node(extras, name):
            nodes.append({"name": name, "extras": extras, "parts": []}); return len(nodes) - 1
        for gi, (ax, c, rad, half, idx, kinds) in enumerate(spinners(R)):
            # (a swerve wheel: on the chassis, low, near a corner, its axis level)
            drive = l["name"] == "chassis" and abs(ax[1]) < 0.2 and c[1] < 0.09 and 0.03 < rad < 0.07 and abs(c[0]) > 0.12 and abs(c[2]) > 0.12
            # (picked as a swerve wheel's only by the spec's "drive" names: the wheel itself, not the
            # module's gears)
            if all(k == "drive" for k in kinds) and not (drive and rad > 0.045): continue
            names = sorted({R[i]["leaf"] for i in idx})
            sp = {"axis": [round(float(v), 5) for v in ax], "center": [round(float(v), 5) for v in c], "radius": round(float(rad), 5),
                  "half": round(float(half), 5), "drive": bool(drive), "parts": names[:12]}
            # (the sim's roller group that runs it, where the sim's rollers aren't where the CAD's are:
            # the spec's "spin_as", [names, group, +1 or -1 (the way it turns for the group's positive
            # speed, about its axis as written), or "z" (the sign of its middle's z)])
            for rx, grp, sense in spec.get("spin_as", []):
                if any(re.search(rx, R[i]["full"], re.I) for i in idx):
                    sp["group"] = grp
                    sp["sense"] = float(np.sign(c[2]) or 1.0) if sense == "z" else float(sense)
                    break
            k = node({"spin": sp}, f"spin{gi}")
            for i in idx: node_of[i] = k
            log.append(f"  {l['name']:9s} spin{gi:<3d} {'drive ' if drive else ''}{('as ' + sp['group'] + ' %+g ' % sp['sense']) if 'group' in sp else ''}axis {np.round(ax, 3)} at {np.round(c, 3)} r {rad:.3f} half {half:.3f}: {len(idx)} parts: {', '.join(n[:40] for n in names[:6])}")
            if drive and steer_rx:
                # (its fork and what's in it: by name, beside the wheel, below the module's top)
                fork = [i for i, r in enumerate(R) if i not in node_of and any(x.search(r["full"]) for x in steer_rx)
                        and math.hypot(*((r["P"].min(0) + r["P"].max(0)) / 2 - c)[[0, 2]]) < 0.08 and r["P"][:, 1].max() < c[1] + 0.09]
                if fork:
                    sp["steer"] = True
                    k = node({"spin": {**sp, "steer_only": True, "parts": sorted({R[i]["leaf"] for i in fork})[:12]}}, f"steer{gi}")
                    for i in fork: node_of[i] = k
                    log.append(f"  {'':9s} steer{gi:<2d} {len(fork)} parts: {', '.join(sorted({R[i]['leaf'][:30] for i in fork})[:8])}")
        for i, r in enumerate(R): nodes[node_of.get(i, 0)]["parts"].append(r)
        def prims(parts):
            by = {}
            for r in parts: by.setdefault(r["rgb"], []).append(r)
            out = []
            for rgb, rs in by.items():
                off = np.cumsum([0] + [len(r["P"]) for r in rs])[:-1]
                out.append((glbio.material(rgb), np.concatenate([r["P"] for r in rs]), np.concatenate([r["N"] for r in rs]),
                            np.concatenate([r["T"] + o for r, o in zip(rs, off)])))
            return out
        tris, _ = glbio.write_glb(os.path.join(outdir, f"{l['name']}.glb"), [{"name": n["name"], "extras": n["extras"], "prims": prims(n["parts"])} for n in nodes])
        print(f"{l['name']}: {tris} triangles, {sum(1 for n in nodes[1:] if not n['extras']['spin'].get('steer_only'))} turning")
    print("turning:"); print("\n".join(log))


if __name__ == "__main__":
    import json, pickle
    d = pickle.load(open(sys.argv[1], "rb"))
    spec = json.load(open(sys.argv[2]))
    os.makedirs(sys.argv[3], exist_ok=True)
    write_links(d["recs"], spec, sys.argv[3])
