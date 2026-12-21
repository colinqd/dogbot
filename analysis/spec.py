"""Part spec in assembly coordinates: outer outline (polyline) + through holes (min radius per axis)."""
import sys, json, math, re
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, cylinders, solid_points
from steplib import axis_placement
from layout import part_loops

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()

def area(loop):
    x, y = loop[:, 0], loop[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, geom_rep.get(rep), T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
seen = set(); parts = []
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo or 'Servo' in nm:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.append((nm, geo, T))

def rdp(pts, eps=0.03):
    if len(pts) < 3:
        return np.array(pts)
    keep = np.zeros(len(pts), bool); keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        a, b = pts[i], pts[j]
        ab = b - a
        L = np.linalg.norm(ab)
        best, bi = -1, -1
        for k in range(i + 1, j):
            if L < 1e-12:
                d = np.linalg.norm(pts[k] - a)
            else:
                d = abs(np.cross(ab, pts[k] - a)) / L
            if d > best:
                best, bi = d, k
        if best > eps:
            keep[bi] = True
            stack += [(i, bi), (bi, j)]
    return pts[keep]

spec = []
for nm, geo, T in parts:
    R, t = T[:3, :3], T[:3, 3]
    lps = [lp @ R.T + t for lp in part_loops(s, geo)]
    outer = max(lps, key=area)[:, :2]
    P = solid_points(s, geo) @ R.T + t
    z0, z1 = float(P[:, 2].min()), float(P[:, 2].max())
    # holes: group cylinders by axis, take min radius
    grp = {}
    for rad, p, ax in cylinders(s, geo):
        w = R @ np.array(p) + t
        a = R @ np.array(ax)
        if abs(abs(a[2]) - 1) > 0.01:
            continue
        k = (round(w[0], 1), round(w[1], 1))
        grp.setdefault(k, []).append(rad)
    holes = [dict(x=float(k[0]), y=float(k[1]), r=float(min(v)), rmax=float(max(v))) for k, v in grp.items()]
    simp = rdp(outer, 0.02)
    # ensure closed polygon without duplicate end point
    if np.linalg.norm(simp[0] - simp[-1]) < 0.05:
        simp = simp[:-1]
    spec.append(dict(name=nm, z0=round(z0, 2), z1=round(z1, 2),
                     outline=[[round(float(x), 3), round(float(y), 3)] for x, y in simp],
                     holes=holes))
    print(f"{nm:<8} z={z0:6.1f}..{z1:5.1f} t={z1 - z0:5.1f} outline={len(simp):3d}pts  holes={len(holes)}")
    for h in sorted(holes, key=lambda d: (d['y'], d['x'])):
        print(f"    ({h['x']:7.2f},{h['y']:7.2f})  r_thru={h['r']:5.2f}  r_max={h['rmax']:5.2f}")

with open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', 'w', encoding='utf-8') as f:
    json.dump(spec, f, ensure_ascii=False, indent=1)
print('\nwrote spec_raw.json')
