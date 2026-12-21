import sys, os, json
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, cylinders, solid_points
from steplib import axis_placement

OUT = r'D:\MyProg\DOGBOT\analysis\report.txt'
f = open(OUT, 'w', encoding='utf-8')
def P(*a):
    print(*a, file=f)

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append(dict(pd=pd, rep=rep, geo=geom_rep.get(rep), T=T.copy(), depth=depth, name=name(pd)))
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
for r in inst:
    if r['depth'] == 0 or not r['geo']:
        continue
    key = (r['pd'], tuple(np.round(r['T'], 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.append(r)

P('=== INSTANCES ===')
for k, r in enumerate(parts):
    T = r['T']
    PW = solid_points(s, r['geo']) @ T[:3, :3].T + T[:3, 3]
    lo, hi = PW.min(0), PW.max(0)
    P(f"[{k:2d}] {r['name']:<40} bbox X[{lo[0]:7.2f},{hi[0]:7.2f}] Y[{lo[1]:7.2f},{hi[1]:7.2f}] Z[{lo[2]:6.2f},{hi[2]:6.2f}]")

P('\n=== HOLES (world coords, axis ||Z) ===')
rows = []
for k, r in enumerate(parts):
    T = r['T']
    for rad, p, a in cylinders(s, r['geo']):
        w = T[:3, :3] @ np.array(p) + T[:3, 3]
        wa = T[:3, :3] @ np.array(a)
        if abs(abs(wa[2]) - 1) > 0.01 or rad < 0.9:
            continue
        rows.append((k, r['name'], rad, w[0], w[1], w[2]))
rows.sort(key=lambda t: (round(t[3] / 2) * 2, round(t[4] / 2) * 2, t[2]))
for k, nm, rad, x, y, z in rows:
    P(f"  [{k:2d}] {nm:<40} r={rad:6.2f}  ({x:8.2f},{y:8.2f}) z={z:7.2f}")

# cluster by XY within 0.5mm
P('\n=== PIN COINCIDENCE (clusters of holes sharing an axis within 0.5mm) ===')
cl = []
for k, nm, rad, x, y, z in rows:
    for c in cl:
        if abs(c['x'] - x) < 0.5 and abs(c['y'] - y) < 0.5:
            c['items'].append((k, nm, rad, z))
            break
    else:
        cl.append(dict(x=x, y=y, items=[(k, nm, rad, z)]))
for c in cl:
    names = sorted(set(i[1] for i in c['items']))
    rads = sorted(set(round(i[2], 2) for i in c['items']))
    zs = [i[3] for i in c['items']]
    P(f"  ({c['x']:7.2f},{c['y']:7.2f})  radii={rads}  z=[{min(zs):.1f},{max(zs):.1f}]")
    P(f"        parts: {names}")
f.close()
print('done')
