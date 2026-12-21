import sys, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement, parse_point
from layout import face_loops

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
import re
E = s.ent
OUT = open(r'D:\MyProg\DOGBOT\analysis\cylfac.txt', 'w', encoding='utf-8')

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
    if depth == 0 or not geo:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.append((nm, geo, T))

for nm, geo, T in parts:
    if 'Servo' in nm:
        continue
    print('###', nm, file=OUT)
    seen = set(); stack = list(s.refs(geo))
    faces = []
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        if E.get(u, '').startswith('CYLINDRICAL_SURFACE'):
            faces.append(u)
        stack.extend(v for v in s.refs(u) if v not in seen)
    for f in faces:
        refs = s.refs(f)
        A = axis_placement(s, refs[0])
        r = float(re.search(r',\s*([-+0-9.eE]+)\s*\)\s*;?$', E[f]).group(1)) if re.search(r',\s*([-+0-9.eE]+)\s*\)', E[f]) else -1
        loops = face_loops(s, f)
        for lp in loops:
            W = lp @ T[:3, :3].T + T[:3, 3]
            c = A[:3, 3] @ T[:3, :3].T + T[:3, 3]
            ax = T[:3, :3] @ A[:3, 2]
            u = np.cross(ax, [1, 0, 0])
            if np.linalg.norm(u) < 0.1:
                u = np.cross(ax, [0, 1, 0])
            u /= np.linalg.norm(u)
            v = np.cross(ax, u)
            d = W - c
            ang = np.degrees(np.arctan2(d @ v, d @ u))
            ang = np.sort(ang)
            gaps = np.diff(np.concatenate([ang, [ang[0] + 360]]))
            span = 360 - gaps.max()
            print(f'  r={r:5.2f} c=({c[0]:7.2f},{c[1]:7.2f}) n={len(lp):3d} span={span:6.1f} zr=[{W[:,2].min():6.2f},{W[:,2].max():6.2f}]', file=OUT)
OUT.close()
print('ok')
