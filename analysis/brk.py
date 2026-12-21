"""Inspect the hip bracket: face loops by Z plane, find servo pockets."""
import sys, json
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from layout import part_loops

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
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
for pd, geo, T, depth, nm in inst:
    if nm == '髋关节双舵机座':
        break

def area(l):
    x, y = l[:, 0], l[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

R, t = T[:3, :3], T[:3, 3]
lps = [lp @ R.T + t for lp in part_loops(s, geo)]
print('n loops', len(lps))
info = []
for lp in lps:
    z = lp[:, 2]
    info.append((float(z.min()), float(z.max()), area(lp[:, :2]), lp))
info.sort(key=lambda a: (-a[2]))
for zmin, zmax, ar, lp in info[:14]:
    print('z=%.2f..%.2f  area=%8.1f  n=%3d  bbox x[%.1f,%.1f] y[%.1f,%.1f]'
          % (zmin, zmax, ar, len(lp), lp[:, 0].min(), lp[:, 0].max(), lp[:, 1].min(), lp[:, 1].max()))

# top face (z=8) loops = pockets
print('\n--- loops on the z=8 plane ---')
for zmin, zmax, ar, lp in info:
    if abs(zmax - 8.0) < 0.05 and abs(zmin - 8.0) < 0.05:
        print('area %.1f  bbox x[%.2f,%.2f] y[%.2f,%.2f] n=%d' % (ar, lp[:, 0].min(), lp[:, 0].max(), lp[:, 1].min(), lp[:, 1].max(), len(lp)))
