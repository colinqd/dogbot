import sys, os, json
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, cylinders, solid_points
from steplib import axis_placement

np.set_printoptions(suppress=True, precision=2)

def build(conv='A1invA2'):
    s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
    inst = []
    def walk(pd, T, depth, hist):
        rep = pd_rep.get(pd)
        geo = geom_rep.get(rep)
        inst.append(dict(pd=pd, rep=rep, geo=geo, T=T.copy(), depth=depth, hist=hist))
        for k in children.get(pd, []):
            krep = pd_rep.get(k)
            ts = pair_rel.get((rep, krep), [])
            if not ts:
                ts = pair_rel.get((krep, rep), [])
            key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
            for i, t in enumerate(ts):
                ap = s.refs(t)
                A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
                M = A1 @ np.linalg.inv(A2) if conv == 'A1invA2' else A2 @ np.linalg.inv(A1)
                walk(k, T @ M, depth + 1, hist + (i,))
    root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
    walk(root, np.eye(4), 0, ())
    return s, inst

s, inst = build()
for r in inst:
    if r['depth'] == 0 or not r['geo']:
        continue
    T = r['T']
    cz = cylinders(s, r['geo'])
    P = solid_points(s, r['geo'])
    W = P @ T[:3, :3].T + T[:3, 3]
    print(f"{'  '*r['depth']}{r['pd']} geo={r['geo']} npts={len(P)} bbox={np.round(W.min(0),1)}..{np.round(W.max(0),1)} cyl={len(cz)}")
    # axis directions histogram
    if cz:
        dirs = np.array([c[2] for c in cz])
        labs = {}
        for d in dirs:
            k = tuple(np.round(np.abs(d), 0).astype(int))
            labs[k] = labs.get(k, 0) + 1
        print('    axes:', {k: v for k, v in sorted(labs.items(), key=lambda x: -x[1])})
