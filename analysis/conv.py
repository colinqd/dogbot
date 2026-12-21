import re, sys
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, solid_points
from steplib import axis_placement

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()

def show(conv):
    print('=' * 30, conv)
    for i, b in s.ent.items():
        if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b and i in (5968, 20182, 34999, 34800, 4831, 4141, 5291):
            refs = s.refs(i)
            r1, r2, t = refs[0], refs[1], refs[2]
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            M = A2 @ np.linalg.inv(A1) if conv == 'A2A1' else A1 @ np.linalg.inv(A2)
            child = r2
            geo = geom_rep.get(child)
            pd = rep_pd.get(child)
            nm = name(pd) if pd else '?'
            P = solid_points(s, geo) if geo else np.zeros((0, 3))
            if len(P) == 0:
                print(nm, 'no geo'); continue
            W = P @ M[:3, :3].T + M[:3, 3]
            print(f'  {nm:<34} t={np.round(M[:3,3],2)} bbox {np.round(W.min(0),1)} {np.round(W.max(0),1)}')
    print('  A1 =', np.round(axis_placement(s, s.refs(5968)[2] and 0) if False else 0, 1))

show('A2A1')
show('A1invA2')
# print common placement 13835
print('placement 13835:', np.round(axis_placement(s, 13835), 3))
