import re, sys
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, solid_points
from steplib import axis_placement

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
np.set_printoptions(suppress=True, precision=3)
for i in [5968, 20182, 34999, 34800, 4831, 4141, 5291, 12152, 24306, 33449, 26122, 21344, 22022]:
    refs = s.refs(i)
    t = refs[2]
    ap = s.refs(t)
    print(f'rel {i} reps={refs[:2]} idt={t} ap={ap}  pd={rep_pd.get(refs[0])},{rep_pd.get(refs[1])} names={name(rep_pd.get(refs[0])) if rep_pd.get(refs[0]) else "?"} | {name(rep_pd.get(refs[1])) if rep_pd.get(refs[1]) else "?"}')
    A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
    print('   A1 t=', np.round(A1[:3, 3], 2), 'A2 t=', np.round(A2[:3, 3], 2))
