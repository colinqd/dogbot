import numpy as np, math, json
import collide as CB
from overall_fig import fk, Q0, Q_NEW, psi0, T2_0
def limit(Qn, thr=1.5):
    lo=hi=None
    for d2 in np.arange(0,31,0.5):
        for sgn in (1,-1):
            worst=1e9
            for dt in np.arange(-45,45.1,3.0):
                r=fk(Qn, psi0+math.radians(dt), T2_0+math.radians(sgn*d2))
                if r is None: continue
                worst=min(worst, CB.seg_poly(r['C'], r['Q'], r['thigh']))
            if worst < thr:
                if sgn>0 and hi is None: hi=d2-0.5
                if sgn<0 and lo is None: lo=-(d2-0.5)
    return lo,hi
print('current Q  hip limit', limit(Q0))
print('new Q(-24,-76) hip limit', limit(Q_NEW))
