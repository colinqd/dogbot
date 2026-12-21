"""Strict variant: all pins must sit in ORIGINAL part material (no new bosses).

Only holes move; ankle made an exact parallelogram by moving S.
"""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM
import opt_leg_v9b as B

warnings.filterwarnings('ignore')
WALL = 3.6
BOUNDS = [(50, 70), (45, 65), (55, 80), (-95, -55), (20, 70), (146, 164), (10, 16),
          (18, 27), (27, 36), (168, 192), (191, 197)]
NAMES = B.NAMES
H = LM.H


def pen_strict(leg):
    pen = 0.0
    for tag, pt, part in (('Q', leg.Q0, '小腿骨'), ('C', leg.C0, '凸轮'),
                          ('S', leg.S0, '大腿骨'), ('F', leg.F0, '脚')):
        m, dout = B.margin(pt, part)
        if m < WALL:
            pen += (WALL - m) * 15.0 + (0 if m >= 0 else (dout + 5.0) * 10.0)
    height = H[1] - leg.TOE0[1]
    if not (150 <= height <= 172):
        pen += (abs(height - 161) - 11) * 5.0
    if not (10 <= leg.TOE0[0] <= 45):
        pen += (abs(leg.TOE0[0] - 28) - 18) * 2.0
    if not (45 <= leg.Lcq <= 85):
        pen += 10.0
    st0 = leg.solve(0, 0)
    if st0 is None:
        pen += 100.0
    elif st0['mu'] < 50.0:
        pen += (50.0 - st0['mu']) * 2.0
    return pen


def obj(x):
    x = np.clip(x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*x)
    pen = pen_strict(leg)
    if pen > 0:
        return 1000.0 + pen * 20.0
    m = B.metrics(leg)
    if m is None:
        return 900.0
    return -B.score_from(m)


if __name__ == '__main__':
    t0 = time.time()
    res = differential_evolution(obj, BOUNDS, maxiter=150, popsize=18, tol=0.003,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=11,
                                 polish=False, disp=False)
    print('DE f=%.2f  %.1fs' % (res.fun, time.time() - t0))
    x0 = np.clip(res.x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    r2 = minimize(obj, x0, method='Nelder-Mead', options=dict(maxiter=4000, xatol=1e-3, fatol=1e-4))
    xb = np.clip(r2.x if r2.fun < res.fun else x0, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*xb)
    pen = pen_strict(leg)
    m = B.metrics(leg)
    d = dict(params=dict(zip(NAMES, [float(v) for v in xb])), penalty=pen,
             mu0=leg.solve(0, 0)['mu'], Lcq=leg.Lcq,
             Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
             K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist(),
             metrics=m, score=B.score_from(m) if m else None)
    print(json.dumps(d, indent=1, ensure_ascii=False))
    json.dump(d, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_strict.json', 'w'), ensure_ascii=False, indent=1)
