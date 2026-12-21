"""All-gait optimum: torque headroom for jump/climb + range for run + stiffness."""
from __future__ import annotations
import json, time, warnings
import numpy as np
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM
import opt_final_v9 as F
import final_design_v9 as FD

warnings.filterwarnings('ignore')
H = LM.H
BOUNDS = list(FD.BOUNDS)
BOUNDS[9] = (168.0, 215.0)
BOUNDS[10] = (190.0, 200.0)
NAMES = F.NAMES


def base_pen(leg):
    pen, info = F.pen_leg(leg, strict_q=True)
    h = H[1] - leg.TOE0[1]
    if not (155.7 <= h <= 160.7):
        pen += (abs(h - 158.2) - 2.5) * 6.0
    return pen, info


def obj(x):
    x = np.clip(x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*x)
    pen, _ = base_pen(leg)
    if pen > 0:
        return 1000.0 + pen * 20.0
    m = F.metrics(leg, mu_min=38.0, beta_lim=(12.0, 115.0))
    if m is None:
        return 900.0
    cost = (0.55 * max(m['tau_psi'], m['tau_h']) / 800.0
            + 0.35 * m['Fc'] / 28.0
            - 0.35 * min(m['area'], 16500) / 9000.0
            - 0.25 * min(m['stride'], 160) / 90.0
            + 0.20 * 45.0 / max(m['mu_min'], 5.0)
            + 0.20 * 40.0 / max(m['sv_min'], 5.0)
            + 0.30 * max(0.0, 38.0 - m['sv_min']) / 38.0 * 10.0
            + 0.30 * max(0.0, m['tau_psi'] - 720.0) / 100.0)
    return cost


if __name__ == '__main__':
    t0 = time.time()
    res = differential_evolution(obj, BOUNDS, maxiter=80, popsize=13, tol=0.004,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=77,
                                 polish=False, disp=False)
    x0 = np.clip(res.x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    r2 = minimize(obj, x0, method='Nelder-Mead', options=dict(maxiter=2500, xatol=1e-3, fatol=1e-4))
    xb = np.clip(r2.x if r2.fun < res.fun else x0, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*xb)
    pen, info = base_pen(leg)
    mf = FD.metrics_fine(leg, hstep=3.0, pstep=5.0, mu_min=38.0, beta_lim=(12.0, 115.0))
    mq0, mc0 = F.angles(leg, leg.solve(0, 0))
    d = dict(params=dict(zip(NAMES, [float(v) for v in xb])), penalty=pen,
             mu0=mq0, muC0=mc0, Lcq=leg.Lcq, metrics=mf,
             pins={k: [round(v[0], 2), round(v[1], 2)] for k, v in info.items()},
             Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
             K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist())
    print('all-gait (%.0fs) pen %.2f' % (time.time() - t0, pen))
    for k in NAMES:
        print('   %-9s %.3f' % (k, d['params'][k]))
    print('   mu0 %.1f muC0 %.1f Lcq %.2f' % (mq0, mc0, leg.Lcq))
    print('   ' + json.dumps({k: round(v, 1) for k, v in mf.items() if isinstance(v, float)}))
    json.dump(d, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_allgait.json', 'w'), ensure_ascii=False, indent=1)
