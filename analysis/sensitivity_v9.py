"""Sensitivity: toe length, fixed original main lengths, and final design printout."""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM
import opt_final_v9 as F

warnings.filterwarnings('ignore')


def run(fixed=None, bounds_override=None, seed=3, maxiter=90, popsize=14):
    bnds = list(F.BOUNDS)
    if bounds_override:
        for k, v in bounds_override.items():
            i = F.NAMES.index(k)
            bnds[i] = v
    free_idx = [i for i in range(len(F.NAMES)) if not (fixed and F.NAMES[i] in fixed)]

    def expand(u):
        x = np.zeros(len(F.NAMES))
        for j, i in enumerate(free_idx):
            x[i] = u[j]
        if fixed:
            for k, v in fixed.items():
                x[F.NAMES.index(k)] = v
        return x

    def obj(u):
        x = expand(u)
        x = np.clip(x, [b[0] for b in F.BOUNDS], [b[1] for b in F.BOUNDS])
        leg = LM.Leg(*x)
        pen, _ = F.pen_leg(leg, strict_q=True)
        if pen > 0:
            return 1000.0 + pen * 20.0
        m = F.metrics(leg)
        if m is None:
            return 900.0
        return -F.score_from(m)

    sub = [bnds[i] for i in free_idx]
    res = differential_evolution(obj, sub, maxiter=maxiter, popsize=popsize, tol=0.004,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=seed,
                                 polish=False, disp=False)
    u0 = np.clip(res.x, [b[0] for b in sub], [b[1] for b in sub])
    r2 = minimize(obj, u0, method='Nelder-Mead', options=dict(maxiter=2500, xatol=1e-3, fatol=1e-4))
    u = np.clip(r2.x if r2.fun < res.fun else u0, [b[0] for b in sub], [b[1] for b in sub])
    x = np.clip(expand(u), [b[0] for b in F.BOUNDS], [b[1] for b in F.BOUNDS])
    leg = LM.Leg(*x)
    pen, info = F.pen_leg(leg, strict_q=True)
    m = F.metrics(leg)
    mq0, mc0 = F.angles(leg, leg.solve(0, 0))
    return dict(params=dict(zip(F.NAMES, [float(v) for v in x])), penalty=pen,
                mu0=mq0, muC0=mc0, Lcq=leg.Lcq, metrics=m,
                score=F.score_from(m) if m else None,
                Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
                K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist())


if __name__ == '__main__':
    cases = [
        ('Ltoe=68', dict(fixed={'Ltoe': 68.0})),
        ('Ltoe<=72', dict(bounds_override={'Ltoe': (55, 72)})),
        ('orig_main', dict(fixed={'Lt': 60.0, 'Ls': 55.0, 'Ltoe': 68.0})),
    ]
    out = {}
    for tag, kw in cases:
        t0 = time.time()
        d = run(**kw)
        out[tag] = d
        print('\n=== %s (%.0fs) pen %.2f score %.3f ===' % (tag, time.time() - t0, d['penalty'], d['score'] or -9))
        for k in ('Lt', 'Ls', 'Ltoe', 'th0', 'beta0', 'alpha_KS', 'rKS', 'rq', 'rc', 'alpha_Q', 'psi_C'):
            print('   %-9s %.2f' % (k, d['params'][k]))
        print('   mu0 %.1f muC0 %.1f Lcq %.2f' % (d['mu0'], d['muC0'], d['Lcq']))
        if d['metrics']:
            print('   ' + json.dumps({k: round(v, 1) for k, v in d['metrics'].items() if isinstance(v, float)}))
    json.dump(out, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_sens.json', 'w'), ensure_ascii=False, indent=1)
