"""Alternative optima: posture / load / range / compact-structure."""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM
import opt_final_v9 as F
import final_design_v9 as FD

warnings.filterwarnings('ignore')
H = LM.H

# use the same bounds as final_design_v9 but allow longer toe for the range case
BOUNDS = list(FD.BOUNDS)
BOUNDS[9] = (168.0, 215.0)
BOUNDS[10] = (190.0, 200.0)
NAMES = F.NAMES


def metrics(leg, beta_lim=(12.0, 115.0)):
    return F.metrics(leg, mu_min=38.0, beta_lim=beta_lim)


def base_pen(leg, strict_q=True):
    pen, info = F.pen_leg(leg, strict_q=strict_q)
    h = H[1] - leg.TOE0[1]
    if not (155.7 <= h <= 160.7):
        pen += (abs(h - 158.2) - 2.5) * 6.0
    return pen, info


def run(obj_builder, seed=1, maxiter=90, popsize=14, fixed=None):
    free = [i for i in range(len(NAMES)) if not (fixed and NAMES[i] in fixed)]

    def expand(u):
        x = np.zeros(len(NAMES))
        for j, i in enumerate(free):
            x[i] = u[j]
        if fixed:
            for k, v in fixed.items():
                x[NAMES.index(k)] = v
        return np.clip(x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])

    def f(u):
        return obj_builder(expand(u))

    sub = [BOUNDS[i] for i in free]
    res = differential_evolution(f, sub, maxiter=maxiter, popsize=popsize, tol=0.004,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=seed,
                                 polish=False, disp=False)
    u0 = np.clip(res.x, [b[0] for b in sub], [b[1] for b in sub])
    r2 = minimize(f, u0, method='Nelder-Mead', options=dict(maxiter=2500, xatol=1e-3, fatol=1e-4))
    u = np.clip(r2.x if r2.fun < res.fun else u0, [b[0] for b in sub], [b[1] for b in sub])
    x = expand(u)
    leg = LM.Leg(*x)
    pen, info = base_pen(leg)
    m = FD.metrics_fine(leg, hstep=4.0, pstep=6.0, mu_min=38.0, beta_lim=(12.0, 115.0))
    mq0, mc0 = F.angles(leg, leg.solve(0, 0))
    return dict(params=dict(zip(NAMES, [float(v) for v in x])), penalty=pen,
                mu0=mq0, muC0=mc0, Lcq=leg.Lcq, metrics=m,
                pins={k: [round(v[0], 2), round(v[1], 2)] for k, v in info.items()},
                Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
                K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist())


def feasible(leg, m, area_min=0.0):
    pen, _ = base_pen(leg)
    if pen > 0:
        return None
    if m is None or m['area'] < area_min:
        return None
    return m


# ---------- B: load / force optimum ----------
def obj_load(x):
    leg = LM.Leg(*x)
    m = metrics(leg)
    if feasible(leg, m) is None:
        return 1000.0 + max(0.0, base_pen(leg)[0]) * 20.0
    # minimise worst actuator torque, coupler force and design torque, keep decent range
    cost = (max(m['tau_psi'], m['tau_h']) / 800.0
            + 0.6 * m['Fc'] / 30.0
            - 0.15 * min(m['area'], 15000) / 9000.0
            - 0.15 * min(m['stride'], 140) / 90.0
            + 0.15 * 45.0 / max(m['mu_min'], 10.0)
            + 0.10 * 60.0 / max(m['sv_min'], 10.0))
    return cost


# ---------- C: range optimum (allow toe 80) ----------
def obj_range(x):
    leg = LM.Leg(*x)
    m = metrics(leg)
    if feasible(leg, m) is None:
        return 1000.0 + max(0.0, base_pen(leg)[0]) * 20.0
    return -(0.55 * min(m['area'], 20000) / 9000.0 + 0.45 * min(m['stride'], 170) / 90.0
             + 0.10 * min(m['mu_min'], 55) / 55.0)


# ---------- D: structural compactness / least part change ----------
def obj_compact(x):
    leg = LM.Leg(*x)
    m = metrics(leg)
    if feasible(leg, m, area_min=12500.0) is None:
        return 1000.0 + max(0.0, base_pen(leg)[0]) * 20.0
    # keep holes close to original positions & coupler short (compact, few part changes)
    d = (abs(leg.rq - 25.0) / 25.0 + abs(leg.rc - 33.84) / 33.84
         + abs(leg.alpha_Q - 180.02) / 180.0 + abs(leg.psi_C - 193.36) / 193.36
         + abs(leg.alpha_KS - 150.02) / 150.0 + abs(leg.rKS - 15.0) / 15.0
         + abs(leg.Lcq - 62.54) / 62.54)
    return d + 0.3 * (60.0 / max(m['sv_min'], 10.0)) + 0.2 * max(0.0, 52.0 - m['mu_min']) / 20.0


if __name__ == '__main__':
    out = {}
    for tag, ob, seed, kw in (('load', obj_load, 11, {}),
                              ('range', obj_range, 13, {}),
                              ('compact', obj_compact, 17, {})):
        t0 = time.time()
        d = run(ob, seed=seed, **kw)
        out[tag] = d
        print('\n=== %s (%.0fs) pen %.2f ===' % (tag, time.time() - t0, d['penalty']))
        for k in NAMES:
            print('   %-9s %.2f' % (k, d['params'][k]))
        print('   mu0 %.1f muC0 %.1f Lcq %.2f' % (d['mu0'], d['muC0'], d['Lcq']))
        if d['metrics']:
            print('   ' + json.dumps({k: round(v, 1) for k, v in d['metrics'].items() if isinstance(v, float)}))
    json.dump(out, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_alt.json', 'w'), ensure_ascii=False, indent=1)
