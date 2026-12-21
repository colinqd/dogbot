"""Final run: widen alpha_Q, fine-grid verification, baseline vs minimal-change vs optimum."""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM
import opt_final_v9 as F

warnings.filterwarnings('ignore')

BOUNDS = list(F.BOUNDS)
BOUNDS[9] = (168.0, 200.0)     # alpha_Q wider
BOUNDS[2] = (55.0, 80.0)       # Ltoe


def metrics_fine(leg, hstep=3.0, pstep=5.0, mu_min=38.0, beta_lim=(-10.0, 115.0),
                 hmax=40.0, pmax=70.0):
    hs = np.arange(-hmax, hmax + 0.01, hstep)
    ps = np.arange(-pmax, pmax + 0.01, pstep)
    rows = []
    for h in hs:
        for p in ps:
            st = leg.solve(float(h), float(p))
            if st is None or st['mu'] < mu_min:
                continue
            if not (beta_lim[0] <= st['beta'] <= beta_lim[1]):
                continue
            st['h'] = float(h); st['psi'] = float(p)
            rows.append(st)
    if len(rows) < 40:
        return None
    pts = np.array([r['TOE'] for r in rows])
    area = float(ConvexHull(pts).volume)
    y0 = leg.TOE0[1]
    band = [r for r in rows if abs(r['TOE'][1] - y0) <= 15.0]
    stride = float(np.ptp([r['TOE'][0] for r in band])) if len(band) > 2 else 0.0
    mus = np.array([r['mu'] for r in rows])
    betas = np.array([r['beta'] for r in rows])
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            mq, mc = F.angles(leg, r)
            s['mu_c'] = mc
            s['Fc'] = abs(s['tau_psi']) / (leg.rc * math.sin(math.radians(max(mc, 1.0))))
            taus.append(s)
    if not taus:
        return None
    return dict(n=len(rows), area=area,
                x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                stride=stride, mu_min=float(mus.min()), mu_p10=float(np.percentile(mus, 10)),
                beta_min=float(betas.min()), beta_max=float(betas.max()),
                tau_psi=float(max(abs(s['tau_psi']) for s in taus)),
                tau_h=float(max(abs(s['tau_h']) for s in taus)),
                mu_c_min=float(min(s['mu_c'] for s in taus)),
                Fc=float(max(s['Fc'] for s in taus)),
                sv_min=float(min(s['sv_min'] for s in taus)),
                y_min=float(pts[:, 1].min()), y_max=float(pts[:, 1].max()),
                n_stance=len(taus))


def score_of(m):
    return F.score_from(m)


def make_obj(strict_q=True):
    def obj(x):
        x = np.clip(x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
        leg = LM.Leg(*x)
        pen, _ = F.pen_leg(leg, strict_q=strict_q)
        if pen > 0:
            return 1000.0 + pen * 20.0
        m = F.metrics(leg)
        if m is None:
            return 900.0
        return -F.score_from(m)
    return obj


def run(fixed=None, seed=3, maxiter=120, popsize=15):
    free_idx = [i for i in range(len(F.NAMES)) if not (fixed and F.NAMES[i] in fixed)]

    def expand(u):
        x = np.zeros(len(F.NAMES))
        for j, i in enumerate(free_idx):
            x[i] = u[j]
        if fixed:
            for k, v in fixed.items():
                x[F.NAMES.index(k)] = v
        return x

    obj = make_obj(True)

    def f2(u):
        return obj(expand(u))
    sub = [BOUNDS[i] for i in free_idx]
    res = differential_evolution(f2, sub, maxiter=maxiter, popsize=popsize, tol=0.003,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=seed,
                                 polish=False, disp=False)
    u0 = np.clip(res.x, [b[0] for b in sub], [b[1] for b in sub])
    r2 = minimize(f2, u0, method='Nelder-Mead', options=dict(maxiter=3000, xatol=1e-3, fatol=1e-4))
    u = np.clip(r2.x if r2.fun < res.fun else u0, [b[0] for b in sub], [b[1] for b in sub])
    x = np.clip(expand(u), [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*x)
    pen, info = F.pen_leg(leg, strict_q=True)
    mf = metrics_fine(leg)
    mq0, mc0 = F.angles(leg, leg.solve(0, 0))
    return dict(params=dict(zip(F.NAMES, [float(v) for v in x])), penalty=pen,
                mu0=mq0, muC0=mc0, Lcq=leg.Lcq, metrics=mf, score=score_of(mf),
                pins={k: [round(v[0], 2), round(v[1], 2)] for k, v in info.items()},
                Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
                K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist())


if __name__ == '__main__':
    out = {}
    # baseline fine
    b = LM.from_orig()
    bm = metrics_fine(b, mu_min=20.0)
    bmq, bmc = F.angles(b, b.solve(0, 0))
    print('BASELINE fine:', json.dumps({k: round(v, 1) for k, v in bm.items() if isinstance(v, float)}),
          'mu0 %.1f muC0 %.1f Lcq %.2f' % (bmq, bmc, b.Lcq))
    out['baseline'] = dict(params=dict(zip(F.NAMES, [float(LM.ORIG[k]) for k in F.NAMES])),
                           metrics=bm, mu0=bmq, muC0=bmc, Lcq=b.Lcq,
                           Q0=b.Q0.tolist(), C0=b.C0.tolist(), S0=b.S0.tolist(), F0=b.F0.tolist(),
                           K0=b.K0.tolist(), A0=b.A0.tolist(), TOE0=b.TOE0.tolist())

    for tag, fixed, seed in (('full', None, 3), ('orig_main', {'Lt': 60.0, 'Ls': 55.0, 'Ltoe': 68.0}, 5)):
        t0 = time.time()
        d = run(fixed=fixed, seed=seed)
        out[tag] = d
        print('\n=== %s (%.0fs) pen %.2f score %.3f ===' % (tag, time.time() - t0, d['penalty'], d['score'] or -9))
        for k in F.NAMES:
            print('   %-9s %.3f' % (k, d['params'][k]))
        print('   pins', d['pins'], 'mu0 %.1f muC0 %.1f Lcq %.2f' % (d['mu0'], d['muC0'], d['Lcq']))
        print('   K0', [round(v, 2) for v in d['K0']], 'A0', [round(v, 2) for v in d['A0']],
              'TOE0', [round(v, 2) for v in d['TOE0']])
        print('   S0', [round(v, 2) for v in d['S0']], 'F0', [round(v, 2) for v in d['F0']])
        print('   ' + json.dumps({k: round(v, 1) for k, v in d['metrics'].items() if isinstance(v, float)}))
    json.dump(out, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_final.json', 'w'), ensure_ascii=False, indent=1)
