"""Refined optimisation: margins >=3.6mm, design mu>=50, DE + local polish."""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import differential_evolution, minimize
import leg_model_v9 as LM

warnings.filterwarnings('ignore')
CAD = r'D:\MyProg\DOGBOT\cad'
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
POLY = {}
HOLES = {}
for s in spec:
    POLY.setdefault(s['name'], []).append(np.array(s['outline'], float))
    HOLES.setdefault(s['name'], []).extend(s['holes'])
H = LM.H

BOUNDS = [(50, 70), (45, 65), (55, 80), (-95, -55), (20, 70), (146, 164), (10, 16),
          (20, 36), (27, 36), (168, 192), (191, 197)]
NAMES = ['Lt', 'Ls', 'Ltoe', 'th0', 'beta0', 'alpha_KS', 'rKS', 'rq', 'rc', 'alpha_Q', 'psi_C']
WALL = 3.6


def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i - 1]; x2, y2 = poly[i]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def dist_poly(pt, poly):
    p = np.asarray(pt, float); d = 1e9
    for i in range(len(poly)):
        a = poly[i - 1]; b = poly[i]; ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
        d = min(d, float(np.linalg.norm(p - (a + t * ab))))
    return d


def margin(pt, name):
    poly = POLY[name][0]
    if not inside(pt, poly):
        return -1.0, dist_poly(pt, poly)
    m = dist_poly(pt, poly)
    for h in HOLES[name]:
        hc = np.array([h['x'], h['y']])
        m = min(m, float(np.linalg.norm(pt - hc)) - h['r'])
    return m, 0.0


def penalties(leg):
    pen = 0.0
    info = {}
    for tag, pt, part in (('Q', leg.Q0, '小腿骨'), ('C', leg.C0, '凸轮'),
                          ('S', leg.S0, '大腿骨'), ('F', leg.F0, '脚')):
        m, dout = margin(pt, part)
        info[tag] = (m, dout)
        if m >= 0:
            if m < WALL:
                pen += (WALL - m) * 15.0
        else:
            if tag == 'Q' and dout <= 8.0:
                pen += dout * 0.25        # ear extension allowed but penalised mildly
            else:
                pen += (dout + 5.0) * 10.0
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
    return pen, info


def metrics(leg, mu_min=38.0, beta_lim=(-10.0, 115.0), hmax=40.0, pmax=70.0):
    hs = np.arange(-hmax, hmax + 0.01, 5.0)
    ps = np.arange(-pmax, pmax + 0.01, 10.0)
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
    try:
        area = float(ConvexHull(pts).volume)
    except Exception:
        return None
    y0 = leg.TOE0[1]
    band = [r for r in rows if abs(r['TOE'][1] - y0) <= 15.0]
    stride = float(np.ptp([r['TOE'][0] for r in band])) if len(band) > 2 else 0.0
    mus = np.array([r['mu'] for r in rows])
    betas = np.array([r['beta'] for r in rows])
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            taus.append(s)
    if not taus:
        return None
    return dict(n=len(rows), area=area,
                x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                stride=stride, mu_min=float(mus.min()), mu_p10=float(np.percentile(mus, 10)),
                beta_min=float(betas.min()), beta_max=float(betas.max()),
                tau_psi=float(max(abs(s['tau_psi']) for s in taus)),
                tau_h=float(max(abs(s['tau_h']) for s in taus)),
                sv_min=float(min(s['sv_min'] for s in taus)),
                y_min=float(pts[:, 1].min()), y_max=float(pts[:, 1].max()),
                n_stance=len(taus))


def score_from(m):
    if m is None:
        return -900.0
    return (0.30 * min(m['area'], 16000) / 9000.0
            + 0.25 * min(m['stride'], 140) / 90.0
            + 0.15 * min(m['mu_min'], 55) / 55.0
            - 0.20 * max(m['tau_psi'], m['tau_h']) / 800.0
            + 0.10 * min(m['sv_min'], 120) / 100.0)


def objective(x):
    leg = LM.Leg(*x)
    pen, _ = penalties(leg)
    if pen > 0:
        return 1000.0 + pen * 20.0
    m = metrics(leg)
    if m is None:
        return 900.0
    return -score_from(m)


def detail(x):
    leg = LM.Leg(*x)
    pen, info = penalties(leg)
    m = metrics(leg)
    return dict(params=dict(zip(NAMES, [float(v) for v in x])), penalty=pen,
                pins={k: (round(v[0], 2), round(v[1], 2)) for k, v in info.items()},
                mu0=leg.solve(0, 0)['mu'], Lcq=leg.Lcq,
                K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist(),
                S0=leg.S0.tolist(), F0=leg.F0.tolist(), Q0=leg.Q0.tolist(), C0=leg.C0.tolist(),
                metrics=m, score=score_from(m))


if __name__ == '__main__':
    t0 = time.time()
    # baseline with relaxed mu filter for reference
    bleg = LM.from_orig()
    bm = metrics(bleg, mu_min=20.0)
    print('BASELINE (mu>=20):', json.dumps({k: round(v, 1) for k, v in bm.items() if isinstance(v, float)}))
    print('  baseline design mu0=%.1f, Lcq=%.1f' % (bleg.solve(0, 0)['mu'], bleg.Lcq))

    res = differential_evolution(objective, BOUNDS, maxiter=120, popsize=16, tol=0.005,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=7, polish=False, disp=False)
    print('DE: f=%.2f in %.1fs' % (res.fun, time.time() - t0))
    # local polish
    x0 = np.array(res.x)
    r2 = minimize(objective, x0, method='Nelder-Mead',
                  options=dict(maxiter=3000, xatol=1e-3, fatol=1e-4, disp=False))
    xb = r2.x if r2.fun < res.fun else x0
    print('polish: f=%.2f' % min(r2.fun, res.fun))
    d = detail(xb)
    print(json.dumps(d, indent=1, ensure_ascii=False))
    json.dump(d, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_best.json', 'w'), ensure_ascii=False, indent=1)
