"""Final optimisation on the ORIGINAL architecture.

- pins re-drilled: old hole of the same pin is ignored
- Q strict mode: must stay in original shin material (margin>=3.6)
- metrics: workspace, stride, transmission angles mu_Q / mu_C, servo torques,
  coupler force per 10 N, Jacobian min singular value
"""
from __future__ import annotations
import json, math, sys, time, warnings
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
WALL = 3.6
OLD = {'Q': (-18.09, -68.15), 'C': (-47.21, -12.82), 'S': (5.61, -68.64), 'F': (47.46, -104.33)}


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


def margin(pt, name, skip_old=None):
    poly = POLY[name][0]
    if not inside(pt, poly):
        return -1.0, dist_poly(pt, poly)
    m = dist_poly(pt, poly)
    for h in HOLES[name]:
        hc = np.array([h['x'], h['y']])
        if skip_old is not None and np.linalg.norm(hc - np.array(skip_old)) < 0.6:
            continue
        m = min(m, float(np.linalg.norm(pt - hc)) - h['r'])
    return m, 0.0


def angles(leg, st):
    """mu_Q at rocker Q, mu_C at crank C (deg, folded to <=90)."""
    C, Q, K = st['C'], st['Q'], st['K']
    v1 = C - Q; v2 = K - Q
    mu_q = math.degrees(math.acos(np.clip(np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu_q = min(mu_q, 180 - mu_q)
    w1 = Q - C; w2 = LM.O1 - C
    mu_c = math.degrees(math.acos(np.clip(np.dot(w1, w2) / (np.linalg.norm(w1) * np.linalg.norm(w2)), -1, 1)))
    mu_c = min(mu_c, 180 - mu_c)
    return mu_q, mu_c


def pen_leg(leg, strict_q=True):
    pen = 0.0
    info = {}
    for tag, pt, part in (('Q', leg.Q0, '小腿骨'), ('C', leg.C0, '凸轮'),
                          ('S', leg.S0, '大腿骨'), ('F', leg.F0, '脚')):
        m, dout = margin(pt, part, skip_old=OLD[tag])
        info[tag] = (m, dout)
        if m >= 0:
            if m < WALL:
                pen += (WALL - m) * 15.0
        else:
            if (not strict_q) and tag == 'Q' and dout <= 8.0:
                pen += dout * 0.25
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
    else:
        mq, mc = angles(leg, st0)
        if mq < 50.0:
            pen += (50.0 - mq) * 2.0
        if mc < 35.0:
            pen += (35.0 - mc) * 2.0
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
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            mq, mc = angles(leg, r)
            s['mu_c'] = mc
            s['Fc'] = abs(s['tau_psi']) / (leg.rc * math.sin(math.radians(max(mc, 1.0))))
            taus.append(s)
    if not taus:
        return None
    return dict(n=len(rows), area=area,
                x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                stride=stride, mu_min=float(mus.min()), mu_p10=float(np.percentile(mus, 10)),
                beta_min=float(np.array([r['beta'] for r in rows]).min()),
                beta_max=float(np.array([r['beta'] for r in rows]).max()),
                tau_psi=float(max(abs(s['tau_psi']) for s in taus)),
                tau_h=float(max(abs(s['tau_h']) for s in taus)),
                mu_c_min=float(min(s['mu_c'] for s in taus)),
                Fc=float(max(s['Fc'] for s in taus)),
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


BOUNDS = [(50, 70), (45, 65), (55, 80), (-95, -55), (20, 70), (146, 164), (10, 16),
          (18, 27), (27, 36), (168, 192), (191, 197)]
NAMES = ['Lt', 'Ls', 'Ltoe', 'th0', 'beta0', 'alpha_KS', 'rKS', 'rq', 'rc', 'alpha_Q', 'psi_C']


def make_obj(strict_q):
    def obj(x):
        x = np.clip(x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
        leg = LM.Leg(*x)
        pen, _ = pen_leg(leg, strict_q=strict_q)
        if pen > 0:
            return 1000.0 + pen * 20.0
        m = metrics(leg)
        if m is None:
            return 900.0
        return -score_from(m)
    return obj


def solve(strict_q, seed):
    obj = make_obj(strict_q)
    res = differential_evolution(obj, BOUNDS, maxiter=140, popsize=16, tol=0.003,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=seed,
                                 polish=False, disp=False)
    x0 = np.clip(res.x, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    r2 = minimize(obj, x0, method='Nelder-Mead', options=dict(maxiter=3000, xatol=1e-3, fatol=1e-4))
    xb = np.clip(r2.x if r2.fun < res.fun else x0, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS])
    leg = LM.Leg(*xb)
    pen, info = pen_leg(leg, strict_q=strict_q)
    m = metrics(leg)
    mq0, mc0 = angles(leg, leg.solve(0, 0))
    d = dict(params=dict(zip(NAMES, [float(v) for v in xb])), penalty=pen,
             mu0=mq0, muC0=mc0, Lcq=leg.Lcq,
             Q0=leg.Q0.tolist(), C0=leg.C0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
             K0=leg.K0.tolist(), A0=leg.A0.tolist(), TOE0=leg.TOE0.tolist(),
             pins={k: [round(v[0], 2), round(v[1], 2)] for k, v in info.items()},
             metrics=m, score=score_from(m) if m else None)
    return d


if __name__ == '__main__':
    bleg = LM.from_orig()
    bm = metrics(bleg, mu_min=20.0)
    print('BASELINE:', json.dumps({k: round(v, 1) for k, v in bm.items() if isinstance(v, float)}))
    print('  design mu_Q=%.1f mu_C=%.1f Lcq=%.2f' % (*angles(bleg, bleg.solve(0, 0)), bleg.Lcq))
    for tag, strict, seed in (('strict', True, 3), ('relaxed', False, 5)):
        t0 = time.time()
        d = solve(strict, seed)
        print('\n=== %s (%.1fs) penalty %.2f score %.3f ===' % (tag, time.time() - t0, d['penalty'], d['score'] or -9))
        for k, v in d['params'].items():
            print('   %-9s %.3f' % (k, v))
        print('   pins', d['pins'], 'mu0 %.1f muC0 %.1f Lcq %.2f' % (d['mu0'], d['muC0'], d['Lcq']))
        print('   metrics', json.dumps({k: round(v, 1) for k, v in d['metrics'].items() if isinstance(v, float)}))
        json.dump(d, open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_%s.json' % tag, 'w'), ensure_ascii=False, indent=1)
