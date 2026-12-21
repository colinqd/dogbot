"""Global optimisation of the ORIGINAL leg architecture (lengths + all link angles)."""
from __future__ import annotations
import json, math, time, warnings
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import differential_evolution
import leg_model_v9 as LM

warnings.filterwarnings('ignore')

# ---- original outlines for pin-material constraints ----
CAD = r'D:\MyProg\DOGBOT\cad'
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
POLY = {}
HOLES = {}
for s in spec:
    POLY.setdefault(s['name'], []).append(np.array(s['outline'], float))
    HOLES.setdefault(s['name'], []).extend(s['holes'])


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


def margin(pt, name, skip=None):
    poly = POLY[name][0]
    if not inside(pt, poly):
        return -1.0
    m = dist_poly(pt, poly)
    for h in HOLES[name]:
        hc = np.array([h['x'], h['y']])
        if skip is not None and np.linalg.norm(hc - np.array(skip)) < 0.6:
            continue
        m = min(m, float(np.linalg.norm(pt - hc)) - h['r'])
    return m


# variable bounds
BOUNDS = [
    (50.0, 70.0),     # Lt
    (45.0, 65.0),     # Ls
    (55.0, 80.0),     # Ltoe
    (-95.0, -55.0),   # th0
    (20.0, 70.0),     # beta0
    (146.0, 164.0),   # alpha_KS
    (10.0, 16.0),     # rKS
    (20.0, 36.0),     # rq   (Q may need a small ear extension on the shin)
    (27.0, 36.0),     # rc
    (168.0, 192.0),   # alpha_Q
    (191.0, 197.0),   # psi_C
]
NAMES = ['Lt', 'Ls', 'Ltoe', 'th0', 'beta0', 'alpha_KS', 'rKS', 'rq', 'rc', 'alpha_Q', 'psi_C']

H = LM.H
BASE = LM.from_orig()

HMAX, PMAX = 40.0, 70.0


def build(x):
    return LM.Leg(*x)


def q_material(leg):
    """Returns (margin_inside, dist_outside). Q may sit on a small ear extension."""
    poly = POLY['小腿骨'][0]
    if inside(leg.Q0, poly):
        return margin(leg.Q0, '小腿骨'), 0.0
    return -1.0, dist_poly(leg.Q0, poly)


def quick_feasible(leg):
    """design-pose feasibility & packaging constraints; returns penalty (0 = ok)."""
    pen = 0.0
    # pin material margins
    mQ, dQout = q_material(leg)
    mC = margin(leg.C0, '凸轮')
    mS = margin(leg.S0, '大腿骨')
    mF = margin(leg.F0, '脚')
    if mQ >= 0:
        if mQ < 3.8:
            pen += (3.8 - mQ) * 20.0
    else:
        # allow ear extension up to 8 mm outside the original outline
        if dQout > 8.0:
            pen += (dQout - 8.0) * 20.0
        else:
            pen += dQout * 0.3      # mild preference to stay on original material
    for m, need in ((mC, 3.0), (mS, 3.5), (mF, 3.5)):
        if m < need:
            pen += (need - m) * 20.0
    # standing height & toe forward
    height = H[1] - leg.TOE0[1]
    if not (150 <= height <= 172):
        pen += (abs(height - 161) - 11) * 5.0
    if not (10 <= leg.TOE0[0] <= 45):
        pen += (abs(leg.TOE0[0] - 28) - 18) * 2.0
    # coupler & design transmission
    if not (45 <= leg.Lcq <= 85):
        pen += 10.0
    st0 = leg.solve(0, 0)
    if st0 is None or st0['mu'] < 45:
        pen += 50.0
    return pen


def evaluate(x, detail=False):
    leg = build(x)
    pen = quick_feasible(leg)
    if pen > 0:
        return pen * 10.0 + 1000.0
    hs = np.arange(-HMAX, HMAX + 0.01, 5.0)
    ps = np.arange(-PMAX, PMAX + 0.01, 10.0)
    rows = []
    for h in hs:
        for p in ps:
            st = leg.solve(float(h), float(p))
            if st is None:
                continue
            if st['mu'] < 38.0:
                continue
            if not (-10.0 <= st['beta'] <= 115.0):
                continue
            st['h'] = float(h); st['psi'] = float(p)
            rows.append(st)
    if len(rows) < 40:
        return 900.0
    pts = np.array([r['TOE'] for r in rows])
    try:
        area = float(ConvexHull(pts).volume)
    except Exception:
        return 900.0
    y0 = leg.TOE0[1]
    band = [r for r in rows if abs(r['TOE'][1] - y0) <= 15.0]
    stride = float(np.ptp([r['TOE'][0] for r in band])) if len(band) > 2 else 0.0
    mus = np.array([r['mu'] for r in rows])
    mu_min = float(mus.min())
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            taus.append(s)
    if not taus:
        return 900.0
    tau_p = max(abs(s['tau_psi']) for s in taus)
    tau_h = max(abs(s['tau_h']) for s in taus)
    sv = min(s['sv_min'] for s in taus)
    # ---- objective (maximise) ----
    # workspace area (ref 9000), stride (ref 90), transmission (ref 55), torque (ref 800), dexterity (ref 100)
    score = (0.30 * min(area, 16000) / 9000.0
             + 0.25 * min(stride, 140) / 90.0
             + 0.15 * min(mu_min, 55) / 55.0
             - 0.20 * max(tau_p, tau_h) / 800.0
             + 0.10 * min(sv, 120) / 100.0)
    if detail:
        return dict(score=score, area=area, stride=stride, mu_min=mu_min,
                    tau_psi=tau_p, tau_h=tau_h, sv_min=sv,
                    height=H[1] - leg.TOE0[1], n=len(rows), band=len(band),
                    mQ=margin(leg.Q0, '小腿骨'), q_out=dist_poly(leg.Q0, POLY['小腿骨'][0]),
                    mC=margin(leg.C0, '凸轮'),
                    mS=margin(leg.S0, '大腿骨'), mF=margin(leg.F0, '脚'),
                    mu0=leg.solve(0, 0)['mu'],
                    Lcq=leg.Lcq, K0=leg.K0.tolist(), A0=leg.A0.tolist(),
                    TOE0=leg.TOE0.tolist(), S0=leg.S0.tolist(), F0=leg.F0.tolist(),
                    Q0=leg.Q0.tolist(), C0=leg.C0.tolist())
    return -score


def main():
    t0 = time.time()
    b = evaluate([LM.ORIG[k] for k in NAMES], detail=True)
    if isinstance(b, dict):
        print('baseline detail: score %.3f' % b['score'],
              {k: round(b[k], 1) for k in ('area', 'stride', 'mu_min', 'tau_psi', 'tau_h', 'sv_min')})
    else:
        print('baseline rejected by constraints (penalty %.1f)' % b)
    res = differential_evolution(evaluate, BOUNDS, maxiter=55, popsize=11, tol=0.01,
                                 mutation=(0.5, 1.0), recombination=0.7, seed=20261221,
                                 polish=False, workers=1, disp=True)
    print('DE done in %.1fs  score=%.3f' % (time.time() - t0, -res.fun))
    best = dict(zip(NAMES, res.x.tolist()))
    print('best params:', json.dumps(best, indent=1))
    d = evaluate(res.x, detail=True)
    print('best detail:', json.dumps(d, indent=1))
    json.dump(dict(params=best, detail=d), open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_best.json', 'w'), ensure_ascii=False, indent=1)
    return res.x


if __name__ == '__main__':
    main()
