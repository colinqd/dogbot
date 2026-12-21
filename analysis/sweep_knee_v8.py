"""Coarse global sweep of knee four-bar geometry; cache the best candidates."""
import json, math, time
import numpy as np
import opt_leg_v8 as O
import leg_opt_v8 as B

DEG = math.pi / 180
BASE = O.baseline()
print('baseline delta %.2f gamma %.2f' % (BASE.delta / DEG, BASE.gamma / DEG))


def make(rq, rc, lcq, delta_deg, gamma_deg):
    # gamma is absolute coupler-vector angle at design pose
    return O.Candidate(lt=60, ls=55, rc=rc, rq=rq, lcq=lcq,
                       delta=delta_deg, gamma=gamma_deg)


def quick(m):
    st = m.solve(0, 0)
    if st is None or st['mu'] < 40:
        return None
    # sample hip/crank grid, moderate resolution
    hs = np.arange(-30, 31, 10)
    cs = np.arange(-50, 51, 10)
    rows = []
    for h in hs:
        for c in cs:
            s = m.toe(float(h), float(c))
            if s is not None and s['mu'] >= 35:
                rows.append(s)
    if len(rows) < 30:
        return None
    mus = np.array([r['mu'] for r in rows])
    betas = np.array([math.degrees(r['beta']) for r in rows])
    pts = np.array([r['toe'] for r in rows])
    # static at 3 design-ish poses
    taus = []
    for h, c in ((0, 0), (-15, 15), (15, -15), (0, 30), (0, -30)):
        s = m.static(h, c)
        if s:
            taus.append(s)
    if not taus:
        return None
    tauc = max(abs(s['tau_c']) for s in taus)
    tauh = max(abs(s['tau_h']) for s in taus)
    sv = min(s['sv_min'] for s in taus)
    return dict(n=len(rows), mu_min=float(mus.min()), mu_p05=float(np.percentile(mus, 5)),
                beta_span=float(np.ptp(np.percentile(betas, [5, 95]))),
                x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                tauc=tauc, tauh=tauh, svmin=sv,
                rc=m.rc_actual, rq=m.rq, lcq=m.lcq,
                delta=m.delta / DEG, gamma=m.gamma / DEG,
                qx=m.q[0], qy=m.q[1], cx=m.c[0], cy=m.c[1])


results = []
t0 = time.time()
for rq in (22, 25, 28, 31, 34):
    for rc in (24, 28, 32, 36):
        for lcq in (52, 58, 64, 70):
            for delta in (-190, -175, -160, -145, -130):
                for gamma in (90, 100, 110, 120, 130, 140):
                    m = make(rq, rc, lcq, delta, gamma)
                    if not (-58 <= m.c[0] <= -12 and -22 <= m.c[1] <= 12):
                        continue
                    r = quick(m)
                    if r is None:
                        continue
                    if r['mu_p05'] < 40 or r['tauc'] > 1100:
                        continue
                    results.append(r)
print('evaluated in %.1fs, viable %d' % (time.time() - t0, len(results)))
with open(r'D:\MyProg\DOGBOT\analysis\knee_sweep_coarse.json', 'w', encoding='utf-8') as f:
    json.dump(results, f, ensure_ascii=False, indent=1)

# rank: torque and workspace, penalize poor transmission
for r in results:
    r['score'] = (r['tauc'] / 700) * 1.5 + (60 / max(r['beta_span'], 1)) \
                 + (45 / max(r['mu_p05'], 1)) + (30 / max(r['svmin'], 1))
results.sort(key=lambda x: x['score'])
for r in results[:15]:
    print('score %.2f rq%.0f rc%.0f L%.0f d%.0f g%.0f | mu05 %.0f betaSpan %.0f '
          'tauC %.0f tauH %.0f sv %.0f C(%.1f,%.1f) Q(%.1f,%.1f)'
          % (r['score'], r['rq'], r['rc'], r['lcq'], r['delta'], r['gamma'],
             r['mu_p05'], r['beta_span'], r['tauc'], r['tauh'], r['svmin'],
             r['cx'], r['cy'], r['qx'], r['qy']))
