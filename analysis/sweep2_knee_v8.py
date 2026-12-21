"""Constrained coarse optimisation of knee geometry using actual crank closure."""
import json, math, time, warnings
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

D0 = math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0))


def evaluate(m):
    hs = (-10, 0, 10)
    cs = np.arange(-60, 61, 5)
    rows = []
    spans = []
    for h in hs:
        prev = None
        valid_c = []
        for c in cs:
            st = m.solve(h, float(c), prev['q'] if prev is not None and abs(c - prev['cdeg']) <= 5 else None)
            if st is None:
                # retry from nominal for disconnected grid point
                st = m.solve(h, float(c))
            if st is None:
                continue
            prev = st
            valid_c.append(c)
            rows.append(st)
        if valid_c:
            spans.append(max(valid_c) - min(valid_c))
    if len(rows) < 45:
        return None
    muq = np.array([r['mu_q'] for r in rows])
    muc = np.array([r['mu_c'] for r in rows])
    beta = np.array([math.degrees(r['beta']) for r in rows])
    # static at feasible design-ish poses
    stats = []
    for h, c in ((0, 0), (0, 20), (0, -20), (-10, 0), (10, 0), (-10, 20), (10, -20)):
        s = m.static(h, c)
        if s:
            stats.append(s)
    if not stats:
        return None
    tauc = max(abs(s['tau_c']) for s in stats)
    tauh = max(abs(s['tau_h']) for s in stats)
    sv = min(s['sv_min'] for s in stats)
    return dict(n=len(rows), span=float(np.median(spans)),
                muq05=float(np.percentile(muq, 5)), mucmin=float(muc.min()),
                beta_span=float(np.ptp(np.percentile(beta, [5, 95]))),
                tauc=float(tauc), tauh=float(tauh), svmin=float(sv),
                rq=m.rq, rc=m.rc, lcq=m.lcq, delta=m.delta / math.pi * 180,
                qx=float(m.q0[0]), qy=float(m.q0[1]),
                cx=float(m.c0[0]), cy=float(m.c0[1]), psi=m.psi0 * 180 / math.pi)


results = []
t0 = time.time()
for rq in (24, 27, 30, 33, 36):
    for rc in (22, 26, 30, 34, 38):
        for lcq in (54, 60, 66, 72):
            for doff in (-20, -10, 0, 10, 20):
                try:
                    m = K.Knee(rq=rq, delta=D0 + doff, rc=rc, lcq=lcq)
                except Exception:
                    continue
                # Q must remain in the proximal shin extension; C in cam zone
                if not (-42 <= m.q0[0] <= -8 and -92 <= m.q0[1] <= -55):
                    continue
                if not (-58 <= m.c0[0] <= -12 and -22 <= m.c0[1] <= 12):
                    continue
                r = evaluate(m)
                if r is None:
                    continue
                if r['muq05'] < 40 or r['mucmin'] < 22 or r['tauc'] > 1000:
                    continue
                results.append(r)
print('time %.1fs viable %d' % (time.time() - t0, len(results)))
json.dump(results, open(r'D:\MyProg\DOGBOT\analysis\knee_sweep_v8.json', 'w'), ensure_ascii=False)

# Pareto-ish score: servo torque primary, then workspace/transmission
for r in results:
    r['score'] = (r['tauc'] / 650) * 2.0 + 50 / max(r['span'], 1) \
                 + 45 / max(r['muq05'], 1) + 25 / max(r['svmin'], 1)
results.sort(key=lambda x: x['score'])
for r in results[:20]:
    print('S%.2f rq%.0f rc%.0f L%.0f d%.1f | span%.0f muQ%.0f muC%.0f tauC%.0f tauH%.0f sv%.0f '
          'Q(%.1f,%.1f) C(%.1f,%.1f)'
          % (r['score'], r['rq'], r['rc'], r['lcq'], r['delta'], r['span'], r['muq05'],
             r['mucmin'], r['tauc'], r['tauh'], r['svmin'], r['qx'], r['qy'], r['cx'], r['cy']))
