"""Refined knee optimisation with geometric packaging constraints."""
import json, math, time, warnings
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

D0 = math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0))
S = B.S0.copy()


def evaluate(m):
    per_hip = []
    all_rows = []
    for h in (-30, -20, -10, 0, 10, 20, 30):
        prev = None; cs_ok = []
        for c in np.arange(-70, 71, 5):
            st = m.solve(h, float(c), prev['q'] if prev is not None and abs(c-prev['cdeg']) <= 5 else None)
            if st is None:
                st = m.solve(h, float(c))
            if st is None:
                continue
            prev = st; cs_ok.append(c); all_rows.append(st)
        if cs_ok:
            per_hip.append((h, min(cs_ok), max(cs_ok), len(cs_ok)))
    if len(per_hip) < 5 or any(p[3] < 8 for p in per_hip):
        return None
    span_min = min(p[2]-p[1] for p in per_hip)
    span_med = float(np.median([p[2]-p[1] for p in per_hip]))
    muq = np.array([r['mu_q'] for r in all_rows])
    muc = np.array([r['mu_c'] for r in all_rows])
    stats = []
    for h, c in ((-20,0),(-10,0),(0,0),(10,0),(20,0),(-20,20),(0,20),(20,-20),(-10,-20),(10,20)):
        s = m.static(h,c)
        if s:
            stats.append(s)
    if len(stats) < 6:
        return None
    tauc = max(abs(s['tau_c']) for s in stats)
    tauh = max(abs(s['tau_h']) for s in stats)
    sv = min(s['sv_min'] for s in stats)
    qs_dist = float(np.linalg.norm(m.q0 - S))
    return dict(span_min=span_min, span=span_med, muq05=float(np.percentile(muq,5)),
                mucmin=float(muc.min()), tauc=float(tauc), tauh=float(tauh), svmin=float(sv),
                qs=qs_dist, rq=m.rq, rc=m.rc, lcq=m.lcq, delta=m.delta*180/math.pi,
                qx=float(m.q0[0]), qy=float(m.q0[1]), cx=float(m.c0[0]), cy=float(m.c0[1]),
                hips=[[int(h), float(cmin), float(cmax), int(n)] for h,cmin,cmax,n in per_hip])


res = []
t0=time.time()
rng = np.random.default_rng(20261205)
# structured + random around promising region
cands = []
for rq in np.arange(28, 42.1, 2):
    for rc in np.arange(14, 32.1, 3):
        for lcq in np.arange(66, 92.1, 4):
            for doff in (-20,-10,0,10):
                cands.append((rq,rc,lcq,D0+doff))
for _ in range(2500):
    cands.append((rng.uniform(28,42), rng.uniform(13,32), rng.uniform(64,96), rng.uniform(D0-25,D0+15)))

for rq,rc,lcq,delta in cands:
    try:
        m=K.Knee(rq=rq,delta=delta,rc=rc,lcq=lcq)
    except Exception:
        continue
    if np.linalg.norm(m.q0-S) < 12:
        continue
    if not (-48 <= m.q0[0] <= -15 and -92 <= m.q0[1] <= -55):
        continue
    if not (-58 <= m.c0[0] <= -12 and -24 <= m.c0[1] <= 12):
        continue
    r=evaluate(m)
    if r is None:
        continue
    if r['muq05'] < 40 or r['mucmin'] < 22 or r['span_min'] < 45:
        continue
    res.append(r)
print('time %.1fs viable %d'%(time.time()-t0,len(res)))
json.dump(res,open(r'D:\MyProg\DOGBOT\analysis\knee_refined_v8.json','w'),ensure_ascii=False,default=float)

for r in res:
    r['score'] = (r['tauc']/500)*2.2 + (r['tauh']/400)*0.6 \
                 + 55/max(r['span'],1) + 45/max(r['muq05'],1) + 25/max(r['svmin'],1)
res.sort(key=lambda x:x['score'])
for r in res[:20]:
    print('S%.2f rq%.1f rc%.1f L%.1f d%.1f | spanMin%.0f med%.0f muQ%.0f muC%.0f '
          'tauC%.0f tauH%.0f sv%.0f QS%.1f Q(%.1f,%.1f) C(%.1f,%.1f)'
          %(r['score'],r['rq'],r['rc'],r['lcq'],r['delta'],r['span_min'],r['span'],
            r['muq05'],r['mucmin'],r['tauc'],r['tauh'],r['svmin'],r['qs'],
            r['qx'],r['qy'],r['cx'],r['cy']))
