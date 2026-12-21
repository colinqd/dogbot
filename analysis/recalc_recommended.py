import math, warnings
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

for name, kw in (
    ('推荐34/28/72', dict(rq=34, rc=28, lcq=72, delta=-158.4)),
    ('备选35/27/74', dict(rq=35, rc=27, lcq=74, delta=-158.4)),
):
    m = K.Knee(**kw)
    print(name, 'Q(%.2f,%.2f) C(%.2f,%.2f) psi0 %.2f'
          % (m.q0[0], m.q0[1], m.c0[0], m.c0[1], math.degrees(m.psi0)))
    for c in (0, 20, 40):
        s = m.static(0, c)
        if s:
            print('  c%+d tauC %.0f Nmm = %.2f kgcm, tauH %.0f, svmin %.1f'
                  % (c, s['tau_c'], abs(s['tau_c'])/98.07, s['tau_h'], s['sv_min']))
    for h in (-10, 0, 10, 20):
        seed = None; start = None
        for c in range(-80, 81, 2):
            seed = m.solve(h, c)
            if seed:
                start = c; break
        if seed is None:
            print('  h', h, 'no seed'); continue
        prev = seed; total = 0; vals = [0]; cmin = cmax = start; ratios = []
        last = start
        for c in np.arange(start+1, 81, 1):
            st = m.solve(h, float(c), prev['q'])
            if st is None: break
            d = B.wrap(st['beta']-prev['beta'])
            if abs(d) > math.radians(10): break
            total += d; vals.append(math.degrees(total)); ratios.append(math.degrees(d)/(c-last))
            prev=st; last=c; cmax=c
        prev = seed; total = 0; last = start
        for c in np.arange(start-1, -81, -1):
            st = m.solve(h, float(c), prev['q'])
            if st is None: break
            d = B.wrap(st['beta']-prev['beta'])
            if abs(d) > math.radians(10): break
            total += d; vals.append(math.degrees(total)); ratios.append(math.degrees(d)/(c-last))
            prev=st; last=c; cmin=c
        print('  h%+3d crank %4d..%3d span%3d kneeDelta %.1f..%.1f range %.1f ratio %.2f'
              % (h, cmin, cmax, cmax-cmin, min(vals), max(vals), max(vals)-min(vals),
                 np.median(np.abs(ratios))))
