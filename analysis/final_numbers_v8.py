import math, warnings
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')
D0 = math.degrees(B.wrap(B.ang(B.Q0-B.K0)-B.THIGH0-B.SHIN_REL0))

for name, kw in (('基线', dict(rq=B.R_Q, rc=B.R_C, lcq=B.L_CQ, delta=D0)),
                 ('均衡', dict(rq=36, rc=28, lcq=76, delta=-156.4)),
                 ('大力矩', dict(rq=40, rc=29, lcq=82, delta=-156.4))):
    m = K.Knee(**kw)
    print('\n', name)
    for h in (-10, 0, 10, 20):
        prev = m.solve(h, -80)
        # find any valid seed by scanning
        if prev is None:
            for c in range(-80, 81, 2):
                prev = m.solve(h, c)
                if prev:
                    start = c
                    break
        if prev is None:
            print(' hip', h, 'none'); continue
        bu = 0.0; vals = []; ratios = []; muq = []; muc = []; cmin = cmax = start
        lastc = start
        for c in np.arange(start + 1, 81, 1):
            st = m.solve(h, float(c), prev['q'])
            if st is None:
                break
            d = B.wrap(st['beta'] - prev['beta'])
            if abs(d) > math.radians(10):
                break
            bu += d
            vals.append(math.degrees(bu))
            ratios.append(math.degrees(d) / (c - lastc))
            muq.append(st['mu_q']); muc.append(st['mu_c'])
            prev = st; lastc = c; cmax = c
        prev = m.solve(h, start)
        bu = 0.0; lastc = start
        for c in np.arange(start - 1, -81, -1):
            st = m.solve(h, float(c), prev['q'])
            if st is None:
                break
            d = B.wrap(st['beta'] - prev['beta'])
            if abs(d) > math.radians(10):
                break
            bu += d
            vals.append(math.degrees(bu))
            ratios.append(math.degrees(d) / (c - lastc))
            muq.append(st['mu_q']); muc.append(st['mu_c'])
            prev = st; lastc = c; cmin = c
        print(' hip %3d crank %4d..%3d span%3d kneeDelta %6.1f..%6.1f (range %.1f) '
              'ratio med %.2f max %.2f muQmin %.0f muCmin %.0f'
              % (h, cmin, cmax, cmax-cmin, min(vals), max(vals), max(vals)-min(vals),
                 np.median(np.abs(ratios)), max(np.abs(ratios)), min(muq), min(muc)))
    for c in (0, 20, 40):
        s = m.static(0, c)
        if s:
            print('  10N c%+d: tauC %.0f Nmm (%.1f kgcm), tauH %.0f, svmin %.1f'
                  % (c, s['tau_c'], abs(s['tau_c'])/98.07, s['tau_h'], s['sv_min']))

# ankle parallelogram geometry
print('\nANKLE: current KS=%.2f AF=%.2f sigma=%.2f phi=%.2f SF=%.2f KA=%.2f'
      % (B.R_S6, B.R_F, math.degrees(B.SIGMA_S), math.degrees(B.PHI_F), B.L_SF, B.R_S))
print('parallelogram: AF -> %.2f, phi -> %.2f deg, SF -> %.2f; residual gamma=0'
      % (B.R_S6, math.degrees(B.SIGMA_S), B.R_S))
for lt, ls in ((60,55),(55,60),(52.5,62.5)):
    k = B.H0 + lt*B.u(B.THIGH0)
    a = k + ls*B.u(B.SHIN0)
    print('Lt%.1f Ls%.1f -> K(%.2f,%.2f) A(%.2f,%.2f)' % (lt,ls,k[0],k[1],a[0],a[1]))
