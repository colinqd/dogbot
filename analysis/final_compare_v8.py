"""Final comparison of practical knee candidates and 2-link length scan."""
import math, warnings, json
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

D0 = math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0))
CANDS = {
    'V7基线': dict(rq=B.R_Q, rc=B.R_C, lcq=B.L_CQ, delta=D0),
    'A保守': dict(rq=32.0, rc=28.0, lcq=68.0, delta=-161.4),
    'B均衡': dict(rq=36.0, rc=28.0, lcq=76.0, delta=-156.4),
    'C大力矩': dict(rq=40.0, rc=29.0, lcq=82.0, delta=-156.4),
}

common = [(-20, c) for c in range(-20, 41, 10)] + \
         [(0, c) for c in range(-30, 51, 10)] + \
         [(20, c) for c in range(-30, 41, 10)]

for name, kw in CANDS.items():
    m = K.Knee(**kw)
    stats = []
    for h, c in common:
        s = m.static(h, c)
        if s:
            stats.append(s)
    tau_c = [abs(s['tau_c']) for s in stats]
    tau_h = [abs(s['tau_h']) for s in stats]
    sv = [s['sv_min'] for s in stats]
    print('\n%s: Q(%.1f,%.1f) C(%.1f,%.1f) rc=%.1f L=%.1f delta=%.1f'
          % (name, m.q0[0], m.q0[1], m.c0[0], m.c0[1], m.rc, m.lcq, kw['delta']))
    print('  common poses %d/%d, tauC median %.0f max %.0f, tauH max %.0f, svmin %.1f'
          % (len(stats), len(common), float(np.median(tau_c)), max(tau_c), max(tau_h), min(sv)))
    for h in (-20, -10, 0, 10, 20):
        u = m.usable(h, cmax=80, step=1, mu_c_floor=25)
        if u:
            rows = u['rows']
            betas = [math.degrees(r['beta']) for r in rows]
            print('  hip %3d: crank %6.0f..%6.0f (span %.0f), shin rel %6.1f..%6.1f'
                  % (h, u['cmin'], u['cmax'], u['cmax']-u['cmin'], min(betas), max(betas)))
        else:
            print('  hip %3d: no seed' % h)

# 2R main-link length scan; foot is treated rigid to thigh (parallelogram ankle)
print('\n=== Lt/Ls scan (same hip/knee relative angles, 10N vertical) ===')
rows = []
for lt in np.arange(50, 70.1, 2.5):
    for ls in np.arange(45, 65.1, 2.5):
        reaches = []
        jsv = []
        hips_t = []
        knees_t = []
        for thd in range(-50, 21, 10):
            th = math.radians(thd)
            for bd in range(0, 101, 10):
                b = math.radians(bd)
                k = B.H0 + lt * B.u(B.THIGH0 + th)
                a = k + ls * B.u(B.THIGH0 + th + B.SHIN_REL0 + b)
                toe = a + B.R_TOE * B.u(B.THIGH0 + B.TOE_REL)
                reaches.append(np.linalg.norm(toe - B.H0))
                # serial 2R Jacobian hip/knee, toe fixed to thigh orientation
                # toe = H+lt u(th)+ls u(th+s0+b)+rtoe u(th+t0)
                jh = lt * np.array([-math.sin(th), math.cos(th)]) \
                     + ls * np.array([-math.sin(th+B.SHIN_REL0+b), math.cos(th+B.SHIN_REL0+b)]) \
                     + B.R_TOE * np.array([-math.sin(th+B.TOE_REL), math.cos(th+B.TOE_REL)])
                jk = ls * np.array([-math.sin(th+B.SHIN_REL0+b), math.cos(th+B.SHIN_REL0+b)])
                J = np.column_stack([jh, jk])
                sv = np.linalg.svd(J, compute_uv=False)
                if sv[1] > 15:
                    tau = J.T @ np.array([0.0, -10.0])
                    hips_t.append(abs(tau[0])); knees_t.append(abs(tau[1]))
                    jsv.append(sv[1])
        if not jsv:
            continue
        rows.append((lt, ls, np.ptp(reaches), np.median(reaches), max(hips_t),
                     max(knees_t), np.median(jsv)))
for r in rows:
    if abs(r[0]-60) < .1 or (r[0] in (55,60,65) and r[1] in (50,55,60)):
        print('Lt%.1f Ls%.1f reachSpan%.0f medReach%.0f tauHmax%.0f tauKmax%.0f svMed%.0f' % r)
