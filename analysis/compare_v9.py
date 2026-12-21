"""Final comparison table: original vs optimised (same grid/filters)."""
from __future__ import annotations
import json, math
import numpy as np
import leg_model_v9 as LM
import opt_final_v9 as F
import final_design_v9 as FD


def metrics(leg, mu_min=38.0, beta_lim=(12.0, 115.0), hstep=3.0, pstep=5.0):
    hs = np.arange(-40.0, 40.01, hstep)
    ps = np.arange(-70.0, 70.01, pstep)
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
    pts = np.array([r['TOE'] for r in rows])
    area = float(__import__('scipy.spatial', fromlist=['ConvexHull']).ConvexHull(pts).volume)
    y0 = leg.TOE0[1]
    band = [r for r in rows if abs(r['TOE'][1] - y0) <= 15.0]
    stride = float(np.ptp([r['TOE'][0] for r in band])) if len(band) > 2 else 0.0
    mus = np.array([r['mu'] for r in rows])
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            mq, mc = F.angles(leg, r)
            s['mu_c'] = mc
            s['Fc'] = abs(s['tau_psi']) / (leg.rc * math.sin(math.radians(max(mc, 1.0))))
            taus.append(s)
    d0 = leg.static(0, 0)
    mq0, mc0 = F.angles(leg, leg.solve(0, 0))
    return dict(n=len(rows), area=area, stride=stride,
                x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                mu_min=float(mus.min()), mu0=mq0, muC0=mc0,
                tau_psi=float(max(abs(s['tau_psi']) for s in taus)),
                tau_h=float(max(abs(s['tau_h']) for s in taus)),
                tau_psi0=abs(d0['tau_psi']), tau_h0=abs(d0['tau_h']),
                mu_c_min=float(min(s['mu_c'] for s in taus)),
                Fc=float(max(s['Fc'] for s in taus)),
                Fc0=abs(d0['tau_psi']) / (leg.rc * math.sin(math.radians(max(mc0, 1.0)))),
                sv_min=float(min(s['sv_min'] for s in taus)),
                beta_min=float(min(r['beta'] for r in rows)),
                beta_max=float(max(r['beta'] for r in rows)),
                y_min=float(pts[:, 1].min()), y_max=float(pts[:, 1].max()))


if __name__ == '__main__':
    d = json.load(open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_final2.json', encoding='utf-8'))
    opt = LM.Leg(*[d['params'][k] for k in F.NAMES])
    base = LM.from_orig()
    for tag, leg in (('ORIGINAL', base), ('OPTIMISED', opt)):
        m = metrics(leg)
        print('\n====', tag, '====')
        print(' design: Lt=%.2f Ls=%.2f Ltoe=%.2f' % (leg.Lt, leg.Ls, leg.Ltoe))
        print(' pose: thigh=%.2f knee_bend=%.2f foot_rel_thigh=%.2f' % (leg.th0, leg.beta0, leg.alpha_KS - 180))
        print(' 4bar: rq=%.2f rc=%.2f Lcq=%.2f alpha_Q=%.2f psi_C=%.2f' % (leg.rq, leg.rc, leg.Lcq, leg.alpha_Q, leg.psi_C))
        print(' ankle: rKS=rAF=%.2f alpha_KS=%.2f' % (leg.rKS, leg.alpha_KS))
        print(' pins: K(%.2f,%.2f) A(%.2f,%.2f) Q(%.2f,%.2f) C(%.2f,%.2f) S(%.2f,%.2f) F(%.2f,%.2f) TOE(%.2f,%.2f)'
              % (*leg.K0, *leg.A0, *leg.Q0, *leg.C0, *leg.S0, *leg.F0, *leg.TOE0))
        print(' ' + json.dumps({k: round(v, 1) for k, v in m.items() if isinstance(v, float)}))
