"""Baseline metrics for the ORIGINAL leg + sweep of main lengths."""
from __future__ import annotations
import math, json
import numpy as np
from scipy.spatial import ConvexHull
import leg_model_v9 as LM


def evaluate(leg, hmax=35, pmax=50, step=5, mu_min=38, beta_lim=(-10, 115), stance_tol=15):
    hs = np.arange(-hmax, hmax + 0.01, step)
    ps = np.arange(-pmax, pmax + 0.01, step)
    rows = []
    for h in hs:
        for p in ps:
            st = leg.solve(float(h), float(p))
            if st is None:
                continue
            if st['mu'] < mu_min:
                continue
            if not (beta_lim[0] <= st['beta'] <= beta_lim[1]):
                continue
            st['h'] = float(h); st['psi'] = float(p)
            rows.append(st)
    if len(rows) < 30:
        return None
    pts = np.array([r['TOE'] for r in rows])
    area = float(ConvexHull(pts).volume)
    y0 = leg.TOE0[1]
    band = [r for r in rows if abs(r['TOE'][1] - y0) <= stance_tol]
    taus = []
    for r in band[::2]:
        s = leg.static(r['h'], r['psi'])
        if s:
            taus.append(s)
    mus = np.array([r['mu'] for r in rows])
    betas = np.array([r['beta'] for r in rows])
    out = dict(n=len(rows), area=area,
               x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
               y_min=float(pts[:, 1].min()), y_max=float(pts[:, 1].max()),
               stride=float(np.ptp(np.array([r['TOE'][0] for r in band]))) if band else 0.0,
               mu_min=float(mus.min()), mu_p10=float(np.percentile(mus, 10)),
               beta_min=float(betas.min()), beta_max=float(betas.max()),
               tau_psi=float(max(abs(s['tau_psi']) for s in taus)) if taus else float('nan'),
               tau_h=float(max(abs(s['tau_h']) for s in taus)) if taus else float('nan'),
               sv_min=float(min(s['sv_min'] for s in taus)) if taus else float('nan'),
               n_stance=len(taus))
    return out


if __name__ == '__main__':
    leg = LM.from_orig()
    print('design K0', np.round(leg.K0, 2), 'A0', np.round(leg.A0, 2),
          'TOE0', np.round(leg.TOE0, 2), 'Lcq %.2f' % leg.Lcq)
    print('orig baseline:', json.dumps(evaluate(leg), indent=1))

    # ankle: exact parallelogram with KS=AF=12 at 156.68 deg
    leg2 = LM.from_orig(rKS=12.0)
    print('\nparallelogram KS=AF=12: S0', np.round(leg2.S0, 2), 'F0', np.round(leg2.F0, 2))
    print('metrics:', json.dumps(evaluate(leg2), indent=1))
