"""Numerical length/angle optimisation for the DOGBOT 2-D planar leg.

Outputs metrics only; no SolidWorks documents are created.
"""
from __future__ import annotations
import json, math, time
import numpy as np
from scipy.spatial import ConvexHull
import leg_opt_v8 as B

DEG = math.pi / 180


class Candidate:
    def __init__(self, lt=60.0, ls=55.0, rc=33.836, rq=28.206, lcq=63.569,
                 delta=-166.39, gamma=111.45, branch_sign=None):
        self.lt = lt; self.ls = ls; self.rc = rc; self.rq = rq; self.lcq = lcq
        self.delta = delta * DEG; self.gamma = gamma * DEG
        self.k = B.H0 + lt * B.u(B.THIGH0)
        self.q = self.k + rq * B.u(B.THIGH0 + B.SHIN_REL0 + self.delta)
        self.c = self.q + lcq * B.u(self.gamma)
        self.rc_actual = float(np.linalg.norm(self.c - B.O1))
        self.psi0 = B.ang(self.c - B.O1)
        self.branch_sign = branch_sign
        if branch_sign is None:
            self.branch_sign = np.sign(np.cross(self.c - self.k, self.q - self.k))

    def solve(self, h_deg, c_deg):
        th = B.THIGH0 + h_deg * DEG
        psi = self.psi0 + c_deg * DEG
        k = B.H0 + self.lt * B.u(th)
        c = B.O1 + self.rc_actual * B.u(psi)
        sols = B.circle_intersections(c, self.lcq, k, self.rq)
        if sols is None:
            return None
        best = None
        for q in sols:
            sgn = np.sign(np.cross(c - k, q - k))
            if abs(sgn - self.branch_sign) > 0.1:
                continue
            mu = math.degrees(math.acos(np.clip(
                np.dot(c - q, k - q) / (np.linalg.norm(c - q) * np.linalg.norm(k - q)), -1, 1)))
            mu = min(mu, 180 - mu)
            beta = B.wrap(B.ang(q - k) - th - B.SHIN_REL0)
            best = dict(h=h_deg, cdeg=c_deg, th=th, psi=psi, k=k, c=c, q=q,
                        mu=mu, beta=beta)
            break
        return best

    def toe(self, h_deg, c_deg, gamma_ankle=0.0):
        st = self.solve(h_deg, c_deg)
        if st is None:
            return None
        a = st['k'] + self.ls * B.u(st['th'] + B.SHIN_REL0 + st['beta'])
        toe = a + B.R_TOE * B.u(st['th'] + B.TOE_REL + gamma_ankle)
        st['a'] = a; st['toe'] = toe
        return st

    def jac(self, h, c, eps=0.05):
        p0 = self.toe(h, c)
        ph = self.toe(h + eps, c); pc = self.toe(h, c + eps)
        if p0 is None or ph is None or pc is None:
            return None
        jh = (ph['toe'] - p0['toe']) / math.radians(eps)
        jc = (pc['toe'] - p0['toe']) / math.radians(eps)
        return np.column_stack([jh, jc])

    def static(self, h, c, force=np.array([0.0, -10.0])):
        J = self.jac(h, c)
        if J is None:
            return None
        tau = J.T @ force
        sv = np.linalg.svd(J, compute_uv=False)
        return dict(tau_h=float(tau[0]), tau_c=float(tau[1]),
                    sv_min=float(sv[1]), sv_max=float(sv[0]),
                    cond=float(sv[0] / max(sv[1], 1e-9)))

    def evaluate(self, hip_range=(-35, 35), crank_range=(-70, 70),
                 hstep=7, cstep=7, mu_floor=35.0):
        hs = np.arange(hip_range[0], hip_range[1] + 1e-6, hstep)
        cs = np.arange(crank_range[0], crank_range[1] + 1e-6, cstep)
        rows = []
        for h in hs:
            for c in cs:
                st = self.toe(float(h), float(c))
                if st is None or st['mu'] < mu_floor:
                    continue
                rows.append(st)
        if len(rows) < 20:
            return None
        pts = np.array([r['toe'] for r in rows])
        try:
            area = float(ConvexHull(pts).volume)
        except Exception:
            area = 0.0
        betas = np.array([math.degrees(r['beta']) for r in rows])
        mus = np.array([r['mu'] for r in rows])
        # stance-ish points: lower part of toe envelope, near design height
        ymed = float(np.median(pts[:, 1]))
        band = [r for r in rows if ymed - 25 <= r['toe'][1] <= ymed + 10]
        taus = []
        if band:
            for r in band[::2]:
                s = self.static(r['h'], r['cdeg'])
                if s:
                    taus.append(s)
        tau_c = max((abs(s['tau_c']) for s in taus), default=np.nan)
        tau_h = max((abs(s['tau_h']) for s in taus), default=np.nan)
        svmin = min((s['sv_min'] for s in taus), default=np.nan)
        return dict(n=len(rows), area=area,
                    x_span=float(np.ptp(pts[:, 0])), y_span=float(np.ptp(pts[:, 1])),
                    y_min=float(pts[:, 1].min()), y_max=float(pts[:, 1].max()),
                    beta_min=float(betas.min()), beta_max=float(betas.max()),
                    beta_span=float(np.percentile(betas, 95) - np.percentile(betas, 5)),
                    mu_min=float(mus.min()), mu_p05=float(np.percentile(mus, 5)),
                    tau_c10=float(tau_c), tau_h10=float(tau_h),
                    svmin=float(svmin), rc=self.rc_actual)


def baseline():
    q = B.Q0 - (B.K0 + 28.206 * B.u(B.THIGH0 + B.SHIN_REL0 + (-166.39) * DEG))
    # use exact vectors instead of rounded delta
    delta = math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0))
    gamma = math.degrees(B.ang(B.C0 - B.Q0))
    return Candidate(lt=B.R_T, ls=B.R_S, rq=B.R_Q, lcq=B.L_CQ,
                     delta=delta, gamma=gamma)


if __name__ == '__main__':
    b = baseline()
    print('baseline rc_actual %.2f psi0 %.2f' % (b.rc_actual, math.degrees(b.psi0)))
    st = b.solve(0, 0)
    print('design mu %.1f beta %.2f' % (st['mu'], math.degrees(st['beta'])))
    print('design static', b.static(0, 0))
    t0 = time.time()
    print('eval', json.dumps(b.evaluate(), indent=2))
    print('time %.1fs' % (time.time() - t0))
