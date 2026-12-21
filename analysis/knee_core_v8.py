"""Knee four-bar core with continuous branch tracking.

Design variables at the nominal pose:
  lt, ls, rq, delta (Q location on shin), rc (crank radius), lcq (coupler length).
C is solved from |C-O1|=rc and |C-Q|=lcq, so rc is no longer ignored.
"""
from __future__ import annotations
import math
import numpy as np
import leg_opt_v8 as B

DEG = math.pi / 180


class Knee:
    def __init__(self, lt=60.0, ls=55.0, rq=28.206, delta=-166.39,
                 rc=33.836, lcq=63.569, c_choice='near_c0', mu_q_floor=35.0):
        self.lt = float(lt); self.ls = float(ls); self.rq = float(rq)
        self.delta = float(delta) * DEG
        self.rc = float(rc); self.lcq = float(lcq)
        self.mu_q_floor = float(mu_q_floor)
        self.k0 = B.H0 + self.lt * B.u(B.THIGH0)
        self.q0 = self.k0 + self.rq * B.u(B.THIGH0 + B.SHIN_REL0 + self.delta)
        sols = B.circle_intersections(B.O1, self.rc, self.q0, self.lcq)
        if sols is None:
            raise ValueError('design not assembled')
        self.c0 = min(sols, key=lambda p: np.linalg.norm(p - B.C0)) if c_choice == 'near_c0' \
            else max(sols, key=lambda p: np.linalg.norm(p - B.C0))
        self.psi0 = B.ang(self.c0 - B.O1)
        self.branch_sign = float(np.sign(np.cross(self.c0 - self.k0, self.q0 - self.k0)))

    def q_ref(self, th):
        return self.k0 + np.array([0, 0]) if False else None

    def solve(self, h, c, q_prev=None, mu_floor=None):
        th = B.THIGH0 + h * DEG
        k = B.H0 + self.lt * B.u(th)
        psi = self.psi0 + c * DEG
        cr = B.O1 + self.rc * B.u(psi)
        sols = B.circle_intersections(cr, self.lcq, k, self.rq)
        if sols is None:
            return None
        if q_prev is None:
            qref = k + self.rq * B.u(th + B.SHIN_REL0 + self.delta)
            q = min(sols, key=lambda p: np.linalg.norm(p - qref))
            if np.linalg.norm(q - qref) > 10:
                return None
        else:
            q = min(sols, key=lambda p: np.linalg.norm(p - q_prev))
            if np.linalg.norm(q - q_prev) > 4.0:
                return None
        if abs(np.sign(np.cross(cr - k, q - k)) - self.branch_sign) > 0.1:
            return None
        vq1 = cr - q; vq2 = k - q
        mu_q = math.degrees(math.acos(np.clip(
            np.dot(vq1, vq2) / (np.linalg.norm(vq1) * np.linalg.norm(vq2)), -1, 1)))
        mu_q = min(mu_q, 180 - mu_q)
        vc1 = q - cr; vc2 = B.O1 - cr
        mu_c = math.degrees(math.acos(np.clip(
            np.dot(vc1, vc2) / (np.linalg.norm(vc1) * np.linalg.norm(vc2)), -1, 1)))
        mu_c = min(mu_c, 180 - mu_c)
        if mu_q < (self.mu_q_floor if mu_floor is None else mu_floor):
            return None
        beta = B.wrap(B.ang(q - k) - th - B.SHIN_REL0)
        return dict(h=h, cdeg=c, th=th, k=k, c=cr, q=q, mu_q=mu_q, mu_c=mu_c, beta=beta)

    def usable(self, h, cmax=70.0, step=1.0, mu_c_floor=25.0):
        seed = self.solve(h, 0)
        if seed is None:
            return None
        out = [seed]
        limits = []
        for sign in (1, -1):
            prev = seed
            last = 0.0
            for c in np.arange(sign * step, sign * (cmax + 0.01), sign * step):
                st = self.solve(h, float(c), prev['q'])
                if st is None or st['mu_c'] < mu_c_floor:
                    break
                db = abs(B.wrap(st['beta'] - prev['beta']))
                if db > math.radians(12):
                    break
                st['ratio'] = B.wrap(st['beta'] - prev['beta']) / math.radians(c - prev['cdeg'])
                if abs(st['ratio']) > 5:
                    break
                out.append(st)
                prev = st
                last = float(c)
            limits.append(last)
        cmin, cmaxh = sorted(limits)
        return dict(h=h, cmin=cmin, cmax=cmaxh, rows=out)

    def toe(self, st):
        a = st['k'] + self.ls * B.u(st['th'] + B.SHIN_REL0 + st['beta'])
        toe = a + B.R_TOE * B.u(st['th'] + B.TOE_REL)
        return a, toe

    def jac(self, h, c, eps=0.05):
        st0 = self.solve(h, c)
        if st0 is None:
            return None
        sh = self.solve(h + eps, c, st0['q'])
        sc = self.solve(h, c + eps, st0['q'])
        if sh is None or sc is None:
            return None
        _, p0 = self.toe(st0); _, ph = self.toe(sh); _, pc = self.toe(sc)
        return np.column_stack([(ph - p0) / math.radians(eps), (pc - p0) / math.radians(eps)])

    def static(self, h, c, force=np.array([0.0, -10.0])):
        J = self.jac(h, c)
        if J is None:
            return None
        tau = J.T @ force
        sv = np.linalg.svd(J, compute_uv=False)
        return dict(tau_h=float(tau[0]), tau_c=float(tau[1]),
                    sv_min=float(sv[1]), sv_max=float(sv[0]))


def baseline():
    return Knee(lt=B.R_T, ls=B.R_S, rq=B.R_Q,
                delta=math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0)),
                rc=B.R_C, lcq=B.L_CQ)


if __name__ == '__main__':
    m = baseline()
    print('C0 %.2f,%.2f psi %.2f' % (m.c0[0], m.c0[1], math.degrees(m.psi0)))
    for h in (-30, -20, -10, 0, 10, 20, 30):
        u = m.usable(h)
        if u:
            print('h %3d crank %6.1f..%6.1f n=%d' % (h, u['cmin'], u['cmax'], len(u['rows'])))
    print('design static', m.static(0, 0))
