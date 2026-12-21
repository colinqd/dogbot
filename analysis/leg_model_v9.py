"""Full-leg planar model on the ORIGINAL 狐狸_V2 model.

Architecture (unchanged from original):
  hip servo at H rotates thigh;
  knee servo at O1 (base) drives cam crank C -> coupler C-Q -> rocker Q-K on shin;
  ankle: parallelogram K-S-F-A with K-S on thigh, S-F calf coupler, F-A foot
          => foot angle stays constant relative to thigh.

All lengths mm, angles deg at design pose unless noted.
"""
from __future__ import annotations
import math
import numpy as np

H = np.array([-14.29, -25.40])
O1 = np.array([-14.29, -5.00])

# original design values
ORIG = dict(
    Lt=60.00, Ls=55.00, Ltoe=68.00,
    th0=-74.34, beta0=37.41, alpha_KS=156.68, rKS=15.00,
    rq=25.00, rc=33.84, alpha_Q=180.02, psi_C=-166.64,
)


def u(deg):
    a = math.radians(deg)
    return np.array([math.cos(a), math.sin(a)])


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def circle_intersections(c1, r1, c2, r2):
    dv = c2 - c1
    d = float(np.linalg.norm(dv))
    if d < 1e-9 or d > r1 + r2 + 1e-9 or d < abs(r1 - r2) - 1e-9:
        return None
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h2 = r1 * r1 - a * a
    if h2 < -1e-6:
        return None
    h = math.sqrt(max(0.0, h2))
    p = c1 + a * dv / d
    n = np.array([-dv[1], dv[0]]) / d
    return p + h * n, p - h * n


class Leg:
    def __init__(self, Lt, Ls, Ltoe, th0, beta0, alpha_KS, rKS,
                 rq, rc, alpha_Q, psi_C):
        self.__dict__.update(locals())
        del self.self
        self.K0 = H + Lt * u(th0)
        self.A0 = self.K0 + Ls * u(th0 + beta0)
        self.TOE0 = self.A0 + Ltoe * u(th0 + alpha_KS - 180.0)
        self.Q0 = self.K0 + rq * u(th0 + beta0 + alpha_Q)
        self.C0 = O1 + rc * u(psi_C)
        self.Lcq = float(np.linalg.norm(self.C0 - self.Q0))
        self.S0 = self.K0 + rKS * u(th0 + alpha_KS)
        self.F0 = self.A0 + rKS * u(th0 + alpha_KS)
        # branch sign of design configuration (C-K vs Q-K)
        self.sign = float(np.sign(np.cross(self.C0 - self.K0, self.Q0 - self.K0)))

    # ---- forward kinematics ----
    def solve(self, h, psi):
        """h = hip rotation rel design (deg); psi = crank rotation rel design (deg)."""
        th = self.th0 + h
        K = H + self.Lt * u(th)
        C = O1 + self.rc * u(self.psi_C + psi)
        sols = circle_intersections(K, self.rq, C, self.Lcq)
        if sols is None:
            return None
        q = None
        for cand in sols:
            if abs(np.sign(np.cross(C - K, cand - K)) - self.sign) < 0.5:
                q = cand
                break
        if q is None:
            return None
        shin = math.degrees(math.atan2(q[1] - K[1], q[0] - K[0])) - self.alpha_Q
        beta = wrap(shin - th)
        v1 = C - q; v2 = K - q
        mu = math.degrees(math.acos(np.clip(np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
        mu = min(mu, 180.0 - mu)
        A = K + self.Ls * u(shin)
        TOE = A + self.Ltoe * u(th + self.alpha_KS - 180.0)
        return dict(K=K, C=C, Q=q, A=A, TOE=TOE, th=th, shin=shin, beta=beta, mu=mu)

    def jac(self, h, psi, eps=0.05):
        s0 = self.solve(h, psi)
        sh = self.solve(h + eps, psi)
        sp = self.solve(h, psi + eps)
        if s0 is None or sh is None or sp is None:
            return None
        return np.column_stack([(sh['TOE'] - s0['TOE']) / math.radians(eps),
                                (sp['TOE'] - s0['TOE']) / math.radians(eps)])

    def static(self, h, psi, F=np.array([0.0, -10.0])):
        J = self.jac(h, psi)
        if J is None:
            return None
        tau = J.T @ F
        sv = np.linalg.svd(J, compute_uv=False)
        return dict(tau_h=float(tau[0]), tau_psi=float(tau[1]),
                    sv_min=float(sv[1]), sv_max=float(sv[0]))


def from_orig(**kw):
    p = dict(ORIG)
    p.update(kw)
    return Leg(**p)
