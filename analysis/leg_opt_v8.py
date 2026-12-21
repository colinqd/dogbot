"""Planar kinematic / static evaluation for the DOGBOT leg.

No CAD generation.  Units: mm, rad internally.
Baseline uses the current V7 pivots:
H=(-14.29,-25.40), O1=(-14.29,-5), K=(1.90,-83.17),
Q=(-24,-72), C=(-47.21,-12.82), A=(45.86,-116.22),
S=(5.61,-68.64), F=(47.46,-104.33), toe=(36.78,-183.61).
"""
from __future__ import annotations
import math
import numpy as np

H0 = np.array([-14.29, -25.40])
O1 = np.array([-14.29, -5.00])
K0 = np.array([1.90, -83.17])
A0 = np.array([45.86, -116.22])
Q0 = np.array([-24.00, -72.00])
C0 = np.array([-47.21, -12.82])
S0 = np.array([5.61, -68.64])
F0 = np.array([47.46, -104.33])
TOE0 = np.array([36.78, -183.61])

TAU = 2 * math.pi


def ang(v):
    return math.atan2(v[1], v[0])


def wrap(a):
    return (a + math.pi) % TAU - math.pi


def u(a):
    return np.array([math.cos(a), math.sin(a)])


def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def circle_intersections(c1, r1, c2, r2):
    dvec = c2 - c1
    d = float(np.linalg.norm(dvec))
    if d < 1e-9 or d > r1 + r2 + 1e-7 or d < abs(r1 - r2) - 1e-7:
        return None
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h2 = r1 * r1 - a * a
    if h2 < -1e-5:
        return None
    h = math.sqrt(max(0.0, h2))
    p = c1 + a * dvec / d
    n = np.array([-dvec[1], dvec[0]]) / d
    return p + h * n, p - h * n


THIGH0 = ang(K0 - H0)
SHIN0 = ang(A0 - K0)
SHIN_REL0 = wrap(SHIN0 - THIGH0)
R_T = float(np.linalg.norm(K0 - H0))
R_S = float(np.linalg.norm(A0 - K0))
R_Q = float(np.linalg.norm(Q0 - K0))
R_C = float(np.linalg.norm(C0 - O1))
L_CQ = float(np.linalg.norm(C0 - Q0))
ALPHA0 = wrap(ang(Q0 - K0) - THIGH0)
PSI0 = ang(C0 - O1)
TOE_REL = wrap(ang(TOE0 - A0) - THIGH0)
R_TOE = float(np.linalg.norm(TOE0 - A0))
R_S6 = float(np.linalg.norm(S0 - K0))
SIGMA_S = wrap(ang(S0 - K0) - THIGH0)
R_F = float(np.linalg.norm(F0 - A0))
PHI_F = wrap(ang(F0 - A0) - THIGH0)
L_SF = float(np.linalg.norm(F0 - S0))
ANKLE_SIGN = float(np.sign(np.cross(A0 - S0, F0 - S0)))


class LegModel:
    def __init__(self, lt=R_T, ls=R_S, rc=R_C, rq=R_Q, lcq=L_CQ,
                 alpha=ALPHA0, psi0=PSI0, ankle='actual'):
        self.lt = float(lt)
        self.ls = float(ls)
        self.rc = float(rc)
        self.rq = float(rq)
        self.lcq = float(lcq)
        self.alpha = float(alpha)
        self.psi0 = float(psi0)
        self.ankle = ankle
        # fixed hip/base geometry; O1 is expressed in world
        self.o1 = O1.copy()

    def knee(self, hip_deg, crank_deg, q_ref=None):
        th = THIGH0 + math.radians(hip_deg)
        psi = self.psi0 + math.radians(crank_deg)
        k = H0 + self.lt * u(th)
        c = self.o1 + self.rc * u(psi)
        sols = circle_intersections(c, self.lcq, k, self.rq)
        if sols is None:
            return None
        if q_ref is None:
            q_ref = K0 + self.rq * u(THIGH0 + self.alpha)
        q = min(sols, key=lambda p: np.linalg.norm(p - q_ref))
        # reject branch jump
        if np.linalg.norm(q - q_ref) > 8.0:
            return None
        beta = wrap(ang(q - k) - th - self.alpha)
        mu = math.degrees(math.acos(np.clip(
            np.dot(c - q, k - q) / (np.linalg.norm(c - q) * np.linalg.norm(k - q)), -1, 1)))
        mu = min(mu, 180.0 - mu)
        return dict(th=th, k=k, c=c, q=q, beta=beta, mu=mu)

    def ankle_points(self, st):
        """Return A,F,toe and foot angle relative thigh for a knee state."""
        th, beta, k = st['th'], st['beta'], st['k']
        a = k + self.ls * u(th + SHIN_REL0 + beta)
        if self.ankle == 'parallelogram':
            rs = rf = R_S6
            sigma = SIGMA_S
            lsf = self.ls
            f = k + rs * u(th + sigma) + (a - k)
            gamma = 0.0
        else:
            s = k + R_S6 * u(th + SIGMA_S)
            sols = circle_intersections(s, L_SF, a, R_F)
            if sols is None:
                return None
            f = min(sols, key=lambda p: abs(np.sign(np.cross(a - s, p - s)) - ANKLE_SIGN))
            gamma = wrap(ang(f - a) - th - PHI_F)
        toe = a + R_TOE * u(th + TOE_REL + gamma)
        return dict(a=a, f=f, toe=toe, gamma=gamma)

    def scan(self, hip_values, crank_max=60.0, step=1.0):
        """Continuity-aware crank sweeps from design pose at each hip angle."""
        rows = []
        for hd in hip_values:
            center = self.knee(hd, 0.0)
            if center is None:
                continue
            for sign in (1, -1):
                st_prev = center
                for cd in np.arange(0.0, sign * (crank_max + 0.01), sign * step):
                    if cd == 0:
                        st = center
                    else:
                        st = self.knee(hd, cd, st_prev['q'])
                        if st is None:
                            break
                    if abs(math.degrees(st['beta'])) > 170:
                        break
                    if cd != 0:
                        dcd = math.radians(cd - prev_cd)
                        db = wrap(st['beta'] - st_prev['beta'])
                        ratio = db / dcd
                        if abs(ratio) > 8.0:
                            break
                        st['ratio'] = ratio
                        st['crank'] = cd
                        st['hip'] = hd
                        rows.append(st)
                    st_prev = st
                    prev_cd = cd
            # include center once
            center['crank'] = 0.0
            center['hip'] = hd
            center['ratio'] = np.nan
            rows.append(center)
        return rows


def summarize(rows):
    if not rows:
        return None
    betas = np.array([math.degrees(r['beta']) for r in rows])
    mus = np.array([r['mu'] for r in rows])
    ratios = np.array([abs(r.get('ratio', np.nan)) for r in rows])
    ratios = ratios[np.isfinite(ratios)]
    return dict(n=len(rows), beta_min=float(betas.min()), beta_max=float(betas.max()),
                beta_span=float(np.percentile(betas, 95) - np.percentile(betas, 5)),
                mu_min=float(mus.min()), mu_p05=float(np.percentile(mus, 5)),
                ratio_med=float(np.median(ratios)) if len(ratios) else float('nan'),
                ratio_p95=float(np.percentile(ratios, 95)) if len(ratios) else float('nan'),
                ratio_max=float(ratios.max()) if len(ratios) else float('nan'))


if __name__ == '__main__':
    print('baseline lengths: Lt=%.3f Ls=%.3f Rtoe=%.3f' % (R_T, R_S, R_TOE))
    print('knee: rc=%.3f rq=%.3f Lcq=%.3f alpha=%.2f psi0=%.2f'
          % (R_C, R_Q, L_CQ, math.degrees(ALPHA0), math.degrees(PSI0)))
    print('ankle: rs=%.3f sigma=%.2f rf=%.3f phi=%.2f Lsf=%.3f'
          % (R_S6, math.degrees(SIGMA_S), R_F, math.degrees(PHI_F), L_SF))
    m = LegModel()
    rows = m.scan([-30, -20, -10, 0, 10, 20, 30], crank_max=60, step=1)
    print('scan', summarize(rows))
    # ankle knee-invariance at fixed thigh
    for name, model in (('actual', LegModel()), ('parallelogram', LegModel(ankle='parallelogram'))):
        vals = []
        for cd in range(-30, 31, 5):
            st = model.knee(0, cd)
            if st:
                an = model.ankle_points(st)
                if an:
                    vals.append(math.degrees(an['gamma']))
        print('ankle', name, 'gamma rel-thigh range %.2f..%.2f' % (min(vals), max(vals)))
