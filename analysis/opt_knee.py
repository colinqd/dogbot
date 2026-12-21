"""Optimize the knee 4-bar of the dual-servo hip leg.

Fixed: O1 (servo1), O2=H (hip), thigh length, shin length, stance pose.
Free:  r_q  = knee arm radius (Q distance from K)
       phi  = angle of Q direction relative to K->A (shin axis)
       r_c  = crank radius (C distance from O1)
       L    = coupler length
Goal:  transmission ratio |d shin / d servo1| ~ 1.2-1.8 over the knee range,
       transmission angle 50..130 deg, coupler not colliding, geometry feasible.
"""
import numpy as np, math, json

O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
L_thigh = np.linalg.norm(K - H)
L_shin = np.linalg.norm(A - K)
th_t = math.atan2(K[1] - H[1], K[0] - H[0])       # thigh angle at stance
th_s = math.atan2(A[1] - K[1], A[0] - K[0])       # shin angle at stance
print('thigh %.2f  shin %.2f  (deg %0.1f / %0.1f)' % (L_thigh, L_shin, math.degrees(th_t), math.degrees(th_s)))

def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])

def solve_C(O1, Q, r_c, L, prefer):
    """both circle intersections of |C-O1|=r_c, |C-Q|=L; pick closer to prefer."""
    d = np.linalg.norm(Q - O1)
    if d > r_c + L or d < abs(r_c - L):
        return None
    a = (r_c**2 - L**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, r_c**2 - a**2))
    p = O1 + a * (Q - O1) / d
    off = np.array([-(Q - O1)[1], (Q - O1)[0]]) / d * h
    c1, c2 = p + off, p - off
    return c1 if np.linalg.norm(c1 - prefer) < np.linalg.norm(c2 - prefer) else c2

def analyze(r_q, phi, r_c, L, verbose=False):
    """Evaluate a candidate at the stance pose; sweep the crank +-."""
    u = rot((A - K) / L_shin, phi)
    Q = K + r_q * u
    C = solve_C(O1, Q, r_c, L, C0)
    if C is None:
        return None
    # transmission angle at stance: between Q->C and Q->K
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    t1_0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    # sweep crank and track branch
    ratios = []; mus = []; reach = []
    q = Q.copy(); prev = None
    for t1 in np.linspace(t1_0 - math.radians(75), t1_0 + math.radians(75), 151):
        Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
        d = np.linalg.norm(K - Cd)
        if d > L + r_q or d < abs(L - r_q):
            continue
        a = (L**2 - r_q**2 + d**2) / (2 * d)
        h = math.sqrt(max(0.0, L**2 - a**2))
        p = Cd + a * (K - Cd) / d
        off = np.array([-(K - Cd)[1], (K - Cd)[0]]) / d * h
        c1, c2 = p + off, p - off
        Qd = c1 if np.linalg.norm(c1 - q) < np.linalg.norm(c2 - q) else c2
        q = Qd
        ang = math.atan2(*(Qd - K)[::-1]) - math.atan2(*(Q0 - K)[::-1])
        ang = (ang + math.pi) % (2 * math.pi) - math.pi
        vv1 = Cd - Qd; vv2 = K - Qd
        m = math.degrees(math.acos(np.clip(vv1 @ vv2 / (np.linalg.norm(vv1) * np.linalg.norm(vv2)), -1, 1)))
        m = min(m, 180 - m)
        mus.append(m)
        ratios.append(ang)
    if len(ratios) < 30:
        return None
    dr = np.abs(np.diff(np.unwrap(ratios)) / math.radians(2.0))
    return dict(r_q=r_q, phi=phi, r_c=r_c, L=L, Q=Q.tolist(), C=C.tolist(),
                mu=mu, ratio_med=float(np.median(dr)), ratio_max=float(dr.max()),
                mu_min=float(np.min(mus)), mu_med=float(np.median(mus)), n=len(ratios))

print('\n--- baseline (current design) ---')
base = analyze(25.0, math.pi, 33.84, 62.53, True)
print(base)

print('\n--- grid search ---')
best = []
for r_q in np.arange(24, 33.1, 1.0):
    for phi in np.arange(math.pi - 0.5, math.pi + 0.7, 0.1):
        for r_c in np.arange(18, 34.1, 1.0):
            for L in np.arange(48, 90, 2.0):
                res = analyze(r_q, phi, r_c, L)
                if not res:
                    continue
                if res['mu_min'] < 35 or res['mu'] < 50:
                    continue
                if not (0.9 <= res['ratio_med'] <= 2.2):
                    continue
                best.append(res)
print('candidates:', len(best))
best.sort(key=lambda d: (abs(d['ratio_med'] - 1.4) + 0.012 * (60 - d['mu_min'])))
for b in best[:12]:
    print('  r_q=%.1f phi=%.2f r_c=%.1f L=%.1f | ratio med=%.2f max=%.2f | mu %.0f/med %.0f | Q=(%.1f,%.1f) C=(%.1f,%.1f)'
          % (b['r_q'], b['phi'], b['r_c'], b['L'], b['ratio_med'], b['ratio_max'], b['mu'], b['mu_med'], b['Q'][0], b['Q'][1], b['C'][0], b['C'][1]))

if best:
    b = best[0]
    print('\nBEST:', json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in b.items()}, ensure_ascii=False))
