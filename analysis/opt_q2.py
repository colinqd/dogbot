"""Try moving the shin's drive pin Q outward (no servo move, no Z change) - keeps everything coplanar."""
import numpy as np, math, json
from collide import fk, seg_poly, rot, THIGH, SHIN, H, K0, Q0, T2_0, L_t, L_s, TOE0

C = np.array([-47.21, -12.82]); O1 = np.array([-14.29, -5.00])

def evalq(Qn, hips=(-15, -10, 0, 10, 15), scan=55):
    r_q = float(np.linalg.norm(Qn - K0)); L = float(np.linalg.norm(C - Qn)); r_c = float(np.linalg.norm(C - O1))
    v1 = C - Qn; v2 = K0 - Qn
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1))); mu = min(mu, 180 - mu)
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    def solve(t1, t2):
        Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
        Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
        d = np.linalg.norm(Kd - Cd)
        if d > L + r_q or d < abs(L - r_q):
            return None
        a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
        p = Cd + a * (Kd - Cd) / d
        off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
        q1, q2 = p + off, p - off
        Qd = q1 if np.linalg.norm(q1 - Qn) < np.linalg.norm(q2 - Qn) else q2
        dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Qn - K0)[::-1])
        dth = (dth + math.pi) % (2 * math.pi) - math.pi
        return dict(Q=Qd, K=Kd, C=Cd, dth=dth, A=rot(np.array([45.86, -116.22]), dth, Kd), toe=rot(TOE0, dth, Kd))
    a0 = solve(psi0, T2_0); a1 = solve(psi0 + 1e-5, T2_0)
    ratio = abs((a1['dth'] - a0['dth']) / 1e-5) if (a0 and a1) else float('nan')
    dtoe = abs((a1['toe'][1] - a0['toe'][1]) / 1e-5 * 5) if (a0 and a1) else float('nan')
    # clearance over hip range
    worst = 1e9
    for d2 in hips:
        t2 = T2_0 + math.radians(d2)
        for dt in np.arange(-scan, scan + 0.1, 2.0):
            r = solve(psi0 + math.radians(dt), t2)
            if r is None:
                continue
            th = np.array([rot(p, t2 - T2_0, H) for p in THIGH])
            worst = min(worst, seg_poly(r['C'], r['Q'], th))
    return dict(Q=Qn, r_q=r_q, L=L, mu=mu, ratio=ratio, tau=dtoe, clr=worst)

print('%-18s %5s %5s %6s %6s %7s %7s' % ('Q position', 'r_q', 'L', 'mu', 'ratio', 'tau5', 'clear'))
print('%-18s %5.1f %5.1f %6.1f %6.2f %7.0f %7.2f' % ('current (-18.1,-68.2)', 25.0, 62.53, 25.3, 3.06, 534, 5.21))
for Qn in [(-20, -70), (-22, -71), (-24, -72), (-26, -72), (-28, -73), (-26, -76), (-24, -76), (-22, -74), (-20.5, -78)]:
    r = evalq(np.array(Qn, float))
    print('%-18s %5.1f %5.1f %6.1f %6.2f %7.0f %7.2f  %s'
          % ('(%5.1f,%6.1f)' % (Qn[0], Qn[1]), r['r_q'], r['L'], r['mu'], r['ratio'], r['tau'], r['clr'],
             'OK' if r['clr'] > 1.5 else 'TIGHT'))
