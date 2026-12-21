"""Knee 4-bar with the servo moved +15 mm in X (O1' = (0.71,-5.00))."""
import numpy as np, math

H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17]); A = np.array([45.86, -116.22])
Q = np.array([-18.09, -68.15]); TOE = np.array([36.78, -183.61])
O1_OLD = np.array([-14.29, -5.00]); C_OLD = np.array([-47.21, -12.82])
O1 = np.array([0.71, -5.00])            # +15 mm in X
R_CRANK = 24.06                          # same servo-horn lever

def evalC(C, tag):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Q)); r_q = float(np.linalg.norm(Q - K))
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    def solve(psi):
        Cd = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
        d = np.linalg.norm(K - Cd)
        if d > L + r_q or d < abs(L - r_q):
            return None
        a = (L**2 - r_q**2 + d**2) / (2 * d)
        h = math.sqrt(max(0.0, L**2 - a**2))
        p = Cd + a * (K - Cd) / d
        off = np.array([-(K - Cd)[1], (K - Cd)[0]]) / d * h
        q1, q2 = p + off, p - off
        Qd = q1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else q2
        dth = math.atan2(*(Qd - K)[::-1]) - math.atan2(*(Q - K)[::-1])
        c, s = math.cos(dth), math.sin(dth)
        v = TOE - K
        return dict(dth=dth, toe=K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]]))
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    h = 1e-6
    a0 = solve(psi0); a1 = solve(psi0 + h)
    if a0 is None or a1 is None:
        return None
    ratio = (a1['dth'] - a0['dth']) / h
    dtoe = (a1['toe'] - a0['toe']) / h
    tau = abs(dtoe[1] * 5.0)
    dths = []
    for t in np.arange(-70, 70.1, 1.0):
        r = solve(psi0 + math.radians(t))
        if r is None:
            break
        dths.append(math.degrees(r['dth']))
    dneg = []
    for t in np.arange(0, -70.1, -1.0):
        r = solve(psi0 + math.radians(t))
        if r is None:
            break
        dneg.append(math.degrees(r['dth']))
    rng = (min(dneg) if dneg else 0, max(dths) if dths else 0)
    print('%-28s r_c=%.2f L=%5.2f mu=%5.1f ratio=%.2f tau(5N)=%3.0fNmm(%.2fkgcm) knee[%.0f..%.0f]=%.0fdeg'
          % (tag, r_c, L, mu, ratio, tau, tau / 98.07, rng[0], rng[1], rng[1] - rng[0]))
    return dict(C=C, r_c=r_c, L=L, mu=mu, ratio=ratio, tau=tau, psi0=psi0, rng=rng)

print('--- baseline for reference ---')
evalC_unused = None
def baseline():
    O = O1_OLD; C = C_OLD
    r_c = float(np.linalg.norm(C - O)); L = float(np.linalg.norm(C - Q)); r_q = float(np.linalg.norm(Q - K))
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    def solve(psi):
        Cd = O + r_c * np.array([math.cos(psi), math.sin(psi)])
        d = np.linalg.norm(K - Cd)
        if d > L + r_q or d < abs(L - r_q):
            return None
        a = (L**2 - r_q**2 + d**2) / (2 * d)
        h = math.sqrt(max(0.0, L**2 - a**2))
        p = Cd + a * (K - Cd) / d
        off = np.array([-(K - Cd)[1], (K - Cd)[0]]) / d * h
        q1, q2 = p + off, p - off
        Qd = q1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else q2
        dth = math.atan2(*(Qd - K)[::-1]) - math.atan2(*(Q - K)[::-1])
        c, s = math.cos(dth), math.sin(dth)
        v = TOE - K
        return dict(dth=dth, toe=K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]]))
    psi0 = math.atan2(C[1] - O[1], C[0] - O[0])
    h = 1e-6
    a0 = solve(psi0); a1 = solve(psi0 + h)
    ratio = (a1['dth'] - a0['dth']) / h
    dtoe = (a1['toe'] - a0['toe']) / h
    print('%-28s r_c=%.2f L=%5.2f mu=%5.1f ratio=%.2f tau=%.0f(%.2fkgcm)' % ('OLD cam 33.84', r_c, L, mu, ratio, abs(dtoe[1] * 5), abs(dtoe[1] * 5) / 98.07))
baseline()

print('\n--- new servo position: sweep the crank-pin angle (r_c=%.2f) ---' % R_CRANK)
best = None
for ang in np.arange(-180, 181, 1.0):
    C = O1 + R_CRANK * np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    r = evalC(C, 'ang=%6.1f C=(%6.2f,%6.2f)' % (ang, C[0], C[1]))
    if r and (best is None or abs(r['ratio'] - 1.05) < abs(best['ratio'] - 1.05)):
        best = r
print('\nBEST:', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in best.items()})
print('C =', np.round(best['C'], 3), ' L =', round(best['L'], 3), ' servo angle =', round(math.degrees(best['psi0']), 1))
