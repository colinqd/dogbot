"""Validate candidate knee geometry with the proven solver (matches the CAD pose exactly)."""
import numpy as np, math

O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
TOE = np.array([36.78, -183.61])
L_t = 60.0; L_s = 55.0

def make(C, Q):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Q)); r_q = float(np.linalg.norm(Q - K))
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
        dth = (dth + math.pi) % (2 * math.pi) - math.pi
        def R(v):
            c, s = math.cos(dth), math.sin(dth)
            return K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])
        return dict(Qd=Qd, dth=dth, Cd=Cd, toe=R(TOE - K), A=R(A - K))
    return solve, r_c, L, r_q

def report(tag, C, Q):
    solve, r_c, L, r_q = make(C, Q)
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    p0 = solve(psi0)
    # ratio at design pose
    h = 1e-6
    a = solve(psi0); b = solve(psi0 + h)
    ratio = (b['dth'] - a['dth']) / h
    dtoe = (b['toe'] - a['toe']) / h
    tau5 = abs(dtoe[1] * 5.0)
    # travel
    dths = []
    for t in np.arange(-70, 70.1, 1.0):
        r = solve(psi0 + math.radians(t))
        if r is None:
            continue
        dths.append(math.degrees(r['dth']))
    # mu at design
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    print('%-22s r_c=%5.2f L=%5.2f r_q=%4.2f mu=%5.1f  ratio=%5.2f  tau(5N)=%4.0f Nmm (%.2f kg.cm)  knee[%.0f..%.0f]'
          % (tag, r_c, L, r_q, mu, ratio, tau5, tau5 / 98.07, min(dths), max(dths)))
    return dict(r_c=r_c, L=L, r_q=r_q, mu=mu, ratio=ratio, tau5=tau5,
                knee_range=[min(dths), max(dths)], psi0=math.degrees(psi0))

print('design pose check: toe', np.round(make(C0, Q0)[0](math.atan2(C0[1] - O1[1], C0[0] - O1[0]))['toe'], 2))
base = report('baseline', C0, Q0)
for C in [(-47.21, -12.82), (-40.0, -10.0), (-36.0, -12.0), (-34.5, -14.0), (-35.0, -16.0), (-38.0, -8.0), (-42.0, -6.0), (-30.0, -10.0)]:
    report('C=%s' % (C,), np.array(C), Q0)
