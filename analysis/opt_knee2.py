"""Knee 4-bar optimisation, v2 - parameterised by coupler direction at stance."""
import numpy as np, math, json

O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
L_thigh = np.linalg.norm(K - H); L_shin = np.linalg.norm(A - K)
th_t = math.atan2(K[1] - H[1], K[0] - H[0]); th_s = math.atan2(A[1] - K[1], A[0] - K[0])
TOE = np.array([36.78, -183.61])

def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])

def branch(C0p, r_c, L, r_q, K, Qref, sign):
    """Q for crank position C0p given sign of branch."""
    d = np.linalg.norm(K - C0p)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, L**2 - a**2))
    p = C0p + a * (K - C0p) / d
    off = np.array([-(K - C0p)[1], (K - C0p)[0]]) / d * h
    return p + sign * off

def evaluate(r_q, phi, L, beta, verbose=False):
    u = rot((A - K) / L_shin, phi)
    Q = K + r_q * u
    C = Q + L * np.array([math.cos(beta), math.sin(beta)])
    r_c = np.linalg.norm(C - O1)
    if r_c > 37 or r_c < 12:
        return None
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    # pick branch sign consistent with design Q
    sgn = 1 if np.linalg.norm(branch(C, r_c, L, r_q, K, Q, 1) - Q) < np.linalg.norm(branch(C, r_c, L, r_q, K, Q, -1) - Q) else -1
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    angs = []; paths = []
    ok = True
    for s in (1, -1):
        q = Q.copy(); seq = []
        for t in np.arange(0, 80.1, 1.0):
            psi = psi0 + s * math.radians(t)
            Cp = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
            qn = branch(Cp, r_c, L, r_q, K, q, sgn)
            if qn is None:
                break
            if np.linalg.norm(qn - q) > 12:   # branch jump
                break
            q = qn
            dth = math.degrees(math.atan2(*(q - K)[::-1]) - math.atan2(*(Q - K)[::-1]))
            seq.append((s * t, dth, q.copy()))
        angs.append(seq)
    seq = angs[1][::-1][:-1] + angs[0]
    if len(seq) < 61:
        # still usable if one side is short
        pass
    ratios = []
    for i in range(1, len(seq) - 1):
        dt = seq[i + 1][0] - seq[i - 1][0]
        if dt <= 0:
            continue
        ratios.append(abs((seq[i + 1][1] - seq[i - 1][1]) / dt))
    if not ratios:
        return None
    dths = [s[1] for s in seq]
    return dict(r_q=r_q, phi=phi, L=L, beta=beta, r_c=r_c, mu=mu,
                Q=Q.tolist(), C=C.tolist(), psi0=math.degrees(psi0), sgn=sgn,
                ratio_med=float(np.median(ratios)), ratio_max=float(np.max(ratios)),
                travel=float(max(dths) - min(dths)), n=len(seq),
                dth_min=float(min(dths)), dth_max=float(max(dths)))

base = evaluate(25.0, math.pi, 62.53, math.atan2(C0[1] - Q0[1], C0[0] - Q0[0]))
print('baseline:', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in base.items()})

best = []
for r_q in np.arange(23, 32.1, 1.0):
    for dphi in np.arange(-0.35, 0.36, 0.05):
        phi = math.pi + dphi
        u = rot((A - K) / L_shin, phi)
        Q = K + r_q * u
        for L in np.arange(42, 78, 2.0):
            for beta in np.arange(-math.pi, math.pi, math.radians(5)):
                r = evaluate(r_q, phi, L, beta)
                if not r:
                    continue
                if r['mu'] < 45 or r['mu'] > 135:
                    continue
                if not (1.0 <= r['ratio_med'] <= 2.0):
                    continue
                if r['travel'] < 85:
                    continue
                if r['ratio_max'] > 4:
                    continue
                best.append(r)
print('candidates', len(best))
best.sort(key=lambda d: (abs(d['ratio_med'] - 1.4) * 10 + abs(d['mu'] - 90) / 90 - d['travel'] / 400))
for b in best[:15]:
    print('  r_q=%4.1f dphi=%+.2f L=%4.1f beta=%6.1f | r_c=%5.1f mu=%4.1f ratio med=%.2f max=%.2f travel=%5.1f Q=(%6.2f,%7.2f) C=(%7.2f,%6.2f)'
          % (b['r_q'], b['phi'] - math.pi, b['L'], math.degrees(b['beta']), b['r_c'], b['mu'],
             b['ratio_med'], b['ratio_max'], b['travel'], b['Q'][0], b['Q'][1], b['C'][0], b['C'][1]))
if best:
    b = best[0]
    print('\nBEST', json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in b.items()}))
