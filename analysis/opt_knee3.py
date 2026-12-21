"""Knee 4-bar: scan the crank-pin location C directly (C must stay in the cam envelope)."""
import numpy as np, math, json

O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
L_thigh = np.linalg.norm(K - H); L_shin = np.linalg.norm(A - K)
TOE = np.array([36.78, -183.61])

def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])

def q_of(C, L, r_q, K, ref, sgn):
    d = np.linalg.norm(K - C)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, L**2 - a**2))
    p = C + a * (K - C) / d
    off = np.array([-(K - C)[1], (K - C)[0]]) / d * h
    return p + sgn * off

def evaluate(Q, C, verbose=False):
    r_c = np.linalg.norm(C - O1); L = np.linalg.norm(C - Q); r_q = np.linalg.norm(Q - K)
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    q1 = q_of(C, L, r_q, K, Q, 1); q2 = q_of(C, L, r_q, K, Q, -1)
    sgn = 1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else -1
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    seqs = []
    for s in (1, -1):
        q = Q.copy(); seq = []
        for t in np.arange(0, 90.1, 1.0):
            psi = psi0 + s * math.radians(t)
            Cp = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
            qn = q_of(Cp, L, r_q, K, q, sgn)
            if qn is None or np.linalg.norm(qn - q) > 10:
                break
            q = qn
            dth = math.degrees(math.atan2(*(q - K)[::-1]) - math.atan2(*(Q - K)[::-1]))
            seq.append((s * t, dth))
        seqs.append(seq)
    seq = seqs[1][::-1][:-1] + seqs[0]
    if len(seq) < 30:
        return None
    ratios = []
    mus = []
    for i in range(1, len(seq) - 1):
        dt = seq[i + 1][0] - seq[i - 1][0]
        if dt <= 0:
            continue
        ratios.append(abs((seq[i + 1][1] - seq[i - 1][1]) / dt))
    dths = [s[1] for s in seq]
    return dict(r_c=r_c, L=L, r_q=r_q, mu=mu, ratio_med=float(np.median(ratios)),
                ratio_max=float(np.max(ratios)), travel=float(max(dths) - min(dths)),
                n=len(seq), dth_min=float(min(dths)), dth_max=float(max(dths)),
                Q=Q.tolist(), C=C.tolist(), sgn=sgn)

MOD = evaluate(Q0, C0)
print('baseline:', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in MOD.items()})

# free: position of Q on the shin (r_q along a direction) and C inside the cam envelope
res = []
for r_q in np.arange(23, 32.1, 1.0):
    for phi in np.arange(math.pi - 0.30, math.pi + 0.31, 0.1):
        u = rot((A - K) / L_shin, phi)
        Q = K + r_q * u
        for cx in np.arange(-52, -17.9, 2.0):
            for cy in np.arange(-18, 4.1, 2.0):
                C = np.array([cx, cy])
                e = evaluate(Q, C)
                if not e:
                    continue
                if e['mu'] < 32 or e['travel'] < 85:
                    continue
                if not (1.2 <= e['ratio_med'] <= 2.4):
                    continue
                res.append(e)
print('candidates', len(res))
res.sort(key=lambda d: (abs(d['ratio_med'] - 1.7) * 3 + max(0, 45 - d['mu']) * 0.05 - d['travel'] / 500))
for b in res[:12]:
    print('  Q=(%6.1f,%7.1f) C=(%6.1f,%6.1f) r_c=%5.1f L=%5.1f r_q=%4.1f mu=%4.1f | ratio %.2f/%.2f travel %5.1f knee[%.0f..%.0f]'
          % (b['Q'][0], b['Q'][1], b['C'][0], b['C'][1], b['r_c'], b['L'], b['r_q'], b['mu'],
             b['ratio_med'], b['ratio_max'], b['travel'], b['dth_min'], b['dth_max']))
if res:
    b = res[0]
    print('\nBEST', json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in b.items()}, ensure_ascii=False))
    # torque check vs baseline
    print('\nservo1 torque for 5 N toe load (Nmm):')
    for name, d in (('baseline', MOD), ('best', b)):
        Q = np.array(d['Q']); C = np.array(d['C']); L = d['L']; r_q = d['r_q']; r_c = d['r_c']
        psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0]); sgn = d['sgn']
        h = 1e-4
        def toe(psi):
            Cp = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
            q = q_of(Cp, L, r_q, K, Q, sgn)
            dth = math.atan2(*(q - K)[::-1]) - math.atan2(*(Q - K)[::-1])
            return rot(TOE - K, dth) + K
        dtoe = (toe(psi0 + h) - toe(psi0 - h)) / (2 * h)
        tau = abs(dtoe[1] * 5.0)
        print('  %-9s d(toe)/dpsi = (%.1f, %.1f) mm/rad  tau_servo1 = %.0f Nmm = %.2f kg.cm'
              % (name, dtoe[0], dtoe[1], tau, tau / 98.07))
