import numpy as np, math, json
O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
TOE = np.array([36.78, -183.61]); L_shin = np.linalg.norm(A - K)

def q_of(C, L, r_q, K, ref, sgn):
    d = np.linalg.norm(K - C)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, L**2 - a**2))
    p = C + a * (K - C) / d
    off = np.array([-(K - C)[1], (K - C)[0]]) / d * h
    return p + sgn * off

def evaluate(Q, C):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Q)); r_q = float(np.linalg.norm(Q - K))
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180 - mu)
    q1 = q_of(C, L, r_q, K, Q, 1); q2 = q_of(C, L, r_q, K, Q, -1)
    sgn = 1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else -1
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    seqs = []
    for s in (1, -1):
        q = Q.copy(); seq = []
        for t in np.arange(0, 70.1, 1.0):
            psi = psi0 + s * math.radians(t)
            Cp = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
            qn = q_of(Cp, L, r_q, K, q, sgn)
            if qn is None or np.linalg.norm(qn - q) > 8:
                break
            q = qn
            dth = math.degrees(math.atan2(*(q - K)[::-1]) - math.atan2(*(Q - K)[::-1]))
            seq.append((s * t, dth))
        seqs.append(seq)
    seq = seqs[1][::-1][:-1] + seqs[0]
    if len(seq) < 20:
        return None
    ratios = []
    for i in range(1, len(seq) - 1):
        dt = seq[i + 1][0] - seq[i - 1][0]
        if dt > 0:
            ratios.append(abs((seq[i + 1][1] - seq[i - 1][1]) / dt))
    dths = [s[1] for s in seq]
    # torque at design pose per 5 N
    h = 1e-4
    def toe(psi):
        Cp = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
        q = q_of(Cp, L, r_q, K, Q, sgn)
        d = math.atan2(*(q - K)[::-1]) - math.atan2(*(Q - K)[::-1])
        c, s = math.cos(d), math.sin(d)
        v = TOE - K
        return K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])
    dtoe = (toe(psi0 + h) - toe(psi0 - h)) / (2 * h)
    return dict(r_c=r_c, L=L, r_q=r_q, mu=mu, ratio_med=float(np.median(ratios)),
                ratio_0=float(ratios[len(ratios) // 2]), travel=float(max(dths) - min(dths)),
                dth_min=float(min(dths)), dth_max=float(max(dths)), tau5=float(abs(dtoe[1] * 5)),
                Q=Q.tolist(), C=C.tolist(), sgn=sgn, psi0=math.degrees(psi0))

b = evaluate(Q0, C0)
print('baseline ratio0=%.2f mu=%.1f tau5=%.0fNmm' % (b['ratio_0'], b['mu'], b['tau5']))

res = []
for cx in np.arange(-52.5, -16, 1.0):
    for cy in np.arange(-17, 5, 1.0):
        C = np.array([cx, cy])
        e = evaluate(Q0, C)
        if not e:
            continue
        if e['mu'] < 30 or e['travel'] < 70:
            continue
        res.append(e)
print('candidates', len(res))
res.sort(key=lambda d: d['ratio_0'])
for e in res[:10]:
    print('  C=(%6.1f,%5.1f) r_c=%5.1f L=%5.1f mu=%4.1f ratio0=%.2f med=%.2f travel=%5.1f tau5=%.0f knee[%.0f..%.0f]'
          % (e['C'][0], e['C'][1], e['r_c'], e['L'], e['mu'], e['ratio_0'], e['ratio_med'], e['travel'], e['tau5'], e['dth_min'], e['dth_max']))
