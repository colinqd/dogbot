"""Feasibility of moving servo1 +15 mm: kinematics + coupler vs thigh clearance."""
import numpy as np, math, json, sys

H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17]); A = np.array([45.86, -116.22])
Q = np.array([-18.09, -68.15]); TOE = np.array([36.78, -183.61]); S = np.array([5.61, -68.64])
O1 = np.array([0.71, -5.00])      # servo1 moved +15 mm
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
thigh = np.array(spec['大腿骨']['outline'], float)
shin = np.array(spec['小腿骨']['outline'], float)
brk = np.array(spec['髋关节双舵机座']['outline'], float)

def seg_poly_dist(p, q, poly):
    """min distance between segment pq and polygon boundary + whether it crosses inside."""
    def seg_seg(p1, p2, p3, p4):
        d1 = p2 - p1; d2 = p4 - p3
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-12:
            return 1e9
        t = ((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / den
        u = ((p3[0] - p1[0]) * d1[1] - (p3[1] - p1[1]) * d1[0]) / den
        if 0 <= t <= 1 and 0 <= u <= 1:
            return 0.0
        return 1e9
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        best = min(best, seg_seg(p, q, a, b))
        for pt in (p, q):
            ab = b - a; L2 = ab @ ab
            t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
            best = min(best, np.linalg.norm(pt - (a + t * ab)))
    return best

def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % len(poly)]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1):
            c = not c
    return c

r_q = float(np.linalg.norm(Q - K))
print('Q pin radius %.2f, |Q-O1| %.2f' % (r_q, np.linalg.norm(Q - O1)))
print('\n%-6s %-16s %5s %5s %6s %6s %8s %8s' % ('ang', 'C', 'r_c', 'L', 'mu', 'ratio', 'tau5', 'thigh'))
for ang in (95, 105, 115, 125, 135, 145, 155, 165, 175):
    r_c = 24.06
    C = O1 + r_c * np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    L = float(np.linalg.norm(C - Q))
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
        c, s = math.cos(dth), math.sin(dth); v = TOE - K
        return dth, K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    a0 = solve(psi0); a1 = solve(psi0 + 1e-6)
    if a0 is None or a1 is None:
        print('  ang=%d unreachable' % ang); continue
    ratio = abs((a1[0] - a0[0]) / 1e-6)
    tau = abs((a1[1][1] - a0[1][1]) / 1e-6 * 5)
    d = seg_poly_dist(C, Q, thigh)
    flag = 'CROSS' if d < 0.5 else '%.1f' % d
    print('%-6d (%6.2f,%6.2f) %5.1f %5.1f %6.1f %6.2f %7.0f  %s' % (ang, C[0], C[1], r_c, L, mu, ratio, tau, flag))
