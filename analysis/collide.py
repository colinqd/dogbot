"""Full-range simulation + real collision check (coupler vs thigh outline)."""
import numpy as np, math, json, sys

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
THIGH = np.array(spec['大腿骨']['outline'], float)
SHIN = np.array(spec['小腿骨']['outline'], float)
FOOT = np.array(spec['脚']['outline'], float)
H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17]); A0 = np.array([45.86, -116.22])
Q0 = np.array([-18.09, -68.15]); TOE0 = np.array([36.78, -183.61]); P0 = np.array([-7.82, -48.51])
L_t = 60.0; L_s = 55.0; r_q = float(np.linalg.norm(Q0 - K0))
T2_0 = math.atan2(K0[1] - H[1], K0[0] - H[0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = p - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(O1, C, t1, t2):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Q0))
    Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Q0) < np.linalg.norm(q2 - Q0) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Q0 - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(C=Cd, K=Kd, Q=Qd, dth=dth, t2=t2,
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd),
                thigh=THIGH, shin=SHIN, foot=FOOT, R=dth)

def seg_poly(p, q, poly):
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        ab = b - a; L2 = ab @ ab
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (p - a) @ ab / L2))
        best = min(best, np.linalg.norm(p - (a + t * ab)))
        t2 = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (q - a) @ ab / L2))
        best = min(best, np.linalg.norm(q - (a + t2 * ab)))
        d1 = q - p; d2 = b - a
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) > 1e-12:
            s = ((a[0] - p[0]) * d2[1] - (a[1] - p[1]) * d2[0]) / den
            u = ((a[0] - p[0]) * d1[1] - (a[1] - p[1]) * d1[0]) / den
            if 0 <= s <= 1 and 0 <= u <= 1:
                return 0.0
    return best

def check(name, O1, C, t1_range, t2_list):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Q0))
    psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
    print('\n=== %s : r_c=%.2f L=%.2f ===' % (name, r_c, L))
    out = []
    for d2 in t2_list:
        t2 = T2_0 + math.radians(d2)
        worst = 1e9; worst_a = None; n_ok = 0
        for dt in t1_range:
            t1 = psi0 + math.radians(dt)
            r = fk(O1, C, t1, t2)
            if r is None:
                continue
            n_ok += 1
            th = np.array([rot(p, r['t2'] - T2_0, H) for p in THIGH])
            d = seg_poly(r['C'], r['Q'], th)
            if d < worst:
                worst, worst_a = d, dt
        out.append((d2, worst, worst_a, n_ok))
        print('  hip %+3d deg : min coupler-thigh clearance %6.2f mm  (worst at crank %s deg, poses %d)'
              % (d2, worst, ('%+.0f' % worst_a) if worst_a is not None else '-', n_ok))
    return out

ORIG_C = np.array([-47.21, -12.82]); O1o = np.array([-14.29, -5.00])
V1_C = np.array([-38.29, -5.18])       # direct horn drive, no servo move
O1n = np.array([0.71, -5.00]); NEW_C = np.array([-16.30, 12.01])   # servo +15

check('ORIGINAL (cam 33.84)', O1o, ORIG_C, np.arange(-45, 46, 1.0), [-15, 0, 15])
check('V1 direct horn (24)', O1o, V1_C, np.arange(-60, 61, 1.0), [-15, 0, 15])
check('+15mm variant', O1n, NEW_C, np.arange(-70, 71, 1.0), [-15, 0, 15])
