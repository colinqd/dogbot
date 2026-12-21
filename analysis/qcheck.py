import json, math
import numpy as np

d = json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))
P = {p['name']: p for p in d}

def dist_to_poly(pt, poly):
    pt = np.array(pt, float); poly = np.array(poly, float)
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        ab = b - a; L2 = ab @ ab
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        q = a + t * ab
        best = min(best, np.linalg.norm(pt - q))
    return best

def inside(pt, poly):
    x, y = pt; poly = np.array(poly, float); c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % len(poly)]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1):
            c = not c
    return c

shin = P['小腿骨']['outline']
thigh = P['大腿骨']['outline']
K = np.array([1.90, -83.17]); A = np.array([45.86, -116.22])
print('shin pts', len(shin))
u = (A - K) / np.linalg.norm(A - K)
print('candidate Q on the shin (r_q, clearance to outline, inside?)')
for r_q in (22, 24, 26, 28, 30):
    for dphi in (-0.25, -0.15, 0.0, 0.15, 0.25):
        # Q on the "horn" side: opposite to A
        ang = math.atan2(u[1], u[0]) + math.pi + dphi
        Q = K + r_q * np.array([math.cos(ang), math.sin(ang)])
        c = dist_to_poly(Q, shin)
        print('  r_q=%4.1f dphi=%+.2f  Q=(%7.2f,%7.2f)  clr=%5.2f  in=%s' % (r_q, dphi, Q[0], Q[1], c, inside(Q, shin)))
