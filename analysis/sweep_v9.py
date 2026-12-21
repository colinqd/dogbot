"""Sweep the V9 leg over its range: which part pairs collide (2D silhouettes + Z overlap)."""
from __future__ import annotations
import json, math
import numpy as np
import leg_model_v9 as LM
import opt_final_v9 as F

CAD = r'D:\MyProg\DOGBOT\cad'
spec = {p['name']: p for p in json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))}
D = json.load(open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_cfixed.json', encoding='utf-8'))
P = D['params']
leg = LM.Leg(*[P[k] for k in F.NAMES])
H, O1 = LM.H, LM.O1
K_o = np.array([1.90, -83.17]); A_o = np.array([45.86, -116.22])
S0 = np.array([5.61, -68.64]); F0 = np.array([47.46, -104.33])
th_o = math.degrees(math.atan2(K_o[1] - H[1], K_o[0] - H[0]))
sh_o = math.degrees(math.atan2(A_o[1] - K_o[1], A_o[0] - K_o[0]))
ft_o = math.degrees(math.atan2(-183.61 + 116.22, 36.78 - 45.86))

# Z bands (V9 assembly)
ZB = {'小腿骨': (7.1, 19.1), '凸轮': (11.6, 23.6), '大腿骨': (19.6, 26.6), '脚': (19.6, 26.6),
      '大腿肌': (27.0, 35.0), '小腿肌': (28.1, 36.1), '舵机臂': (11.1, 17.1)}


def zov(a, b):
    return min(ZB[a][1], ZB[b][1]) - max(ZB[a][0], ZB[b][0]) > 0.05


def R(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def tf(poly, ang, pivot, dst=None):
    p = np.asarray(pivot, float); d = p if dst is None else np.asarray(dst, float)
    return (poly - p) @ R(ang).T + d


def seg_int(a, b, c, d):
    def cr(u, v): return u[0] * v[1] - u[1] * v[0]
    ab = b - a; cd = d - c
    den = cr(ab, cd)
    if abs(den) < 1e-12:
        return False
    t = cr(c - a, cd) / den; u = cr(c - a, ab) / den
    return 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0


def poly_int(p, q):
    for i in range(len(p)):
        a, b = p[i], p[(i + 1) % len(p)]
        for j in range(len(q)):
            c, d = q[j], q[(j + 1) % len(q)]
            if seg_int(a, b, c, d):
                return True
    return False


P2 = {k: np.array(spec[k]['outline'], float) for k in ('小腿骨', '凸轮', '大腿骨', '脚', '小腿肌')}
pairs = [('小腿骨', '凸轮'), ('凸轮', '大腿骨'), ('凸轮', '脚'),
         ('大腿骨', '脚'), ('大腿肌', '小腿肌')]
pairs = [(a, b) for a, b in pairs if zov(a, b)]
print('Z-overlapping pairs checked:', pairs)

hits = {p: [] for p in pairs}
for h in range(-30, 31, 10):
    for psi in range(-10, 61, 10):
        st = leg.solve(float(h), float(psi))
        if st is None:
            continue
        th = leg.th0 + h
        sh = st['shin']
        K = st['K']; A = st['A']
        # silhouettes
        poly = {
            '大腿骨': tf(P2['大腿骨'], h, H),
            '凸轮': tf(P2['凸轮'], psi, O1),
            '小腿骨': tf(P2['小腿骨'], sh - sh_o, K_o, K),
            '脚': tf(P2['脚'], th - th_o, A_o, A),
            '大腿肌': np.array([st['C'] + (st['Q'] - st['C']) * t for t in (0, 1)]),
            '小腿肌': tf(P2['小腿肌'], 0, S0, leg.S0),
        }
        # coupler as thick segment -> use segment test against polygons instead
        for a, b in pairs:
            if a == '大腿肌' or b == '大腿肌':
                C = st['C']; Q = st['Q']; other = b if a == '大腿肌' else a
                polyo = poly[other]
                hit = False
                for i in range(len(polyo)):
                    if seg_int(C, Q, polyo[i], polyo[(i + 1) % len(polyo)]):
                        hit = True; break
            else:
                hit = poly_int(poly[a], poly[b])
            if hit:
                hits[(a, b)].append((h, psi))

for k, v in hits.items():
    if v:
        print('HIT %s <> %s : %d poses, e.g. %s' % (k[0], k[1], len(v), v[:6]))
    else:
        print('ok  %s <> %s' % k)
