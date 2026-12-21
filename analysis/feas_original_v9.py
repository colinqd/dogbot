"""Feasible pin regions on the ORIGINAL (狐狸_V2) parts, plus baseline leg metrics."""
from __future__ import annotations
import json, math
import numpy as np

CAD = r'D:\MyProg\DOGBOT\cad'
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
POLY = {}
for s in spec:
    POLY.setdefault(s['name'], []).append(np.array(s['outline'], float))
HOLES = {}
for s in spec:
    HOLES.setdefault(s['name'], []).extend(s['holes'])

H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
K = np.array([1.90, -83.17]); A = np.array([45.86, -116.22])
Q0 = np.array([-18.09, -68.15]); C0 = np.array([-47.21, -12.82])
S0 = np.array([5.61, -68.64]); F0 = np.array([47.46, -104.33])
TOE0 = np.array([36.78, -183.61])


def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i - 1]; x2, y2 = poly[i]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def dist_poly(pt, poly):
    p = np.asarray(pt, float); d = 1e9
    for i in range(len(poly)):
        a = poly[i - 1]; b = poly[i]; ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
        d = min(d, float(np.linalg.norm(p - (a + t * ab))))
    return d


def margin(pt, name, skip=None):
    poly = POLY[name][0]
    if not inside(pt, poly):
        return -1
    m = dist_poly(pt, poly)
    for h in HOLES[name]:
        hc = np.array([h['x'], h['y']])
        if skip is not None and np.linalg.norm(hc - np.array(skip)) < 0.6:
            continue
        m = min(m, float(np.linalg.norm(pt - hc)) - h['r'])
    return m


print('=== ORIGINAL baseline ===')
for tag, pt, part, skip in (('Q0', Q0, '小腿骨', Q0), ('C0', C0, '凸轮', C0),
                            ('S0', S0, '大腿骨', S0), ('F0', F0, '脚', F0)):
    print('  %s (%.2f,%.2f) on %s: inside=%s margin=%.2f' %
          (tag, pt[0], pt[1], part, inside(pt, POLY[part][0]), margin(pt, part, skip)))

Lt = float(np.linalg.norm(K - H)); Ls = float(np.linalg.norm(A - K))
Ltoe = float(np.linalg.norm(TOE0 - A))
rq0 = float(np.linalg.norm(Q0 - K)); rc0 = float(np.linalg.norm(C0 - O1))
Lcq0 = float(np.linalg.norm(C0 - Q0))
KS0 = float(np.linalg.norm(S0 - K)); AF0 = float(np.linalg.norm(F0 - A))
SF0 = float(np.linalg.norm(F0 - S0)); KA0 = float(np.linalg.norm(A - K))
th0 = math.degrees(math.atan2(K[1] - H[1], K[0] - H[0]))
sh0 = math.degrees(math.atan2(A[1] - K[1], A[0] - K[0]))
ft0 = math.degrees(math.atan2(TOE0[1] - A[1], TOE0[0] - A[0]))
print('  Lt=%.2f Ls=%.2f Ltoe=%.2f' % (Lt, Ls, Ltoe))
print('  rq=%.2f rc=%.2f Lcq=%.2f' % (rq0, rc0, Lcq0))
print('  KS=%.2f AF=%.2f SF=%.2f KA=%.2f' % (KS0, AF0, SF0, KA0))
print('  thigh=%.2f shin=%.2f foot=%.2f  knee_rel=%.2f foot_rel_thigh=%.2f'
      % (th0, sh0, ft0, sh0 - th0, ft0 - th0))
print('  alpha_Q (Q rel shin)=%.2f  psi_C (C abs)=%.2f  alpha_KS (S rel thigh)=%.2f  delta_AF (F-A rel thigh)=%.2f'
      % (math.degrees(math.atan2(Q0[1] - K[1], Q0[0] - K[0])) - sh0,
         math.degrees(math.atan2(C0[1] - O1[1], C0[0] - O1[0])),
         math.degrees(math.atan2(S0[1] - K[1], S0[0] - K[0])) - th0,
         math.degrees(math.atan2(F0[1] - A[1], F0[0] - A[0])) - th0))

# ---- feasible Q on shin: rq 18..34, angle rel K 120..200 ----
print('\n=== Q feasible on ORIGINAL shin (margin>=3.5) ===')
best_q = {}
for rq in np.arange(18, 34.01, 1.0):
    best = (-1, None)
    for ang in np.arange(120, 200.1, 0.5):
        a = math.radians(ang)
        pt = K + rq * np.array([math.cos(a), math.sin(a)])
        m = margin(pt, '小腿骨', skip=Q0)
        if m > best[0]:
            best = (m, ang, pt[0], pt[1])
    best_q[rq] = best
    if best[1] is None:
        print('  rq=%4.1f none' % rq); continue
    print('  rq=%4.1f max_margin=%5.2f ang=%5.1f pt=(%.2f,%.2f)' % (rq, best[0], best[1], best[2], best[3]))

# ---- feasible C on cam ----
print('\n=== C feasible on ORIGINAL cam (margin>=3.0) ===')
best_c = {}
for rc in np.arange(18, 40.01, 1.0):
    best = (-1, None)
    for psi in np.arange(140, 240.1, 0.5):
        a = math.radians(psi)
        pt = O1 + rc * np.array([math.cos(a), math.sin(a)])
        m = margin(pt, '凸轮', skip=C0)
        if m > best[0]:
            best = (m, psi, pt[0], pt[1])
    best_c[rc] = best
    if best[1] is None:
        print('  rc=%4.1f none' % rc); continue
    print('  rc=%4.1f max_margin=%5.2f psi=%5.1f pt=(%.2f,%.2f)' % (rc, best[0], best[1], best[2], best[3]))

# ---- feasible S on thigh ----
print('\n=== S feasible on ORIGINAL thigh (margin>=3.5) ===')
for rks in (10, 12, 15, 18, 20):
    best = (-1, None)
    for ang in np.arange(100, 200.1, 0.5):
        a = math.radians(ang)
        pt = K + rks * np.array([math.cos(a), math.sin(a)])
        m = margin(pt, '大腿骨', skip=S0)
        if m > best[0]:
            best = (m, ang, pt[0], pt[1])
    if best[1] is None:
        print('  rKS=%4.1f none' % rks); continue
    print('  rKS=%4.1f max_margin=%5.2f ang=%5.1f pt=(%.2f,%.2f)' % (rks, best[0], best[1], best[2], best[3]))

# ---- feasible F on foot for parallelogram (F-A = S-K, rAF = rKS) ----
print('\n=== F feasible on ORIGINAL foot for rAF=rKS, alpha=K->S angle ===')
for rks in (10, 12, 15, 18):
    for ang in np.arange(140, 165.1, 2.0):
        # S-K direction angle relative thigh = ang; F-A same vector
        # world: direction = th0 + ang
        a = math.radians(th0 + ang)
        pt = A + rks * np.array([math.cos(a), math.sin(a)])
        m = margin(pt, '脚', skip=F0)
        if m >= 3.0:
            print('  rKS=%2d alpha_KS=%3.0f F=(%.2f,%.2f) margin=%.2f' % (rks, ang, pt[0], pt[1], m))
