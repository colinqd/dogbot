"""Structural feasibility of the V8 recommended pivots against the real 2D outlines.

All coordinates are assembly XY (mm), same frame as cad/spec_raw.json.
No CAD is created or modified.
"""
from __future__ import annotations
import json, math
import numpy as np

SPEC = json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))
POLY = {}
for s in SPEC:
    POLY.setdefault(s['name'], []).append(np.array(s['outline'], float))


def inside(pt, poly):
    x, y = pt
    c = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i - 1]
        x2, y2 = poly[i]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def edge_dist(pt, poly):
    p = np.asarray(pt, float)
    d = 1e9
    n = len(poly)
    for i in range(n):
        a = poly[i - 1]; b = poly[i]
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
        d = min(d, float(np.linalg.norm(p - (a + t * ab))))
    return d


def report(tag, pt, names):
    print('%s (%.2f, %.2f)' % (tag, pt[0], pt[1]))
    for nm in names:
        for k, poly in enumerate(POLY[nm]):
            ins = inside(pt, poly)
            d = edge_dist(pt, poly)
            print('   %-8s#%d  inside=%-5s  dist_to_edge=%5.2f mm' % (nm, k, ins, d))


H = (-14.29, -25.40); O1 = (-14.29, -5.00)
K = (1.90, -83.17); Q = (-24.00, -72.00); C = (-47.21, -12.82)
A = (45.86, -116.22); F = (47.46, -104.33)

print('===== baseline =====')
report('Q_base', Q, ['小腿骨', '小腿肌', '大腿肌', '凸轮'])
report('C_base', C, ['凸轮', '25舵机臂', '大腿肌', '髋关节双舵机座'])
report('F_base', F, ['脚', '小腿骨', '小腿肌'])

print('\n===== V8 recommended =====')
Qr = (-30.89, -74.18); Cr = (-42.22, -3.08)
Fd = (49.57, -101.69)
report('Q_rec', Qr, ['小腿骨', '小腿肌', '大腿肌', '凸轮'])
report('C_rec', Cr, ['凸轮', '25舵机臂', '大腿肌', '髋关节双舵机座'])
report('F_rec', Fd, ['脚', '小腿骨', '小腿肌'])

# feasible radius/angle scan on shin for Q (must be inside shin with >=3.5mm edge margin,
# outside shin-muscle with >=1.0mm clearance)
print('\n===== Q feasible map on shin (rq 26..40, ang 150..190 deg from K) =====')
Kv = np.array(K)
shin = POLY['小腿骨'][0]
shin_m = POLY['小腿肌'][0]
shin_cam = POLY['凸轮'][0]
best = []
for rq in np.arange(26, 40.01, 1.0):
    for angd in np.arange(150, 190.1, 2.0):
        a = math.radians(angd)
        pt = Kv + rq * np.array([math.cos(a), math.sin(a)])
        if not inside(pt, shin):
            continue
        m_shin = edge_dist(pt, shin)
        if m_shin < 3.5:
            continue
        if inside(pt, shin_m) or edge_dist(pt, shin_m) < 1.0:
            continue
        if inside(pt, shin_cam) or edge_dist(pt, shin_cam) < 1.0:
            continue
        best.append((rq, angd, m_shin, pt[0], pt[1]))
print('feasible Q cells: %d' % len(best))
if best:
    rqs = [b[0] for b in best]; angs = [b[1] for b in best]
    print('  rq %.0f..%.0f, ang %.0f..%.0f' % (min(rqs), max(rqs), min(angs), max(angs)))
    # max rq point with margin
    b = max(best, key=lambda x: (x[0], x[2]))
    print('  max-rq feasible: rq=%.1f ang=%.1f margin=%.2f at (%.2f,%.2f)' % b)
    # rq closest to 34
    c34 = [x for x in best if abs(x[0] - 34) < 0.1]
    if c34:
        c34.sort(key=lambda x: -x[2])
        print('  rq=34 feasible angles:', sorted(set(int(x[1]) for x in c34)))
        print('  best margin at rq=34:', c34[0])

print('\n===== C feasible map on cam (rc 20..34, psi 150..200 deg from O1) =====')
O1v = np.array(O1)
cam = POLY['凸轮'][0]
feas_c = []
for rc in np.arange(20, 34.01, 1.0):
    for angd in np.arange(150, 200.1, 2.0):
        a = math.radians(angd)
        pt = O1v + rc * np.array([math.cos(a), math.sin(a)])
        if not inside(pt, cam):
            continue
        m = edge_dist(pt, cam)
        if m < 3.0:
            continue
        # avoid servo arm / thigh muscle if overlapping
        if any(inside(pt, p) for nm in ('25舵机臂', '大腿肌', '大腿骨') for p in POLY[nm]):
            continue
        feas_c.append((rc, angd, m, pt[0], pt[1]))
print('feasible C cells: %d' % len(feas_c))
if feas_c:
    rcs = [b[0] for b in feas_c]
    print('  rc %.0f..%.0f' % (min(rcs), max(rcs)))
    c28 = [x for x in feas_c if abs(x[0] - 28) < 0.1]
    if c28:
        c28.sort(key=lambda x: -x[2])
        print('  rc=28 feasible angles:', sorted(set(int(x[1]) for x in c28)))
        print('  best margin at rc=28:', c28[0])

print('\n===== F feasible on foot for AF=15 =====')
Av = np.array(A)
foot = POLY['脚'][0]
# current AF vector direction
th = math.atan2(-83.17 - (-25.40), 1.90 - (-14.29))
for angd in np.arange(140, 165, 2.0):
    a = th + math.radians(angd)
    pt = Av + 15.0 * np.array([math.cos(a), math.sin(a)])
    ins = inside(pt, foot)
    print('  ang=%3.0f  F=(%.2f,%.2f) inside=%s dist=%.2f'
          % (angd, pt[0], pt[1], ins, edge_dist(pt, foot)))
