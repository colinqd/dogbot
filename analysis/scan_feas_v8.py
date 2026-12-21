"""Feasible Q / C / F regions on the real V7 parts (STL slices)."""
from __future__ import annotations
import math
import numpy as np
from slice_v8 import (load_stl, slice_segments, point_in_slice, dist_to_slice,
                      shin, NEW, CAD, R, T)

H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
O1 = np.array([-14.29, -5.00]); A = np.array([45.86, -116.22])

# ---------------- Q on shin ----------------
shin_segs = {z: slice_segments(shin, z) for z in (9.0, 13.0, 17.0)}
print('shin slices', {z: len(s) for z, s in shin_segs.items()})

print('\n=== Q feasible on shin (world, main plate z 7.1..19.1) ===')
print('margin = min distance to any boundary (outline or existing hole)')
rows = []
for rq in np.arange(24, 34.01, 0.5):
    for angd in np.arange(155, 200.1, 1.0):
        a = math.radians(angd)
        pt = K + rq * np.array([math.cos(a), math.sin(a)])
        ok = True; m = 1e9
        for z, segs in shin_segs.items():
            if not point_in_slice(pt, segs):
                ok = False; break
            m = min(m, dist_to_slice(pt, segs))
        if ok and m >= 3.9:
            rows.append((rq, angd, m, pt[0], pt[1]))
print('cells with margin>=3.9mm:', len(rows))
if rows:
    rqs = sorted(set(r[0] for r in rows))
    print('rq values feasible:', rqs)
    for rq in rqs:
        sub = [r for r in rows if r[0] == rq]
        print('  rq=%.1f angles %.0f..%.0f best margin %.2f at ang %.0f (%.2f,%.2f)'
              % (rq, min(r[1] for r in sub), max(r[1] for r in sub),
                 max(r[2] for r in sub),
                 max(sub, key=lambda x: x[2])[1],
                 max(sub, key=lambda x: x[2])[3], max(sub, key=lambda x: x[2])[4]))

# ---------------- C on cam ----------------
cam = load_stl(CAD + r'\狐狸_V2\凸轮.STL')
print('\ncam stl bbox', cam.reshape(-1, 3).min(0), cam.reshape(-1, 3).max(0))
# cam is placed by mats['凸轮'] with z shift 0; derive XY placement from spec_raw outline
import json
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
cam_poly = [np.array(s['outline'], float) for s in spec if s['name'] == '凸轮'][0]
print('cam outline bbox', cam_poly.min(0), cam_poly.max(0))


def inside_poly(pt, poly):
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


cam_holes = [h for s in spec if s['name'] == '凸轮' for h in s['holes']]
print('\n=== C feasible on cam (rc from O1, psi from +X) ===')
crows = []
for rc in np.arange(20, 34.01, 0.5):
    for psi in np.arange(150, 200.1, 1.0):
        a = math.radians(psi)
        pt = O1 + rc * np.array([math.cos(a), math.sin(a)])
        if not inside_poly(pt, cam_poly):
            continue
        m = dist_poly(pt, cam_poly)
        for h in cam_holes:
            hc = np.array([h['x'], h['y']]); hr = h['rmax'] if 'rmax' in h else h['r']
            m = min(m, float(np.linalg.norm(pt - hc)) - hr)
        if m >= 3.0:
            crows.append((rc, psi, m, pt[0], pt[1]))
print('cells margin>=3.0:', len(crows))
for rc in sorted(set(round(r[0], 1) for r in crows)):
    sub = [r for r in crows if round(r[0], 1) == rc]
    print('  rc=%.1f psi %.0f..%.0f best margin %.2f at psi %.0f (%.2f,%.2f)'
          % (rc, min(r[1] for r in sub), max(r[1] for r in sub),
             max(r[2] for r in sub), max(sub, key=lambda x: x[2])[1],
             max(sub, key=lambda x: x[2])[3], max(sub, key=lambda x: x[2])[4]))

# ---------------- F on foot V6 ----------------
foot = load_stl(NEW + r'\脚_V6.STL')
print('\nfoot V6 stl bbox', foot.reshape(-1, 3).min(0), foot.reshape(-1, 3).max(0))
foot_segs = {}
for z in (22.0, 25.0):
    segs = slice_segments(foot, z - 12.5)
    foot_segs[z] = segs
    print(' foot slice z=%.1f segs=%d' % (z, len(segs)))
for tag, pt in (('F_base', (47.46, -104.33)), ('F_rec', (49.57, -101.69))):
    for z, segs in foot_segs.items():
        print('  %s z=%.0f inside=%s dist=%.2f' % (tag, z, point_in_slice(pt, segs), dist_to_slice(pt, segs)))
