"""Corrected cam / foot feasibility (holes use r, not rmax)."""
from __future__ import annotations
import math, json
import numpy as np
from slice_v8 import (load_stl, slice_segments, point_in_slice, dist_to_slice,
                      shin, NEW, CAD)

O1 = np.array([-14.29, -5.00]); A = np.array([45.86, -116.22])
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
cam_poly = [np.array(s['outline'], float) for s in spec if s['name'] == '凸轮'][0]
cam_holes = [h for s in spec if s['name'] == '凸轮' for h in s['holes']]
print('cam holes (x,y,r,rmax):')
for h in cam_holes:
    print('   (%.2f, %.2f) r=%.2f eye=%.2f' % (h['x'], h['y'], h['r'], h['rmax']))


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


def cam_margin(pt, skip_old_C=True):
    if not inside_poly(pt, cam_poly):
        return -1
    m = dist_poly(pt, cam_poly)
    for h in cam_holes:
        hc = np.array([h['x'], h['y']])
        if skip_old_C and abs(h['x'] + 47.2) < 0.5 and abs(h['y'] + 12.8) < 0.5:
            continue
        # lightening holes: need to stay outside hole edge
        m = min(m, float(np.linalg.norm(pt - hc)) - h['r'])
        # eyes/bosses (rmax > r) are solid material around holes -> no constraint beyond hole
    return m


print('\n=== C on cam: max margin per rc (existing C hole excluded) ===')
for rc in np.arange(20, 34.01, 1.0):
    best = (-99, 0, 0, 0)
    for psi in np.arange(140, 215.1, 0.5):
        a = math.radians(psi)
        pt = O1 + rc * np.array([math.cos(a), math.sin(a)])
        m = cam_margin(pt)
        if m > best[0]:
            best = (m, psi, pt[0], pt[1])
    print('  rc=%4.1f  max_margin=%5.2f  psi=%5.1f  pt=(%.2f,%.2f)' % (rc, best[0], best[1], best[2], best[3]))

print('  C_base margin (excluding own hole): %.2f' % cam_margin(np.array([-47.21, -12.82])))

# ---- F on foot V6 ----
foot = load_stl(NEW + r'\脚_V6.STL')
segs22 = slice_segments(foot, 22.0 + 12.5)
segs25 = slice_segments(foot, 25.0 + 12.5)
print('\nfoot V6 slices: z22 segs=%d, z25 segs=%d' % (len(segs22), len(segs25)))
for tag, pt in (('F_base', (47.46, -104.33)), ('F_rec', (49.57, -101.69))):
    print('  %s z22 inside=%s dist=%.2f | z25 inside=%s dist=%.2f'
          % (tag, point_in_slice(pt, segs22), dist_to_slice(pt, segs22),
             point_in_slice(pt, segs25), dist_to_slice(pt, segs25)))
print('\n=== F on foot: margin for AF=15, angle 138..168 (thigh frame) ===')
th = math.atan2(-83.17 + 25.40, 1.90 + 14.29)
for angd in np.arange(138, 168.1, 2.0):
    a = th + math.radians(angd)
    pt = A + 15.0 * np.array([math.cos(a), math.sin(a)])
    m = min(dist_to_slice(pt, segs22), dist_to_slice(pt, segs25))
    ins = point_in_slice(pt, segs22) and point_in_slice(pt, segs25)
    print('  ang=%5.1f F=(%.2f,%.2f) inside=%s margin=%.2f' % (angd, pt[0], pt[1], ins, m))
