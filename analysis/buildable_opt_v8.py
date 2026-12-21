"""Buildable-constrained knee optimisation on the real V7 parts.

Q must sit in shin material (margin >= wall), C in cam material, F in foot.
All coordinates world XY, mm.
"""
from __future__ import annotations
import math, json, warnings
import numpy as np
from slice_v8 import (load_stl, slice_segments, point_in_slice, dist_to_slice,
                      shin, NEW, CAD)
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17])
O1 = np.array([-14.29, -5.00]); A = np.array([45.86, -116.22])

# ---------- F feasibility for AF=15 ----------
foot = load_stl(NEW + r'\脚_V6.STL')
foot_y_off = 179.3   # world y = stl_y - 179.3 ; world z = stl_z - 12.5
fsegs = [slice_segments(foot, 22.0 + 12.5), slice_segments(foot, 25.0 + 12.5)]
th = math.atan2(K0[1] - H[1], K0[0] - H[0])
print('=== F on foot (AF=15) ===')
best_f = (-1, None)
for angd in np.arange(120, 180.1, 1.0):
    a = th + math.radians(angd)
    pt = A + 15.0 * np.array([math.cos(a), math.sin(a)])
    p = (pt[0], pt[1] + foot_y_off)
    ins = all(point_in_slice(p, s) for s in fsegs)
    if not ins:
        continue
    m = min(dist_to_slice(p, s) for s in fsegs)
    if m > best_f[0]:
        best_f = (m, angd, pt[0], pt[1])
print('  best margin %.2f at angle %.0f deg -> F(%.2f,%.2f)' % best_f)

# ---------- Q feasibility on shin ----------
shin_segs = [slice_segments(shin, z) for z in (9.0, 13.0, 17.0)]


def q_margin(pt):
    if not all(point_in_slice(pt, s) for s in shin_segs):
        return -1
    return min(dist_to_slice(pt, s) for s in shin_segs)


# ---------- C feasibility on cam ----------
spec = json.load(open(CAD + r'\spec_raw.json', encoding='utf-8'))
cam_poly = [np.array(s['outline'], float) for s in spec if s['name'] == '凸轮'][0]
cam_holes = [h for s in spec if s['name'] == '凸轮' for h in s['holes']]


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


def c_margin(pt):
    if not inside_poly(pt, cam_poly):
        return -1
    m = dist_poly(pt, cam_poly)
    for h in cam_holes:
        if abs(h['x'] + 47.2) < 0.5 and abs(h['y'] + 12.8) < 0.5:
            continue   # old C hole is re-drilled
        m = min(m, float(np.linalg.norm(pt - np.array([h['x'], h['y']]))) - h['r'])
    return m


D0 = math.degrees(B.wrap(B.ang(B.Q0 - B.K0) - B.THIGH0 - B.SHIN_REL0))
print('\nbaseline delta %.2f deg, rq %.2f' % (D0, B.R_Q))

# ---------- search buildable candidates ----------
# parametrize directly by Q and C, then lcq = |C-Q|
cands = []
for rq in np.arange(26, 34.01, 1.0):
    for qang in np.arange(150, 180.1, 2.0):
        a = math.radians(qang)
        Qpt = K0 + rq * np.array([math.cos(a), math.sin(a)])
        mq = q_margin(Qpt)
        if mq < 3.2:
            continue
        for rc in np.arange(26, 34.01, 1.0):
            for psi in np.arange(190, 198.1, 1.0):
                pa = math.radians(psi)
                Cpt = O1 + rc * np.array([math.cos(pa), math.sin(pa)])
                mc = c_margin(Cpt)
                if mc < 3.0:
                    continue
                lcq = float(np.linalg.norm(Cpt - Qpt))
                # delta: Q angle relative to shin frame at design pose
                delta = math.degrees(B.wrap(B.ang(Qpt - K0) - B.THIGH0 - B.SHIN_REL0))
                cands.append((rq, qang, mq, rc, psi, mc, lcq, delta, Qpt, Cpt))
print('buildable (Q,C) combos:', len(cands))

# dedupe by (rq,qang,rc,psi) already unique. Evaluate kinematics
res = []
for rq, qang, mq, rc, psi, mc, lcq, delta, Qpt, Cpt in cands:
    try:
        m = K.Knee(rq=rq, delta=delta, rc=rc, lcq=lcq)
    except Exception:
        continue
    # require C lands near target C (branch selection)
    if np.linalg.norm(m.c0 - Cpt) > 2.0:
        continue
    stats = []
    for h, c in ((-20, 0), (-10, 0), (0, 0), (10, 0), (20, 0), (-20, 20), (0, 20), (20, -20), (-10, -20), (10, 20)):
        s = m.static(h, c)
        if s:
            stats.append(s)
    if len(stats) < 6:
        continue
    tauc = max(abs(s['tau_c']) for s in stats)
    tauh = max(abs(s['tau_h']) for s in stats)
    sv = min(s['sv_min'] for s in stats)
    # usable range at hip 0
    u = m.usable(0, cmax=80, step=2, mu_c_floor=25)
    span = 0.0
    if u:
        rows = u['rows']
        betas = [math.degrees(r['beta']) for r in rows]
        span = max(betas) - min(betas)
    res.append(dict(rq=rq, qang=qang, mq=mq, rc=rc, psi=psi, mc=mc, lcq=lcq, delta=delta,
                    tauc=tauc, tauh=tauh, sv=sv, span=span,
                    qx=float(Qpt[0]), qy=float(Qpt[1]), cx=float(Cpt[0]), cy=float(Cpt[1])))
print('evaluated:', len(res))
if res:
    for r in res:
        r['score'] = (r['tauc'] / 500) * 2.0 + 60 / max(r['span'], 1) + 30 / max(r['sv'], 1)
    res.sort(key=lambda x: x['score'])
    for r in res[:15]:
        print('S%.2f rq%.0f qang%.0f rc%.0f psi%.0f L%.1f | mq%.1f mc%.1f tauC%.0f tauH%.0f sv%.0f span%.0f'
              % (r['score'], r['rq'], r['qang'], r['rc'], r['psi'], r['lcq'], r['mq'], r['mc'],
                 r['tauc'], r['tauh'], r['sv'], r['span']))
    json.dump(res, open(r'D:\MyProg\DOGBOT\analysis\buildable_knee_v8.json', 'w'), ensure_ascii=False, indent=1)
