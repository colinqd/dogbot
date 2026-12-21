"""Shin V2: outline, 3 through holes, F/G counterbores and a checked 8 mm-wide slot with 14 mm end-centre span."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, geom_rep.get(rep), T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
seen = set(); parts = {}
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo or 'Servo' in nm:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.setdefault(nm, (geo, T))

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
poly = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly5.json')), float)
T = parts['小腿骨'][1]
R = T[:3, :3]; t = T[:3, 3]
P = np.column_stack([poly[:, 0], poly[:, 1], np.zeros(len(poly))])
loc = (P - t) @ R
F = np.array([1.90, -83.17]); G = np.array([45.86, -116.22])
holes = [(G[0], G[1], 2.4), (F[0], F[1], 2.4), (-24.00, -72.00, 2.4)]
H = []
for (x, y, r) in holes:
    q = R.T @ (np.array([x, y, 0.0]) - t)
    H.append((float(q[0]), float(q[1]), r))

# ---- slot placement in PART coordinates; F/G have R7.5 counterbores ----
def to_local(x, y):
    q = R.T @ (np.array([x, y, 0.0]) - t)
    return q[:2]

F, G, E = to_local(*F), to_local(*G), to_local(-24.00, -72.00)
LO = loc[:, :2]

def inside(pt):
    x, y = pt
    c = False
    for i in range(len(LO)):
        x1, y1 = LO[i]; x2, y2 = LO[(i + 1) % len(LO)]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c

def clearance(pt):
    b = 1e9
    for i in range(len(LO)):
        a, c = LO[i], LO[(i + 1) % len(LO)]
        ab = c - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b

def segdist(pt, a, b):
    ab = b - a
    tt = max(0.0, min(1.0, (pt - a) @ ab / (ab @ ab)))
    return np.linalg.norm(pt - (a + tt * ab))

u = G - F; Lfg = np.linalg.norm(u); u = u / Lfg
nn = np.array([-u[1], u[0]])
best = None
for r in (4.0, 3.5, 3.0, 2.5):
    for off in np.arange(-10, 10.1, 0.5):
        for span in (20.0, 18.0, 16.0, 14.0, 12.0, 10.0):
            for c0 in np.arange(0.10, 0.95, 0.01):
                mid = F + u * (Lfg * c0) + nn * off
                a = mid - u * (span / 2); b = mid + u * (span / 2)
                if not (inside(a) and inside(b) and inside(mid)):
                    continue
                if min(clearance(a), clearance(b), clearance(mid)) < r + 1.5:
                    continue
                # Surface-to-surface web >=1 mm: F/G R7.5 counterbore, E R2.4 hole +1 mm.
                if min(segdist(F, a, b) - 7.5, segdist(G, a, b) - 7.5,
                       segdist(E, a, b) - 3.4) < r + 1.0:
                    continue
                best = (r, a, b)
                break
            if best:
                break
        if best:
            break
    if best:
        break
if best is None:
    print('no room for a slot'); sys.exit(1)
sr, sa, sb = best
print('slot r=%.1f  from local (%.2f,%.2f) to (%.2f,%.2f)' % (sr, sa[0], sa[1], sb[0], sb[1]))

zl0 = spec['小腿骨']['z0'] - t[2]; zl1 = spec['小腿骨']['z1'] - t[2]
th = (zl1 - zl0) / 1000.0
Z0 = '%.5f' % (zl0 / 1000.0); Z1 = '%.5f' % (zl1 / 1000.0)
fmt = lambda v: '%.5f' % v
cb = [(float(F[0]), float(F[1])), (float(G[0]), float(G[1]))]
print('counterbores at', [(round(a, 1), round(b, 1)) for a, b in cb])

CUT = "Set fc = fm.FeatureCut(False, False, %s, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, False, True, True)"

L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_shin.log", 2, True)',
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_shin.log", 8, True)', 'End Sub',
     'Dim sw, doc, skm, fm, fe, fc, mp, ok',
     'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
     'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
     'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
     'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
     'skm.Insert3DSketch True', 'skm.AddToDB = True']
for i in range(len(loc)):
    p1 = loc[i]; p2 = loc[(i + 1) % len(loc)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z0, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z0))
for (hx, hy, hr) in H:
    L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z0, fmt((hx + hr) / 1000), fmt(hy / 1000), Z0))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (th, th),
      'L "extrude=" & (Not (fe Is Nothing))',
      'If fe Is Nothing Then WScript.Quit 1',
      'Err.Clear']
# counterbores: bottom (z0, depth 2, +Z) and top (z1, depth 2, -Z)
for zz, flip in ((Z0, 'False'), (Z1, 'True')):
    L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
    for (hx, hy) in cb:
        L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), zz, fmt((hx + 7.5) / 1000), fmt(hy / 1000), zz))
    L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          CUT % (flip, 0.002, 0.002),
          'L "cb %s=" & (Not (fc Is Nothing))' % zz,
          'If fc Is Nothing Then WScript.Quit 1',
          'Err.Clear']
# closed stadium slot profile in the same PART coordinates
def stadium(p1, p2, r, n=24):
    d = p2 - p1
    u = d / np.linalg.norm(d)
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

slot = stadium(sa, sb, sr)
L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
for i in range(len(slot)):
    p1, p2 = slot[i], slot[(i + 1) % len(slot)]
    if np.linalg.norm(p2 - p1) < 1e-9:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z1, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z1))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('True', th * 1.5, th * 1.5),
      'L "lighten=" & (Not (fc Is Nothing))',
      'If fc Is Nothing Then WScript.Quit 1',
      'Err.Clear']
L += ['doc.EditRebuild3',
      'Set mp = doc.Extension.CreateMassProperty',
      'L "volume=" & Round(mp.Volume * 1000000000, 1)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.SLDPRT", 0, 2)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.STL", 0, 2)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.STEP", 0, 2)',
      'L "saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.SLDPRT")',
      'L "END"']
open(r'D:\MyProg\DOGBOT\cad\build_shin6.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_shin6.vbs')
