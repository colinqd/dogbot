"""Coupler as ONE closed dumbbell polygon (two end bosses + narrow waist) + 2 holes."""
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

C = np.array([-47.21, -12.82]); Q = np.array([-24.00, -72.00])
R = 8.5      # end boss radius
W = 4.5      # waist half width
TH = 5.5

def to_local(poly, T):
    Rm = T[:3, :3]; t = T[:3, 3]
    P = np.asarray(poly, float)
    P = np.column_stack([P[:, 0], P[:, 1], np.zeros(len(P))])
    return (P - t) @ Rm

def hloc(holes, T):
    Rm = T[:3, :3]; t = T[:3, 3]
    return [(float((Rm.T @ (np.array([x, y, 0.0]) - t))[0]), float((Rm.T @ (np.array([x, y, 0.0]) - t))[1]), float(r))
            for (x, y, r) in holes]

def dumbbell(c1, c2, R, w, n=40):
    d = c2 - c1; L = np.linalg.norm(d); th = math.atan2(d[1], d[0])
    al = math.acos(w / R)
    nrm = np.array([-math.sin(th), math.cos(th)])
    pts = []
    # arc around c1 from th-al to th+al going the far way (through th+pi)
    a_start = th + al
    a_end = th - al + 2 * math.pi
    for i in range(n + 1):
        a = a_start + (a_end - a_start) * i / n
        pts.append(c1 + R * np.array([math.cos(a), math.sin(a)]))
    # straight to c2 side point at th+al
    p2 = c2 + R * np.array([math.cos(th + al), math.sin(th + al)])
    pts.append(p2)
    # arc around c2 from th+al to th-al going through th+pi
    a_start = th + al
    a_end = th - al + 2 * math.pi
    for i in range(n + 1):
        a = a_start + (a_end - a_start) * i / n
        pts.append(c2 + R * np.array([math.cos(a), math.sin(a)]))
    # close back to the first point of c1 arc
    pts.append(c1 + R * np.array([math.cos(th - al + 2 * math.pi), math.sin(th - al + 2 * math.pi)]))
    return np.array(pts)

poly = dumbbell(C, Q, R, W)
x, y = poly[:, 0], poly[:, 1]
A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
print('dumbbell area %.1f  -> volume %.0f mm3  (expect ~%.0f)' % (A, A * TH, A * TH))
print('bbox', np.round(poly.min(0), 2), np.round(poly.max(0), 2))

geo, T = parts['大腿肌']
zl0 = 14.6 - T[2, 3]; zl1 = 20.1 - T[2, 3]
print('local z', round(zl0, 2), round(zl1, 2))

fmt = lambda v: '%.5f' % v
Z = fmt(zl0 / 1000.0)
th = (zl1 - zl0) / 1000.0
L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_coupler.log", 2, True)',
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_coupler.log", 8, True)', 'End Sub',
     'Dim sw, doc, skm, fm, fe, mp, ok',
     'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
     'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
     'Set doc = sw.NewDocument(tmpl, 0, 0, 0)',
     'L "doc=" & (Not (doc Is Nothing))',
     'Set skm = doc.SketchManager',
     'Set fm = doc.FeatureManager',
     'skm.Insert3DSketch True', 'skm.AddToDB = True']
loc = to_local(poly, T)
for i in range(len(loc)):
    p1 = loc[i]; p2 = loc[(i + 1) % len(loc)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
for (hx, hy, hr) in hloc([(C[0], C[1], 3.6), (Q[0], Q[1], 5.0)], T):
    L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z, fmt((hx + hr) / 1000), fmt(hy / 1000), Z))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (th, th),
      'L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number',
      'Err.Clear', 'doc.EditRebuild3',
      'Set mp = doc.Extension.CreateMassProperty',
      'L "volume=" & Round(mp.Volume * 1000000000, 1)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\大腿肌_V3.SLDPRT", 0, 2)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\大腿肌_V3.STL", 0, 2)',
      'L "saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\优化版\\大腿肌_V3.SLDPRT")',
      'L "END"']
open(r'D:\MyProg\DOGBOT\cad\build_coupler2.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_coupler2.vbs')
