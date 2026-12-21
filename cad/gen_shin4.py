"""Final shin V2: outline + lightening slot (polygon) + 3 screw holes."""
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
poly = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly4.json')), float)
T = parts['小腿骨'][1]
R = T[:3, :3]; t = T[:3, 3]

def stadium(p1, p2, r, n=28):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]]); a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

slot = stadium((11.80, -94.70), (40.10, -105.70), 7.5)
holes = [(45.90, -116.20, 2.4), (1.90, -83.20, 2.4), (-24.00, -72.00, 2.4)]

def to_local(p2d):
    P = np.column_stack([p2d[:, 0], p2d[:, 1], np.zeros(len(p2d))])
    return (P - t) @ R

loc_out = to_local(poly)
loc_slot = to_local(slot)
H = []
for (x, y, r) in holes:
    q = R.T @ (np.array([x, y, 0.0]) - t)
    H.append((float(q[0]), float(q[1]), r))
zl0 = spec['小腿骨']['z0'] - t[2]; zl1 = spec['小腿骨']['z1'] - t[2]
th = (zl1 - zl0) / 1000.0
Z = '%.5f' % (zl0 / 1000.0)
fmt = lambda v: '%.5f' % v

def area2(l):
    x, y = l[:, 0], l[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
a_out = area2(loc_out); a_slot = area2(loc_slot)
a_holes = sum(math.pi * r * r for (_, _, r) in H)
print('outline %.1f  slot %.1f  holes %.1f  -> vol %.0f mm3' % (a_out, a_slot, a_holes, (a_out - a_slot - a_holes) * 12))

L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_shin.log", 2, True)',
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_shin.log", 8, True)', 'End Sub',
     'Dim sw, doc, skm, fm, fe, mp, ok',
     'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
     'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
     'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
     'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
     'skm.Insert3DSketch True', 'skm.AddToDB = True']
for loop in (loc_out,):
    for i in range(len(loop)):
        p1 = loop[i]; p2 = loop[(i + 1) % len(loop)]
        if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
            continue
        L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
for (hx, hy, hr) in H:
    L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z, fmt((hx + hr) / 1000), fmt(hy / 1000), Z))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (th, th),
      'L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number',
      'Err.Clear']
'Err.Clear', 'doc.EditRebuild3',
      'Set mp = doc.Extension.CreateMassProperty',
      'L "volume=" & Round(mp.Volume * 1000000000, 1)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.SLDPRT", 0, 2)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.STL", 0, 2)',
      'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.STEP", 0, 2)',
      'L "saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\优化版\\小腿骨_V2.SLDPRT")',
      'L "END"']
open(r'D:\MyProg\DOGBOT\cad\build_shin4.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_shin4.vbs')
