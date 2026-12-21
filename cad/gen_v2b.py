"""Build V2 parts in SolidWorks using 3D sketches (puts geometry at the correct local Z)."""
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

C_NEW = np.array([-38.29, -5.18])
Q = np.array([-18.09, -68.15])
Z_LO, Z_HI = 17.35, 22.35

def stadium(p1, p2, r, n=24):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

def to_local(poly, T):
    R = T[:3, :3]; t = T[:3, 3]
    P = np.column_stack([poly[:, 0], poly[:, 1], np.zeros(len(poly))])
    return (P - t) @ R

def holes_local(holes, T):
    R = T[:3, :3]; t = T[:3, 3]
    return [(float((R.T @ (np.array([x, y, 0.0]) - t))[0]), float((R.T @ (np.array([x, y, 0.0]) - t))[1]), float(r))
            for (x, y, r) in holes]

geo, T = parts['大腿肌']
poly = to_local(stadium(C_NEW, Q, 8.0), T)
holes = holes_local([(C_NEW[0], C_NEW[1], 3.6), (Q[0], Q[1], 5.0)], T)
z0 = Z_LO - T[2, 3]; z1 = Z_HI - T[2, 3]
print('local z', z0, z1, 'pts', len(poly))
print('local holes', [(round(h[0], 2), round(h[1], 2), h[2]) for h in holes])

fmt = lambda v: '%.5f' % v
L = []
A = L.append
A('Option Explicit')
A('On Error Resume Next')
A('Dim fso, logf')
A('Set fso = CreateObject("Scripting.FileSystemObject")')
A('Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 2, True)')
A('Sub L(s)')
A('  logf.WriteLine s : logf.Close')
A('  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 8, True)')
A('End Sub')
A('Dim sw, doc, skm, fm, fe, mp')
A('Set sw = GetObject("", "SldWorks.Application")')
A('If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")')
A('Err.Clear')
A('Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"')
A('Set doc = sw.NewDocument(tmpl, 0, 0, 0)')
A('L "newdoc " & (Not (doc Is Nothing)) & " err=" & Err.Number')
A('Set skm = doc.SketchManager')
A('Set fm = doc.FeatureManager')
A('skm.Insert3DSketch True')
A('skm.AddToDB = True')
Z = fmt(z0 / 1000)
for i in range(len(poly)):
    p1 = poly[i]; p2 = poly[(i + 1) % len(poly)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    A('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
for (hx, hy, hr) in holes:
    A('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z, fmt((hx + hr) / 1000), fmt(hy / 1000), Z))
A('skm.AddToDB = False')
A('skm.Insert3DSketch True')
A('L "sketch done err=" & Err.Number & " " & Err.Description')
A('Err.Clear')
A('Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)'
  % ((z1 - z0) / 1000, (z1 - z0) / 1000))
A('L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number & " " & Err.Description')
A('Err.Clear')
A('doc.EditRebuild3')
A('Set mp = doc.Extension.CreateMassProperty')
A('L "vol mm3=" & Round(mp.Volume * 1000000000, 2)')
A('Dim ok : ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\大腿肌_V2.SLDPRT", 0, 2)')
A('L "save=" & ok & " err=" & Err.Number & " exists=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\优化版\\大腿肌_V2.SLDPRT")')
A('L "END"')
open(r'D:\MyProg\DOGBOT\cad\build_v2.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_v2.vbs')

