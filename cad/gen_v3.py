"""Generate 小腿骨_V2 (extended horn + moved pin) and 大腿肌_V3 (67.3 mm coupler) in SolidWorks."""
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

C = np.array([-47.21, -12.82])       # cam pin (unchanged)
Q = np.array([-24.00, -76.00])       # new shin drive pin
HORN_BASE = np.array([-16.0, -66.0])  # inside the existing horn

def stadium(p1, p2, r, n=28):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]]); a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

def to_local(poly, T):
    R = T[:3, :3]; t = T[:3, 3]
    P = np.column_stack([np.asarray(poly)[:, 0], np.asarray(poly)[:, 1], np.zeros(len(np.asarray(poly)))])
    return (P - t) @ R

def hloc(holes, T):
    R = T[:3, :3]; t = T[:3, 3]
    out = []
    for (x, y, r) in holes:
        p = R.T @ (np.array([x, y, 0.0]) - t)
        out.append((float(p[0]), float(p[1]), float(r)))
    return out

JOBS = []
# ---------- shin ----------
geo, T = parts['小腿骨']
p = spec['小腿骨']
outline = np.array(p['outline'], float)
holes = [(h['x'], h['y'], h['r']) for h in p['holes']]
holes = [(x, y, r) for (x, y, r) in holes if r > 0.3]
holes = [(x, y, max(r, 2.4)) for (x, y, r) in holes]          # keep >= phi4.8
holes.append((Q[0], Q[1], 2.4))                               # new drive pin hole
holes = [(x, y, r) for (x, y, r) in holes if not (abs(x - (-18.09)) < 0.5 and abs(y - (-68.15)) < 0.5)]
lobe = stadium(HORN_BASE, Q, 9.0)
JOBS.append(dict(file='小腿骨_V2', z0=p['z0'], z1=p['z1'], T=T,
                 sketch=[('outline', to_local(outline, T), holes), ('lobe', to_local(lobe, T), [])]))
# ---------- coupler ----------
geo, T = parts['大腿肌']
pc = stadium(C, Q, 8.0)
JOBS.append(dict(file='大腿肌_V3', z0=14.6, z1=20.1, T=T,
                 sketch=[('coupler', to_local(pc, T), [(C[0], C[1], 3.6), (Q[0], Q[1], 5.0)])]))

for j in JOBS:
    j['local_holes'] = [hloc(h, j['T']) for (_, _, h) in j['sketch']]
    j['local_poly'] = [to_local(poly, j['T']) for (_, poly, _) in j['sketch']]
    j['zl0'] = float(j['z0'] - j['T'][2, 3]); j['zl1'] = float(j['z1'] - j['T'][2, 3])
    print(j['file'], 'z_local', round(j['zl0'], 2), round(j['zl1'], 2),
          'polys', [len(q) for q in j['local_poly']], 'holes', [len(h) for h in j['local_holes']])

fmt = lambda v: '%.5f' % v
L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v3.log", 2, True)',
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v3.log", 8, True)', 'End Sub',
     'Dim sw, doc, skm, fm, fe, mp, ok',
     'Set sw = GetObject("", "SldWorks.Application")',
     'If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")',
     'Err.Clear',
     'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
     '']
for j in JOBS:
    L.append('L "=== %s ==="' % j['file'])
    L.append('Set doc = sw.NewDocument(tmpl, 0, 0, 0)')
    L.append('If doc Is Nothing Then L "newdoc failed" : WScript.Quit 1')
    L.append('Set skm = doc.SketchManager')
    L.append('Set fm = doc.FeatureManager')
    for poly, holes in zip(j['local_poly'], j['local_holes']):
        Z = fmt(j['zl0'] / 1000.0)
        L.append('skm.Insert3DSketch True')
        L.append('skm.AddToDB = True')
        for i in range(len(poly)):
            p1 = poly[i]; p2 = poly[(i + 1) % len(poly)]
            if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
                continue
            L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z,
                                                            fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
        for (hx, hy, hr) in holes:
            L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z,
                                                              fmt((hx + hr) / 1000), fmt(hy / 1000), Z))
        L.append('skm.AddToDB = False')
        L.append('skm.Insert3DSketch True')
        L.append('L "  sketch err=" & Err.Number')
        L.append('Err.Clear')
        th = (j['zl1'] - j['zl0']) / 1000.0
        L.append('Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (th, th))
        L.append('L "  extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number & " " & Err.Description')
        L.append('Err.Clear')
    L.append('doc.EditRebuild3')
    L.append('Set mp = doc.Extension.CreateMassProperty')
    L.append('L "  volume mm3=" & Round(mp.Volume * 1000000000, 1)')
    L.append('ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\%s.SLDPRT", 0, 2)' % j['file'])
    L.append('ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\%s.STL", 0, 2)' % j['file'])
    L.append('L "  saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\优化版\\%s.SLDPRT")' % j['file'])
    L.append('sw.CloseDoc doc.GetTitle()')
    L.append('')
L.append('L "ALL DONE"')
open(r'D:\MyProg\DOGBOT\cad\build_v3.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_v3.vbs')
