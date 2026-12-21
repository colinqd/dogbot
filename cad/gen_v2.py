"""Generate V2 parts (local frames) and a VBScript that builds them natively in SolidWorks."""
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
    seen.add(key)
    parts.setdefault(nm, (geo, T))

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}

C_NEW = np.array([-38.29, -5.18])     # = existing servo-horn pin (凸轮 removed)
Q = np.array([-18.09, -68.15])
Z_LO, Z_HI = 17.35, 23.35             # sit on top of the 6 mm servo horn (11.1..17.1)

def stadium(p1, p2, r, n=40):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    a0 = math.atan2(u[0], -u[1])  # normal direction angle
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = []
    for i in range(n + 1):
        a = a0 - math.pi * i / n
        pts.append(p2 + r * np.array([math.cos(a), math.sin(a)]))
    for i in range(n + 1):
        a = a0 + math.pi - math.pi * i / n
        pts.append(p1 + r * np.array([math.cos(a), math.sin(a)]))
    return np.array(pts)

def to_local(poly, T):
    R = T[:3, :3]; t = T[:3, 3]
    P = np.column_stack([poly[:, 0], poly[:, 1], np.zeros(len(poly))])
    return (P - t) @ R

def holes_local(holes, T):
    R = T[:3, :3]; t = T[:3, 3]
    out = []
    for (x, y, r) in holes:
        p = R.T @ (np.array([x, y, 0.0]) - t)
        out.append((float(p[0]), float(p[1]), float(r)))
    return out

def part_from_outline(nm, poly_world, hole_world, zlo, zhi):
    geo, T = parts[nm]
    return dict(name=nm + '_V2', poly=to_local(np.array(poly_world, float), T),
                holes=holes_local(hole_world, T),
                z0=float(zlo - T[2, 3]), z1=float(zhi - T[2, 3]))

OUT = []
# 1) new coupler: stadium C->Q, radius 9, 6 mm thick, above the horn
OUT.append(part_from_outline('大腿肌', stadium(C_NEW, Q, 9.0),
                             [(C_NEW[0], C_NEW[1], 3.6), (Q[0], Q[1], 5.0)], Z_LO, Z_HI))

# 2) shin 小腿骨: original outline + bearing seats (6900ZZ: phi22 x 6, 6800ZZ: phi19 x 5)
def add_bearing(nm, seats):
    geo, T = parts[nm]
    p = spec[nm]
    poly = np.array(p['outline'], float)
    holes = [(h['x'], h['y'], h['r']) for h in p['holes']]
    return part_from_outline(nm, poly, holes, p['z0'], p['z1']), seats

if __name__ == '__main__':
    for o in OUT:
        print('%-10s pts=%3d holes=%d z=%.2f..%.2f' % (o['name'], len(o['poly']), len(o['holes']), o['z0'], o['z1']))

    def varr(a):
        return ','.join('%.5f' % v for v in a)
    L = []
    A = L.append
    A('Option Explicit')
    A('On Error Resume Next')
    A('Dim fso, logf')
    A('Set fso = CreateObject("Scripting.FileSystemObject")')
    A('Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 2, True)')
    A('Sub L(s)')
    A('  logf.WriteLine Now & "  " & s : logf.Close')
    A('  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 8, True)')
    A('End Sub')
    A('Dim sw, doc, skm, fm, fe, mp')
    A('Set sw = GetObject("", "SldWorks.Application")')
    A('If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")')
    A('Err.Clear')
    A('L "app " & sw.RevisionNumber')
    A('Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"')
    A('L "folder=" & fso.FolderExists("D:\\MyProg\\DOGBOT\\cad\\优化版")')
    A('')
    for o in OUT:
        A('L "--- ' + o['name'] + ' ---"')
        A('Set doc = sw.NewDocument(tmpl, 0, 0, 0)')
        A('If doc Is Nothing Then')
        A('  L "newdoc fail " & Err.Number & " " & Err.Description')
        A('  WScript.Quit 1')
        A('End If')
        A('Set skm = doc.SketchManager')
        A('Set fm = doc.FeatureManager')
        A('skm.InsertSketch True')
        poly = o['poly']
        for i in range(len(poly)):
            x1, y1 = poly[i][0], poly[i][1]
            x2, y2 = poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1]
            if abs(x1 - x2) < 1e-7 and abs(y1 - y2) < 1e-7:
                continue
            A('skm.CreateLine %s,0' % varr([x1 / 1000, y1 / 1000, x2 / 1000, y2 / 1000]))
        for (hx, hy, hr) in o['holes']:
            A('skm.CreateCircle %s,0' % varr([hx / 1000, hy / 1000, (hx + hr) / 1000, hy / 1000]))
        A('L "sketch segs=" & doc.SketchManager.ActiveSketch.GetSketchSegments().Count')
        A('skm.InsertSketch True')
        th = (o['z1'] - o['z0']) / 1000.0
        A('Set fe = fm.FeatureExtrusion2(True, False, False, 3, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, %.5f, 0, False)' % (th, th, o['z0'] / 1000.0))
        A('L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number & " " & Err.Description')
        A('Err.Clear')
        A('doc.EditRebuild3')
        A('Set mp = doc.Extension.CreateMassProperty')
        A('L "vol mm3=" & Round(mp.Volume * 1000000000, 2)')
        A('Dim ok : ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\' + o['name'] + '.SLDPRT", 0, 2)')
        A('L "save=" & ok & " err=" & Err.Number')
        A('Err.Clear')
        A('sw.CloseDoc doc.GetTitle()')
        A('')
    A('L "ALL DONE"')
    txt = '\r\n'.join(L) + '\r\n'
    # VBScript: UTF-16 so Chinese paths survive
    open(r'D:\MyProg\DOGBOT\cad\build_v2.vbs', 'w', encoding='utf-16').write(txt)
    print('wrote build_v2.vbs')
