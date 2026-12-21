"""Generate V2 part specs (local frames) and emit a VBScript that builds them in SolidWorks."""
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

spec = json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))
S = {p['name']: p for p in spec}

# ---------- design constants (world / assembly frame) ----------
C_NEW = np.array([-38.29, -5.18])       # crank pin = existing servo-horn pin
Q = np.array([-18.09, -68.15])
S_PIN = np.array([5.61, -68.64])
A = np.array([45.86, -116.22])
K = np.array([1.90, -83.17])
F_OLD = np.array([47.46, -104.33])
F_NEW = A + (A - K) / np.linalg.norm(A - K) * 0.0   # placeholder
F_NEW = A + (K - S_PIN) / np.linalg.norm(K - S_PIN) * -1.0  # A + (S-K)? keep explicit below
ground = np.linalg.norm(K - S_PIN)
F_NEW = A + (S_PIN - K) / ground * ground   # |AF| = |SK| = 15.04, direction A->F = K->S? no
# parallelogram: link FG (strut S-F) parallel & equal to shin? we need  S-K  (ground) == F-A (coupler)
F_NEW = A + (S_PIN - K) / ground * ground
F_NEW = A + (S_PIN - K)   # = A + (-3.71,-14.53) => |AF| = 15.04, direction parallel to S->K
print('F_NEW', np.round(F_NEW, 3), '|AF|', np.linalg.norm(F_NEW - A), 'ground', ground)

def stadium(p1, p2, r, n=36):
    """rounded bar (two end caps + tangent sides)."""
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = []
    # cap at p2 from +n to -n (through +u)
    for i in range(n + 1):
        a = a0 - math.pi * i / n
        pts.append(p2 + r * np.array([math.cos(a), math.sin(a)]))
    # cap at p1 from -n to +n (through -u)
    for i in range(n + 1):
        a = a0 + math.pi + math.pi * i / n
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
        v = np.array([x, y, 0.0]) - t
        p = R.T @ v
        out.append((round(float(p[0]), 3), round(float(p[1]), 3), float(r)))
    return out

def z_local(T, zw):
    return float(zw - T[2, 3])

OUT = []
# --- 1. new coupler 大腿肌 : C_NEW -> Q, 16 wide, 6 thick, at Z 17.3..23.3 (above the horn) ---
geo, T = parts['大腿肌']
poly = stadium(C_NEW, Q, 9.0)
holes = [(C_NEW[0], C_NEW[1], 3.6), (Q[0], Q[1], 5.0)]
OUT.append(dict(name='大腿肌_V2', poly=to_local(poly, T), holes=holes_local(holes, T),
                z0=z_local(T, 17.3), z1=z_local(T, 23.3), frame=T))

# --- 2. new strut 小腿肌 : S_PIN -> F_NEW, 14 wide, 4 thick ---
geo, T2 = parts['小腿肌']
poly2 = stadium(S_PIN, F_NEW, 7.0)
holes2 = [(S_PIN[0], S_PIN[1], 5.0), (F_NEW[0], F_NEW[1], 5.0)]
OUT.append(dict(name='小腿肌_V2', poly=to_local(poly2, T2), holes=holes_local(holes2, T2),
                z0=z_local(T2, 14.6), z1=z_local(T2, 18.6), frame=T2))

# --- 3. foot 脚 : original outline, F hole moved ---
geo, T3 = parts['脚']
p3 = S['脚']
poly3 = np.array(p3['outline'], float)
holes3 = []
for h in p3['holes']:
    x, y = h['x'], h['y']
    if abs(x - F_OLD[0]) < 0.4 and abs(y - F_OLD[1]) < 0.4:
        x, y = F_NEW
    holes3.append((x, y, h['r']))
OUT.append(dict(name='脚_V2', poly=to_local(poly3, T3), holes=holes_local(holes3, T3),
                z0=z_local(T3, p3['z0']), z1=z_local(T3, p3['z1']), frame=T3))

for o in OUT:
    print('%-10s pts=%3d holes=%d z=%.2f..%.2f' % (o['name'], len(o['poly']), len(o['holes']), o['z0'], o['z1']))

# ---------- emit VBScript ----------
def varr(a):
    return '(' + ','.join('%.4f' % v for v in a) + ')'

L = []
L.append('Option Explicit')
L.append('On Error Resume Next')
L.append('Dim fso, logf')
L.append('Set fso = CreateObject("Scripting.FileSystemObject")')
L.append('Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 2, True)')
L.append('Sub L(s)')
L.append('  logf.WriteLine Now & "  " & s')
L.append('  logf.Close')
L.append('  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\build_v2.log", 8, True)')
L.append('End Sub')
L.append('Dim sw, mock, doc, skm, fm, fe, mp, cnt, i, j')
L.append('Set sw = GetObject("", "SldWorks.Application")')
L.append('If Err.Number <> 0 Then Set sw = CreateObject("SldWorks.Application")')
L.append('Err.Clear')
L.append('sw.Visible = True')
L.append('L "app " & sw.RevisionNumber')
L.append('Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"')
L.append('If Not fso.FolderExists("D:\\MyProg\\DOGBOT\\cad\\优化版") Then fso.CreateFolder("D:\\MyProg\\DOGBOT\\cad\\优化版")')
L.append('')
for o in OUT:
    L.append('\' * 0 + 'L "--- %s ---"' % o['name'])
    L.append('Set doc = sw.NewDocument(tmpl, 0, 0, 0)')
    L.append('If doc Is Nothing Then L "newdoc fail" : WScript.Quit 1')
    L.append('Set skm = doc.SketchManager')
    L.append('Set fm = doc.FeatureManager')
    L.append('skm.InsertSketch True')
    L.append('Dim px, py')
    poly = o['poly']
    for i in range(len(poly)):
        x1, y1 = poly[i][0], poly[i][1]
        x2, y2 = poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1]
        L.append('skm.CreateLine %.5f,%.5f,0,%.5f,%.5f,0' % (x1 / 1000, y1 / 1000, x2 / 1000, y2 / 1000))
    for (hx, hy, hr) in o['holes']:
        L.append('skm.CreateCircle %.5f,%.5f,0,%.5f,%.5f,0' % (hx / 1000, hy / 1000, (hx + hr) / 1000, hy / 1000))
    L.append('skm.InsertSketch True')
    L.append('Set fe = fm.FeatureExtrusion2(True, False, False, 3, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, %.5f, 0, False)'
             % ((o['z1'] - o['z0']) / 1000, (o['z1'] - o['z0']) / 1000, o['z0'] / 1000))
    L.append('L "extrude " & (Not (fe Is Nothing)) & " err=" & Err.Number')
    L.append('Err.Clear')
    L.append('doc.EditRebuild3')
    L.append('Set mp = doc.Extension.CreateMassProperty')
    L.append('L "volume mm3=" & Round(mp.Volume * 1000000000, 2)')
    L.append('Dim ok : ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\优化版\\%s.SLDPRT", 0, 2)' % o['name'])
    L.append('L "save=" & ok & " err=" & Err.Number & " " & Err.Description')
    L.append('Err.Clear')
    L.append('sw.CloseDoc doc.GetTitle()')
    L.append('')
L.append('L "ALL DONE"')
open(r'D:\MyProg\DOGBOT\cad\build_v2.vbs', 'w', encoding='ascii', errors='replace').write('\n'.join(L))
print('\nwrote build_v2.vbs')
