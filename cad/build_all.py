"""Rebuild every plate part in ASSEMBLY coordinates (raster silhouette + hole rings + holes)."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from outline_fix2 import part_loops2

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
E_NEW = (-24.0, -72.0)

def trace(G, gx, gy):
    ny, nx = G.shape
    start = None
    for j in range(ny):
        idx = np.flatnonzero(G[j])
        if len(idx):
            start = (j, idx[0]); break
    neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
    contour = [start]; cur = start; prev_dir = 6
    for _ in range(900000):
        for k in range(8):
            dd = (prev_dir + k) % 8
            nb = (cur[0] + neigh[dd][0], cur[1] + neigh[dd][1])
            if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
                cur = nb; prev_dir = (dd + 5) % 8; break
        else:
            break
        if cur == start and len(contour) > 10:
            break
        contour.append(cur)
    return np.array([[gx[i], gy[j]] for (j, i) in contour])

def rdp(p, eps):
    keep = np.zeros(len(p), bool); keep[0] = keep[-1] = True
    st = [(0, len(p) - 1)]
    while st:
        i, j = st.pop()
        a, b = p[i], p[j]
        ab = b - a; L = np.linalg.norm(ab)
        best, bi = -1, -1
        for k in range(i + 1, j):
            dd = abs(ab[0] * (p[k][1] - a[1]) - ab[1] * (p[k][0] - a[0])) / L if L > 1e-12 else np.linalg.norm(p[k] - a)
            if dd > best:
                best, bi = dd, k
        if best > eps:
            keep[bi] = True
            st += [(i, bi), (bi, j)]
    return p[keep]

def build_spec(nm, extra_holes=(), ring=3.0, grid=0.12):
    geo, T = parts[nm]
    R, t = T[:3, :3], T[:3, 3]
    all_loops = [lp @ R.T + t for lp in part_loops2(geo)]
    big = max(all_loops, key=area)
    loops = [big]
    holes = [(h['x'], h['y'], max(h['r'], 1.2)) for h in spec[nm]['holes'] if h['r'] > 0.3]
    holes += list(extra_holes)
    def _dist(pt, poly):
        b = 1e9
        for i in range(len(poly)):
            a, c = poly[i], poly[(i + 1) % len(poly)]
            ab = c - a; L2 = ab @ ab
            tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
            b = min(b, np.linalg.norm(pt - (a + tt * ab)))
        return b
    holes = [(x, y, r) for (x, y, r) in holes if _dist(np.array([x, y]), big[:, :2]) > r + 1.2]
    allp = np.vstack([lp[:, :2] for lp in loops] + [[h[0], h[1]] for h in holes])
    lo = allp.min(0) - 2; hi = allp.max(0) + 2
    gx = np.arange(lo[0], hi[0] + grid, grid); gy = np.arange(lo[1], hi[1] + grid, grid)
    X, Y = np.meshgrid(gx, gy)
    G = np.zeros(X.shape, bool)
    for lp in loops:
        P = lp[:, :2]
        ins = np.zeros(X.shape, bool)
        for i in range(len(P)):
            x1, y1 = P[i]; x2, y2 = P[(i + 1) % len(P)]
            if y1 == y2:
                continue
            cond = ((y1 > Y) != (y2 > Y))
            xin = (x2 - x1) * (Y - y1) / (y2 - y1) + x1
            ins ^= (cond & (X < xin))
        G |= ins
    for (hx, hy, hr) in holes:
        G |= ((X - hx) ** 2 + (Y - hy) ** 2) <= (hr + ring) ** 2
    if not G.any():
        return None
    pts = trace(G, gx, gy)
    p = rdp(pts, 0.12)
    return p, holes

def area(l):
    x, y = l[:, 0], l[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

OUT = {}
JOBS = []
for nm in ('凸轮', '大腿骨', '脚', '小腿肌'):
    r = build_spec(nm)
    if r is None:
        print(nm, 'FAILED'); continue
    poly, holes = r
    z0, z1 = spec[nm]['z0'], spec[nm]['z1']
    JOBS.append(dict(file=nm + '_asm', poly=poly, holes=holes, z0=z0, z1=z1))
    print('%-6s pts=%3d holes=%2d area=%7.1f z=%.1f..%.1f vol~%.0f' %
          (nm, len(poly), len(holes), area(poly), z0, z1, area(poly) * (z1 - z0)))

# shin V2 in assembly coords
shin_poly = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly3.json')), float)
shin_holes = [tuple(h) for h in json.load(open(r'D:\MyProg\DOGBOT\cad\shin_holes.json'))]
JOBS.append(dict(file='小腿骨_V2_asm', poly=shin_poly, holes=shin_holes,
                 z0=spec['小腿骨']['z0'], z1=spec['小腿骨']['z1']))
# coupler V3 in assembly coords
C = np.array([-47.21, -12.82]); Q = np.array([-24.0, -72.0])
cp = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\coupler_poly.json')), float)
JOBS.append(dict(file='大腿肌_V3_asm', poly=cp, holes=[(C[0], C[1], 3.6), (Q[0], Q[1], 5.0)],
                 z0=14.6, z1=20.1))

fmt = lambda v: '%.5f' % v
for j in JOBS:
    zl0, zl1 = j['z0'], j['z1']
    th = (zl1 - zl0) / 1000.0
    Z = fmt(zl0 / 1000.0)
    L = ['Option Explicit', 'On Error Resume Next',
         'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
         'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_%s.log", 2, True)' % j['file'],
         'Sub L(s)', '  logf.WriteLine s : logf.Close',
         '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_%s.log", 8, True)' % j['file'], 'End Sub',
         'Dim sw, doc, skm, fm, fe, mp, ok',
         'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
         'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
         'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
         'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
         'skm.Insert3DSketch True', 'skm.AddToDB = True']
    poly = j['poly']
    for i in range(len(poly)):
        p1 = poly[i]; p2 = poly[(i + 1) % len(poly)]
        if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
            continue
        L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
    for (hx, hy, hr) in j['holes']:
        L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z, fmt((hx + hr) / 1000), fmt(hy / 1000), Z))
    L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (th, th),
          'L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number',
          'Err.Clear', 'doc.EditRebuild3',
          'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)',
          'ok = doc.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\装配\\%s.SLDPRT", 0, 2)' % j['file'],
          'L "saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\装配\\%s.SLDPRT")' % j['file'],
          'L "END"']
    open(r'D:\MyProg\DOGBOT\cad\bld_%s.vbs' % j['file'], 'w', encoding='utf-16').write('\r\n'.join(L))
    print('wrote', j['file'])
