"""V26 parts: 小腿骨_V26 (new Q hole), 大腿肌_V26 (curved coupler, Lcq=72.04), 凸轮_V26 (new C pin hole)."""
import os, json, math
import numpy as np

CAD = r'D:\MyProg\DOGBOT\cad'
NEW = os.path.join(CAD, '优化版')
BS = chr(92)


def esc(p):
    return p.replace(BS, BS + BS)


spec = {p['name']: p for p in json.load(open(os.path.join(CAD, 'spec_raw.json'), encoding='utf-8'))}
H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
th0 = -70.11; beta0 = 34.0; alpha_KS = 156.665; rKS = 12.924
rc = 22.02; psi_C = 182.09; rq = 33.64; alpha_Q = 208.33
Lt, Ls, Ltoe = 60.0, 55.0, 68.0


def u(d):
    return np.array([math.cos(math.radians(d)), math.sin(math.radians(d))])


K = H + Lt * u(th0)
A = K + Ls * u(th0 + beta0)
Q = K + rq * u(th0 + beta0 + alpha_Q)
C = O1 + rc * u(psi_C)
S = K + rKS * u(th0 + alpha_KS)
F = A + rKS * u(th0 + alpha_KS)
TOE = A + Ltoe * u(th0 + alpha_KS - 180)
Lcq = float(np.linalg.norm(C - Q))
K_ORIG = np.array([1.90, -83.17]); A_ORIG = np.array([45.86, -116.22])
th0o = math.degrees(math.atan2(K_ORIG[1] - H[1], K_ORIG[0] - H[0]))
shino = math.degrees(math.atan2(A_ORIG[1] - K_ORIG[1], A_ORIG[0] - K_ORIG[0]))
DTH = th0 - th0o
DSH = (th0 + beta0) - shino
DFT = DTH


def R2(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


Qp = K_ORIG + R2(-DSH) @ (Q - K)
print('K', K.round(2), 'A', A.round(2), 'Q', Q.round(2), 'C', C.round(2))
print('S', S.round(2), 'F', F.round(2), 'TOE', TOE.round(2))
print('Lcq %.2f DTH %.3f DSH %.3f DFT %.3f Qpart %s' % (Lcq, DTH, DSH, DFT, Qp.round(2)))
json.dump(dict(K=K.tolist(), A=A.tolist(), Q=Q.tolist(), C=C.tolist(), S=S.tolist(), F=F.tolist(),
               TOE=TOE.tolist(), Lcq=Lcq, DTH=DTH, DSH=DSH, DFT=DFT, Qp=Qp.tolist(),
               th0=th0, beta0=beta0),
          open(os.path.join(CAD, 'v26_params.json'), 'w'), indent=1)


def inside(pt, poly):
    x, y = pt; c = False; n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % n]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def clear(pt, poly):
    b = 1e9
    for i in range(len(poly)):
        a, c = poly[i], poly[(i + 1) % len(poly)]
        ab = c - a; L2 = ab @ ab
        tt = 0 if L2 < 1e-12 else max(0, min(1, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b


def capsule(p1, p2, r, n=10):
    p1 = np.asarray(p1, float); p2 = np.asarray(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); uu = d / L; nrm = np.array([-uu[1], uu[0]])
    pts = []
    for k in range(n + 1):
        a = math.pi * k / n
        pts.append(p1 + r * (uu * math.cos(a) + nrm * math.sin(a)))
    for k in range(n + 1):
        a = math.pi + math.pi * k / n
        pts.append(p2 + r * (uu * math.cos(a) + nrm * math.sin(a)))
    return np.array(pts)


def gen_poly(name, poly, t, z0, holes, bars=()):
    eyes = []
    for (x, y, r) in holes:
        pt = np.array([x, y])
        re = max(r + 4.0, 7.0)
        d = clear(pt, poly)
        if not inside(pt, poly):
            eyes.append((x, y, d + 3.0))
        elif d < re - 0.05:
            eyes.append((x, y, re))
    lf = esc(os.path.join(CAD, 'b_%s.log' % name)); out = esc(os.path.join(NEW, name + '.SLDPRT'))
    fmt = lambda v: '%.5f' % v
    Z = fmt(z0 / 1000.0); tz = '%.5f' % (t / 1000.0)
    L = ['Option Explicit', 'On Error Resume Next', 'Dim fso, logf',
         'Set fso = CreateObject("Scripting.FileSystemObject")',
         'Set logf = fso.OpenTextFile("%s", 2, True)' % lf,
         'Sub L(s)', '  logf.WriteLine s : logf.Close',
         '  Set logf = fso.OpenTextFile("%s", 8, True)' % lf, 'End Sub',
         'Dim sw, doc, skm, fm, fe, fc, mp, ok', 'Set sw = CreateObject("SldWorks.Application")',
         'sw.Visible = True', 'Err.Clear',
         'Dim tmpl : tmpl = "C:\\\\ProgramData\\\\SOLIDWORKS\\\\SOLIDWORKS 2026\\\\templates\\\\gb_part.prtdot"',
         'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
         'If doc Is Nothing Then WScript.Quit 1',
         'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
         'skm.Insert3DSketch True', 'skm.AddToDB = True']
    for i in range(len(poly)):
        p1 = poly[i]; p2 = poly[(i + 1) % len(poly)]
        if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
            continue
        L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z,
                                                       fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
    L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
          'L "extrude=" & (Not (fe Is Nothing))', 'Err.Clear']
    for (ex, ey, er) in eyes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(ex / 1000), fmt(ey / 1000), Z, fmt((ex + er) / 1000), fmt(ey / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
              'L "eye=" & (Not (fe Is Nothing))', 'Err.Clear']
    for bar in bars:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
        nb = len(bar)
        for i in range(nb):
            p1 = bar[i]; p2 = bar[(i + 1) % nb]
            L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z,
                                                           fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
        L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
              'L "bar=" & (Not (fe Is Nothing))', 'Err.Clear']
    for (x, y, r) in holes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(x / 1000), fmt(y / 1000), Z, fmt((x + r) / 1000), fmt(y / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.012, 0.012, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
              'L "cut=" & (Not (fc Is Nothing))', 'Err.Clear']
    L += ['doc.EditRebuild3', 'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)',
          'ok = doc.SaveAs3("%s", 0, 2)' % out, 'L "saved=" & fso.FileExists("%s")' % out, 'L "END"']
    open(os.path.join(CAD, 'bld_%s.vbs' % name), 'w', encoding='utf-16').write('\r\n'.join(L))
    print('gen', name, 'eyes', len(eyes), 'holes', len(holes))


SH = np.array(spec['小腿骨']['outline'], float)
gen_poly('小腿骨_V26', SH, 8.0, 24.6, [(1.90, -83.20, 4.5), (45.90, -116.20, 4.5), (Qp[0], Qp[1], 4.5)])


# ---------- 大腿肌_V26: curved rod C-Q, sagitta 3.5 outward, eyes r6.5, holes 4.8 ----------
def gen_curved(name, C0, Q0, e, w, eye, t, z0):
    C0 = np.asarray(C0, float); Q0 = np.asarray(Q0, float)
    d = Q0 - C0; Lc = np.linalg.norm(d); uu = d / Lc; n1 = np.array([-uu[1], uu[0]])
    M = (C0 + Q0) / 2
    R = (Lc * Lc / 4 + e * e) / (2 * e)
    O = M + (R - e) * n1
    aC = math.atan2(C0[1] - O[1], C0[0] - O[0]); aQ = math.atan2(Q0[1] - O[1], Q0[0] - O[0])

    def P(center, rad, ang):
        return center + rad * np.array([math.cos(ang), math.sin(ang)])

    def dir_for(center, rad, a1, a2, target):
        ccw = (a2 - a1) % (2 * math.pi); mid = a1 + ccw / 2
        p = P(center, rad, mid)
        cw = a1 - ((a1 - a2) % (2 * math.pi)) / 2
        return (1 if np.linalg.norm(p - target) <= np.linalg.norm(P(center, rad, cw) - target) else -1)

    tgt = M - e * n1
    Cout = P(O, R + w, aC); Cin = P(O, R - w, aC); Qout = P(O, R + w, aQ); Qin = P(O, R - w, aQ)
    arcs = [
        (O, R + w, Cout, Qout, dir_for(O, R + w, aC, aQ, tgt)),
        (Q0, w, Qout, Qin, dir_for(Q0, w, math.atan2(Qout[1] - Q0[1], Qout[0] - Q0[0]), math.atan2(Qin[1] - Q0[1], Qin[0] - Q0[0]), Q0 + uu * 50)),
        (O, R - w, Qin, Cin, dir_for(O, R - w, aQ, aC, tgt)),
        (C0, w, Cin, Cout, dir_for(C0, w, math.atan2(Cin[1] - C0[1], Cin[0] - C0[0]), math.atan2(Cout[1] - C0[1], Cout[0] - C0[0]), C0 - uu * 50)),
    ]

    def fmt(p, z):
        return '%.5f, %.5f, %.5f' % (p[0] / 1000, p[1] / 1000, z / 1000)

    def arc(c, r, p1, p2, dr):
        if dr == -1:
            p1, p2 = p2, p1
        return 'skm.CreateArc %s, %s, %s, 1' % (fmt(c, z0), fmt(p1, z0), fmt(p2, z0))

    lf = esc(os.path.join(CAD, 'b_%s.log' % name)); out = esc(os.path.join(NEW, name + '.SLDPRT'))
    V = ['Option Explicit', 'On Error Resume Next', 'Dim fso, logf',
         'Set fso = CreateObject("Scripting.FileSystemObject")',
         'Set logf = fso.OpenTextFile("%s", 2, True)' % lf,
         'Sub L(s)', '  logf.WriteLine s : logf.Close',
         '  Set logf = fso.OpenTextFile("%s", 8, True)' % lf, 'End Sub',
         'Dim sw, doc, skm, fm, fc, fe, mp, ok', 'Set sw = CreateObject("SldWorks.Application")',
         'sw.Visible = True', 'Err.Clear',
         'Dim tmpl : tmpl = "C:\\\\ProgramData\\\\SOLIDWORKS\\\\SOLIDWORKS 2026\\\\templates\\\\gb_part.prtdot"',
         'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
         'If doc Is Nothing Then WScript.Quit 1',
         'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager', 'Err.Clear',
         'skm.Insert3DSketch True', 'skm.AddToDB = True']
    for (c, r, p1, p2, dr) in arcs:
        V.append(arc(c, r, p1, p2, dr))
    V += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (t / 1000, t / 1000),
          'L "body=" & (Not (fe Is Nothing))']
    for c in (C0, Q0):
        V += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s, %s' % (fmt(c, z0), fmt(c + np.array([eye, 0]), z0)),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (t / 1000, t / 1000),
              'L "eye=" & (Not (fe Is Nothing))']
    for c in (C0, Q0):
        V += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s, %s' % (fmt(c, z0 + t), fmt(c + np.array([2.4, 0]), z0 + t)),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.006, 0.006, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
              'L "hole=" & (Not (fc Is Nothing))']
    V += ['doc.EditRebuild3', 'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)',
          'ok = doc.SaveAs3("%s", 0, 2)' % out, 'L "saved=" & fso.FileExists("%s")' % out, 'L "END"']
    open(os.path.join(CAD, 'bld_%s.vbs' % name), 'w', encoding='utf-16').write('\r\n'.join(V))
    print('gen', name, 'R=%.2f' % R)


gen_curved('大腿肌_V26', C, Q, 3.5, 4.5, 6.5, 4.0, 32.6)

# ---------- 凸轮_V26: copy 凸轮.SLDPRT + new pin hole at C ----------
lf = esc(os.path.join(CAD, 'b_凸轮_V26.log'))
src = esc(os.path.join(CAD, '狐狸_V2', '凸轮.SLDPRT'))
out = esc(os.path.join(NEW, '凸轮_V26.SLDPRT'))
V = ['Option Explicit', 'On Error Resume Next', 'Dim fso, logf',
     'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("%s", 2, True)' % lf,
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("%s", 8, True)' % lf, 'End Sub',
     'Dim sw, doc, skm, fm, fe, fc, mp, ok, spec', 'Set sw = CreateObject("SldWorks.Application")',
     'sw.Visible = True', 'Err.Clear',
     'Set spec = sw.GetOpenDocSpec("%s")' % src, 'spec.Silent = True',
     'Set doc = sw.OpenDoc7(spec)', 'L "doc=" & (Not (doc Is Nothing))',
     'If doc Is Nothing Then WScript.Quit 1',
     'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager', 'Err.Clear',
     'skm.Insert3DSketch True', 'skm.AddToDB = True',
     'skm.CreateCircle %.5f, %.5f, 0.0116, %.5f, %.5f, 0.0116' % (C[0] / 1000, C[1] / 1000, (C[0] + 2.4) / 1000, C[1] / 1000),
     'skm.AddToDB = False', 'skm.Insert3DSketch True',
     'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.012, 0.012, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
     'L "cut=" & (Not (fc Is Nothing))', 'Err.Clear', 'doc.EditRebuild3',
     'Set mp = doc.Extension.CreateMassProperty', 'L "volume=" & Round(mp.Volume * 1000000000, 1)',
     'ok = doc.SaveAs3("%s", 0, 2)' % out, 'L "saved=" & fso.FileExists("%s")' % out, 'L "END"']
open(os.path.join(CAD, 'bld_凸轮_V26.vbs'), 'w', encoding='utf-16').write('\r\n'.join(V))
print('gen 凸轮_V26')
