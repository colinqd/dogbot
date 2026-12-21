"""V10 parts: clean bones (no clutter holes), double-shear cheeks, slim couplers, copper bushings."""
import json, math, os
import numpy as np

CAD = r'D:\MyProg\DOGBOT\cad'
OUTDIR = os.path.join(CAD, '优化版')
spec = {p['name']: p for p in json.load(open(os.path.join(CAD, 'spec_raw.json'), encoding='utf-8'))}

# design pose (opt_leg_v9_cfixed)
Q_PART = (-23.44, -79.73)      # shin part frame
S_PART = (3.63, -70.37)        # thigh part frame
F_PART = (47.59, -103.41)      # foot part frame
C_NEW = (-47.21, -12.82)       # cam pin unchanged (world, new pose)
Q_NEW = (-17.39, -75.59)       # world, new pose
S_NEW = (7.99, -68.37)
F_NEW = (48.82, -105.23)

# V10 Z bands
Z_SHIN = 7.1       # 12 mm  -> 7.1..19.1
Z_CHEEK = 4.1      # 3 mm   -> 4.1..7.1  (below shin, sandwiches shin at K / A)
Z_MAIN = 23.6      # 7 mm   -> 23.6..30.6 (above cam 11.6..23.6)
Z_COUP = 31.1      # 4 mm   -> 31.1..35.1 (above thigh/foot 30.6)
Z_CALF = 35.6      # 4 mm   -> 35.6..39.6 (adjacent to coupler 35.1)
Z_TOP = 39.7       # 3 mm   -> 39.7..42.7 (upper cheeks: double-shear for calf link at S/F)


def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % len(poly)]
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def clearance(pt, poly):
    b = 1e9
    for i in range(len(poly)):
        a, c = poly[i], poly[(i + 1) % len(poly)]
        ab = c - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b


def stadium(p1, p2, r, n=16):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; u = d / np.linalg.norm(d); nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)


def eye_of(h, poly):
    x, y, r = h
    re = max(r + 4.0, 7.0)
    return (x, y, re) if clearance(np.array([x, y]), poly) < re - 0.05 else None


TH = np.array(spec['大腿骨']['outline'], float)
FT = np.array(spec['脚']['outline'], float)
SH = np.array(spec['小腿骨']['outline'], float)

PARTS = {
    # ---- bones: only joint bores ----
    '小腿骨_V12': dict(poly=SH, t=16.5, z0=Z_SHIN,
                    holes=[(1.90, -83.20, 4.5), (45.90, -116.20, 4.5), (Q_PART[0], Q_PART[1], 4.5)]),
    '大腿骨_V12': dict(poly=TH, t=7.0, z0=Z_MAIN,
                    holes=[(-14.30, -25.40, 4.5), (1.90, -83.20, 2.4), (S_PART[0], S_PART[1], 4.5)]),
    '大腿骨颊_V12': dict(poly=TH, t=3.0, z0=Z_CHEEK,
                      holes=[(-14.30, -25.40, 2.4), (1.90, -83.20, 2.4)]),
    '脚_V12': dict(poly=FT, t=7.0, z0=Z_MAIN,
                holes=[(45.90, -116.20, 2.4), (F_PART[0], F_PART[1], 4.5)]),
    '脚颊_V12': dict(poly=FT, t=3.0, z0=Z_CHEEK,
                  holes=[(45.90, -116.20, 2.4)]),
    '大腿骨上颊_V12': dict(poly=TH, t=3.0, z0=Z_TOP,
                       holes=[(-14.30, -25.40, 2.4), (S_PART[0], S_PART[1], 2.4)]),
    '脚上颊_V12': dict(poly=FT, t=3.0, z0=Z_TOP,
                    holes=[(45.90, -116.20, 2.4), (F_PART[0], F_PART[1], 2.4)]),
    # ---- muscle rods: slim, 2 bores only ----
    '大腿肌_V12': dict(poly=stadium(C_NEW, Q_NEW, 6.0), t=4.0, z0=Z_COUP,
                    holes=[(C_NEW[0], C_NEW[1], 2.4), (Q_NEW[0], Q_NEW[1], 2.4)]),
    '小腿肌_V12': dict(poly=stadium(S_NEW, F_NEW, 6.0), t=4.0, z0=Z_CALF,
                    holes=[(S_NEW[0], S_NEW[1], 2.4), (F_NEW[0], F_NEW[1], 2.4)]),
}


def fmt(v): return '%.5f' % v


def gen(name, cfg):
    poly = cfg['poly']; t = cfg['t']; z0 = cfg['z0']
    holes = cfg['holes']
    eyes = [e for e in (eye_of(h, poly) for h in holes) if e is not None]
    logf = os.path.join(CAD, 'b_%s.log' % name)
    L = ['Option Explicit', 'On Error Resume Next',
         'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
         'Set logf = fso.OpenTextFile("%s", 2, True)' % logf.replace('\\', '\\\\'),
         'Sub L(s)', '  logf.WriteLine s : logf.Close',
         '  Set logf = fso.OpenTextFile("%s", 8, True)' % logf.replace('\\', '\\\\'), 'End Sub',
         'Dim sw, doc, skm, fm, fe, fc, mp, ok',
         'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
         'Dim tmpl : tmpl = "C:\\\\ProgramData\\\\SOLIDWORKS\\\\SOLIDWORKS 2026\\\\templates\\\\gb_part.prtdot"',
         'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
         'If doc Is Nothing Then WScript.Quit 1',
         'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager']
    Z = fmt(z0 / 1000.0); tz = '%.5f' % (t / 1000.0)
    L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
    for i in range(len(poly)):
        p1 = poly[i]; p2 = poly[(i + 1) % len(poly)]
        if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
            continue
        L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
    L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
          'L "extrude=" & (Not (fe Is Nothing)) & " err=" & Err.Number',
          'If fe Is Nothing Then WScript.Quit 1', 'Err.Clear']
    for (ex, ey, er) in eyes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(ex / 1000), fmt(ey / 1000), Z, fmt((ex + er) / 1000), fmt(ey / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
              'L "eye_%s=" & (Not (fe Is Nothing))' % fmt(ex), 'Err.Clear']
    for (x, y, r) in holes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(x / 1000), fmt(y / 1000), Z, fmt((x + r) / 1000), fmt(y / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.012, 0.012, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
              'L "cut_%s=" & (Not (fc Is Nothing))' % fmt(x), 'Err.Clear']
    L += ['doc.EditRebuild3',
          'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)']
    for ext in ('SLDPRT', 'STL', 'STEP'):
        L.append('ok = doc.SaveAs3("%s", 0, 2)' % os.path.join(OUTDIR, name + '.' + ext).replace('\\', '\\\\'))
    L += ['L "saved=" & fso.FileExists("%s")' % os.path.join(OUTDIR, name + '.SLDPRT').replace('\\', '\\\\'), 'L "END"']
    vbs = os.path.join(CAD, 'bld_%s.vbs' % name)
    open(vbs, 'w', encoding='utf-16').write('\r\n'.join(L))
    print('wrote', name, 'eyes', len(eyes), 'holes', len(holes))


for name, cfg in PARTS.items():
    gen(name, cfg)


# ---- spacer rings at H ----
for nm, t0, z0, ro in (('隔套_H1_V12', 4.0, 7.1, 4.0), ('隔套_H2_V12', 6.5, 17.1, 2.5), ('隔套_Q_V12', 7.5, 23.6, 4.0), ('隔套_C_V12', 7.5, 23.6, 4.0), ('隔套_S_V12', 5.0, 30.6, 4.0), ('隔套_F_V12', 5.0, 30.6, 4.0)):
    logf = os.path.join(CAD, 'b_%s.log' % nm)
    zz = '%.5f' % (z0 / 1000.0); tt = '%.5f' % (t0 / 1000.0)
    L = ['Option Explicit', 'On Error Resume Next',
         'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
         'Set logf = fso.OpenTextFile("%s", 2, True)' % logf.replace(chr(92), chr(92) * 2),
         'Sub L(s)', '  logf.WriteLine s : logf.Close',
         '  Set logf = fso.OpenTextFile("%s", 8, True)' % logf.replace(chr(92), chr(92) * 2), 'End Sub',
         'Dim sw, doc, skm, fm, fe, fc, mp, ok',
         'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
         'Dim tmpl : tmpl = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot"',
         'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
         'If doc Is Nothing Then WScript.Quit 1',
         'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
         'skm.Insert3DSketch True', 'skm.AddToDB = True',
         'skm.CreateCircle 0,0,%s,%.4f,0,%s' % (zz, ro / 1000.0, zz),
         'skm.AddToDB = False', 'skm.Insert3DSketch True',
         'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tt, tt),
         'L "extrude=" & (Not (fe Is Nothing))', 'Err.Clear',
         'skm.Insert3DSketch True', 'skm.AddToDB = True',
         'skm.CreateCircle 0,0,%s,0.0021,0,%s' % (zz, zz),
         'skm.AddToDB = False', 'skm.Insert3DSketch True',
         'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.02, 0.02, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
         'L "cut=" & (Not (fc Is Nothing))', 'Err.Clear',
         'doc.EditRebuild3',
         'Set mp = doc.Extension.CreateMassProperty', 'L "volume=" & Round(mp.Volume * 1000000000, 1)',
         'ok = doc.SaveAs3("%s", 0, 2)' % os.path.join(OUTDIR, nm + '.SLDPRT').replace(chr(92), chr(92) * 2),
         'L "saved=" & fso.FileExists("%s")' % os.path.join(OUTDIR, nm + '.SLDPRT').replace(chr(92), chr(92) * 2), 'L "END"']
    open(os.path.join(CAD, 'bld_%s.vbs' % nm), 'w', encoding='utf-16').write('\r\n'.join(L))
    print('wrote', nm)

# ---- copper bushing: OD 6 / ID 4 / length 3 ----
logf = os.path.join(CAD, 'b_轴承.log')
L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("%s", 2, True)' % logf.replace('\\', '\\\\'),
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("%s", 8, True)' % logf.replace('\\', '\\\\'), 'End Sub',
     'Dim sw, doc, skm, fm, fe, fc, mp, ok',
     'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
     'Dim tmpl : tmpl = "C:\\\\ProgramData\\\\SOLIDWORKS\\\\SOLIDWORKS 2026\\\\templates\\\\gb_part.prtdot"',
     'Set doc = sw.NewDocument(tmpl, 0, 0, 0)', 'L "doc=" & (Not (doc Is Nothing))',
     'If doc Is Nothing Then WScript.Quit 1',
     'Set skm = doc.SketchManager', 'Set fm = doc.FeatureManager',
     'skm.Insert3DSketch True', 'skm.AddToDB = True',
     'skm.CreateCircle 0,0,0,0.0045,0,0', 'skm.AddToDB = False', 'skm.Insert3DSketch True',
     'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, 0.004, 0.004, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)',
     'L "extrude=" & (Not (fe Is Nothing))', 'Err.Clear',
     'skm.Insert3DSketch True', 'skm.AddToDB = True',
     'skm.CreateCircle 0,0,0,0.002,0,0', 'skm.AddToDB = False', 'skm.Insert3DSketch True',
     'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.005, 0.005, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
     'L "cut=" & (Not (fc Is Nothing))', 'Err.Clear',
     'doc.EditRebuild3',
     'Set mp = doc.Extension.CreateMassProperty', 'L "volume=" & Round(mp.Volume * 1000000000, 1)',
     'ok = doc.SaveAs3("%s", 0, 2)' % os.path.join(OUTDIR, '轴承_684ZZ.SLDPRT').replace('\\', '\\\\'),
     'L "saved=" & fso.FileExists("%s")' % os.path.join(OUTDIR, '轴承_684ZZ.SLDPRT').replace('\\', '\\\\'), 'L "END"']
open(os.path.join(CAD, 'bld_轴承_684ZZ.vbs'), 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote 轴承_684ZZ')
