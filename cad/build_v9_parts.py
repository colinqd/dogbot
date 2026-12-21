"""Build V9 parts from the ORIGINAL outlines with the new hole positions (VBS generator)."""
import json, math, os
import numpy as np

CAD = r'D:\MyProg\DOGBOT\cad'
OUTDIR = os.path.join(CAD, '优化版')
spec = {p['name']: p for p in json.load(open(os.path.join(CAD, 'spec_raw.json'), encoding='utf-8'))}

# ---- new design (opt_leg_v9_keeplen) in ORIGINAL part frames ----
C_NEW = (-47.21, -12.82)      # cam pin unchanged
Q_NEW = (-17.39, -75.59)
S_PART = (3.63, -70.37)       # thigh part frame (original world frame)
Q_PART = (-23.44, -79.73)     # shin part frame
F_PART = (47.59, -103.41)     # foot part frame
C_PART = (-43.56, -11.95)     # cam part frame
COUP_W = 6.0                  # coupler half width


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
    re = max(r + 5.0, 8.0)
    return (x, y, re) if clearance(np.array([x, y]), poly) < re - 0.05 else None


PARTS = {
    '大腿骨_V9': dict(poly=np.array(spec['大腿骨']['outline'], float), t=7.0, z0=13.1,
                   holes=[(-14.30, -25.40, 1.5), (-7.80, -48.50, 1.4), (-18.60, -42.10, 3.5),
                          (-14.60, -77.30, 10.0), (-20.70, -37.90, 6.0), (-2.40, -32.70, 6.0),
                          (1.90, -83.20, 5.0), (10.80, -55.70, 8.0), (16.40, -77.60, 8.0),
                          (S_PART[0], S_PART[1], 2.4)]),
    '小腿骨_V9': dict(poly=np.array(spec['小腿骨']['outline'], float), t=12.0, z0=11.1,
                   holes=[(11.80, -94.70, 7.5), (40.10, -105.70, 7.5), (45.90, -116.20, 2.4),
                          (1.90, -83.20, 2.4), (Q_PART[0], Q_PART[1], 2.4)]),
    '脚_V9': dict(poly=np.array(spec['脚']['outline'], float), t=7.0, z0=13.1,
                holes=[(F_PART[0], F_PART[1], 2.4), (36.80, -183.60, 5.0), (45.90, -116.20, 5.0)]),
    '大腿肌_V9': dict(poly=stadium(C_NEW, Q_NEW, COUP_W), t=8.0, z0=32.1,
                   holes=[(C_NEW[0], C_NEW[1], 5.0), (Q_NEW[0], Q_NEW[1], 5.0)]),
}


def fmt(v): return '%.5f' % v


for name, cfg in PARTS.items():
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
    # 1) outline plate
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
    # 2) eyes
    for (ex, ey, er) in eyes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(ex / 1000), fmt(ey / 1000), Z, fmt((ex + er) / 1000), fmt(ey / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
              'L "eye_%s=" & (Not (fe Is Nothing)) & " err=" & Err.Number' % fmt(ex),
              'Err.Clear']
    # 3) holes: one cut per circle (overlapping circles in one sketch make FeatureCut fail)
    for (x, y, r) in holes:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(x / 1000), fmt(y / 1000), Z, fmt((x + r) / 1000), fmt(y / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.012, 0.012, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
              'L "cut_%s=" & (Not (fc Is Nothing)) & " err=" & Err.Number' % fmt(x),
              'Err.Clear']
    L += ['doc.EditRebuild3',
          'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)']
    for ext in ('SLDPRT', 'STL', 'STEP'):
        L.append('ok = doc.SaveAs3("%s", 0, 2)' % os.path.join(OUTDIR, name + '.' + ext).replace('\\', '\\\\'))
    L += ['L "saved=" & fso.FileExists("%s")' % os.path.join(OUTDIR, name + '.SLDPRT').replace('\\', '\\\\'), 'L "END"']
    vbs = os.path.join(CAD, 'bld_%s.vbs' % name)
    open(vbs, 'w', encoding='utf-16').write('\r\n'.join(L))
    print('wrote', vbs, 'eyes', len(eyes), 'holes', len(holes))
