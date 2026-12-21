"""Generate reinforced leg links (8 mm) in assembly coordinates: outline + joint holes + lightening slot."""
import json, math, os
import numpy as np
from PIL import Image, ImageDraw, ImageFont

CAD = r'D:\MyProg\DOGBOT\cad'
OUTDIR = os.path.join(CAD, '优化版')
ANALYSIS = r'D:\MyProg\DOGBOT\analysis'

spec = {p['name']: p for p in json.load(open(os.path.join(CAD, 'spec_raw.json'), encoding='utf-8'))}
J = {
    'A': (-14.29, -5.00), 'B': (-14.29, -25.40), 'C': (-47.21, -12.82),
    'E': (-24.00, -72.00), 'F': (1.90, -83.17), 'G': (45.86, -116.22),
    'H': (5.61, -68.64), 'J': (47.46, -104.33), 'TOE': (36.80, -183.60),
}

PARTS = {
    '大腿骨_V3': dict(src='大腿骨', t=8.0, band=(32.1, 40.1), holes=[('B', 2.5), ('F', 4.85), ('H', 2.5)],
                   light=[(-14.60, -77.30, 10.3)], web=('B', 'F'), tag='thigh'),
    '大腿肌_V4': dict(src='大腿肌', t=8.0, band=(32.1, 40.1), holes=[('C', 3.6), ('E', 2.45)],
                   light=[], web=('C', 'E'), tag='muscle'),
    '脚_V2': dict(src='脚', t=8.0, band=(32.1, 40.1), holes=[('G', 2.45), ('J', 2.45)],
                  light=[], web=('G', 'TOE'), tag='foot'),
    '小腿肌_V2': dict(src='小腿肌', t=8.0, band=(40.6, 48.6), holes=[('H', 4.85), ('J', 4.85)],
                    light=[], web=('H', 'J'), tag='calf'),
}


def inside(pt, poly):
    x, y = pt
    c = False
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


def segdist(pt, a, b):
    ab = b - a
    tt = max(0.0, min(1.0, (pt - a) @ ab / (ab @ ab))) if ab @ ab > 1e-12 else 0.0
    return np.linalg.norm(pt - (a + tt * ab))


def stadium(p1, p2, r, n=20):
    d = p2 - p1
    u = d / np.linalg.norm(d)
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)


preview = []
jobs = []
for name, cfg in PARTS.items():
    poly = np.array(spec[cfg['src']]['outline'], float)
    holes = []
    for jn, r in cfg['holes']:
        holes.append((J[jn][0], J[jn][1], r))
    for (x, y, r) in cfg['light']:
        holes.append((x, y, r))
    # joint eyes will enclose holes that sit on the silhouette edge, so keep them all
    # ---- slot in the main web ----
    a = np.array(J[cfg['web'][0]], float); b = np.array(J[cfg['web'][1]], float)
    u = b - a; L = np.linalg.norm(u); u = u / L
    nn = np.array([-u[1], u[0]])
    best = None
    for r in (3.5, 3.2, 2.8, 2.4, 2.0):
        for off in np.arange(-10, 10.01, 0.5):
            for span in (L * 0.55, L * 0.5, L * 0.45, L * 0.4, L * 0.35, L * 0.3, L * 0.25):
                for c0 in np.arange(0.30, 0.71, 0.02):
                    mid = a + u * (L * c0) + nn * off
                    s1 = mid - u * (span / 2); s2 = mid + u * (span / 2)
                    if not (inside(s1, poly) and inside(s2, poly) and inside(mid, poly)):
                        continue
                    if min(clearance(s1, poly), clearance(s2, poly), clearance(mid, poly)) < r + 2.2:
                        continue
                    ok = True
                    for (hx, hy, hr) in holes:
                        if segdist(np.array([hx, hy]), s1, s2) - hr < r + 1.8:
                            ok = False; break
                    if not ok:
                        continue
                    best = (r, s1, s2, span)
                    break
                if best: break
            if best: break
        if best: break
    slot = None
    if best:
        sr, s1, s2, span = best
        slot = stadium(s1, s2, sr)
        print('%-8s t=%.0f z=%.1f..%.1f slot r=%.1f len=%.1f holes=%d' % (
            name, cfg['t'], cfg['band'][0], cfg['band'][1], sr, span, len(holes)))
    else:
        print('%-8s t=%.0f z=%.1f..%.1f NO SLOT holes=%d' % (name, cfg['t'], cfg['band'][0], cfg['band'][1], len(holes)))
    def eye_of(h):
        x, y, r = h
        re = max(r + 5.0, 8.0)
        return (x, y, re) if clearance(np.array([x, y]), poly) < re - 0.05 else None

    joint_pts = [(J[jn][0], J[jn][1], r) for jn, r in cfg['holes']]
    eyes = [e for e in (eye_of(h) for h in joint_pts) if e is not None]
    jobs.append(dict(name=name, poly=poly, holes=holes, slot=slot, t=cfg['t'], band=cfg['band'], eyes=eyes))
    preview.append(dict(name=name, poly=poly, holes=holes, slot=slot, tag=cfg['tag'], eyes=eyes))

# ---------------- preview ----------------
SC = 4.0
allp = []
for p in preview:
    allp.append(p['poly'])
    if p['holes']:
        allp.append(np.array([[x, y] for (x, y, r) in p['holes']]))
allp = np.vstack(allp)
lo = allp.min(0) - 12; hi = allp.max(0) + 12
W = int((hi[0] - lo[0]) * SC); H = int((hi[1] - lo[1]) * SC)
img = Image.new('RGB', (W, H), (245, 246, 248))
dr = ImageDraw.Draw(img)
def T(p): return ((p[0] - lo[0]) * SC, (hi[1] - p[1]) * SC)
colors = {'thigh': (78, 96, 120), 'muscle': (108, 128, 154), 'foot': (70, 86, 108), 'calf': (140, 158, 180)}
for p in preview:
    dr.polygon([T(q) for q in p['poly']], fill=colors[p['tag']], outline=(30, 40, 55))
    for (x, y, r) in p['holes']:
        cx, cy = T((x, y))
        dr.ellipse([cx - r * SC, cy - r * SC, cx + r * SC, cy + r * SC], fill=(245, 246, 248), outline=(60, 70, 85))
    if p['slot'] is not None:
        dr.polygon([T(q) for q in p['slot']], fill=(245, 246, 248), outline=(60, 70, 85))
try:
    font = ImageFont.truetype('msyh.ttc', 22)
except Exception:
    font = ImageFont.load_default()
for jn, (x, y) in J.items():
    cx, cy = T((x, y))
    dr.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(200, 60, 50))
    dr.text((cx + 6, cy + 4), jn, fill=(200, 60, 50), font=font)
img.save(os.path.join(ANALYSIS, 'leg_reinforced_design.png'))
print('preview', W, H)

# ---------------- VBS ----------------
def fmt(v): return '%.5f' % v
for job in jobs:
    name = job['name']; t = job['t']; z0 = job['band'][0]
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
    Z = fmt(z0 / 1000.0)
    tz = '%.5f' % (t / 1000.0)

    def circle_lines(items):
        return ['skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(x / 1000), fmt(y / 1000), Z, fmt((x + r) / 1000), fmt(y / 1000), Z) for (x, y, r) in items]

    poly = job['poly']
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
    # 2) reinforced joint eyes (one merged boss per eye, avoids overlapping profiles)
    for (ex, ey, er) in job['eyes']:
        L += ['skm.Insert3DSketch True', 'skm.AddToDB = True',
              'skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(ex / 1000), fmt(ey / 1000), Z, fmt((ex + er) / 1000), fmt(ey / 1000), Z),
              'skm.AddToDB = False', 'skm.Insert3DSketch True',
              'Set fe = fm.FeatureExtrusion2(True, False, False, 0, 0, %s, %s, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False)' % (tz, tz),
              'L "eye_%s=" & (Not (fe Is Nothing)) & " err=" & Err.Number' % fmt(ex),
              'Err.Clear']
    # 3) holes + slot cut through
    L += ['skm.Insert3DSketch True', 'skm.AddToDB = True'] + circle_lines(job['holes'])
    if job['slot'] is not None:
        sl = job['slot']
        for i in range(len(sl)):
            p1, p2 = sl[i], sl[(i + 1) % len(sl)]
            if np.linalg.norm(p2 - p1) < 1e-9:
                continue
            L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
    L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
          'Set fc = fm.FeatureCut(False, False, True, 0, 0, 0.012, 0.012, False, False, False, False, 0, 0, False, False, False, False, False, True, True)',
          'L "cut=" & (Not (fc Is Nothing)) & " err=" & Err.Number',
          'If fc Is Nothing Then WScript.Quit 1', 'Err.Clear']
    L += ['doc.EditRebuild3',
          'Set mp = doc.Extension.CreateMassProperty',
          'L "volume=" & Round(mp.Volume * 1000000000, 1)']
    for ext in ('SLDPRT', 'STL', 'STEP'):
        L.append('ok = doc.SaveAs3("%s", 0, 2)' % os.path.join(OUTDIR, name + '.' + ext).replace('\\', '\\\\'))
    L += ['L "saved=" & fso.FileExists("%s")' % os.path.join(OUTDIR, name + '.SLDPRT').replace('\\', '\\\\'), 'L "END"']
    vbs = os.path.join(CAD, 'bld_%s.vbs' % name)
    open(vbs, 'w', encoding='utf-16').write('\r\n'.join(L))
    print('wrote', vbs)
