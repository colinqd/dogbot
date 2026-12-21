import json, math
import numpy as np
from PIL import Image, ImageDraw

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
brk = np.array(spec['髋关节双舵机座']['outline'], float)
thigh = np.array(spec['大腿骨']['outline'], float)
shin = np.array(spec['小腿骨']['outline'], float)
foot = np.array(spec['脚']['outline'], float)

O1 = np.array([-14.29, -5.00]); O1N = np.array([0.71, -5.00])
O2 = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17]); A = np.array([45.86, -116.22])
Q = np.array([-18.09, -68.15]); S = np.array([5.61, -68.64]); TOE = np.array([36.78, -183.61])
C_OLD = np.array([-47.21, -12.82]); C_NEW = np.array([-9.46, 16.81])

W, Hh = 1600, 1150
img = Image.new('RGB', (W, Hh), (14, 14, 18))
dr = ImageDraw.Draw(img)

def M(p, ox, oy, sc):
    return (ox + p[0] * sc, oy - p[1] * sc)

# ---------- left: bracket top view ----------
sc, ox, oy = 9.0, 60, 430
def poly(pts, col, w=2, ox=ox, oy=oy, sc=sc):
    dr.line([M(p, ox, oy, sc) for p in pts] + [M(pts[0], ox, oy, sc)], fill=col, width=w)
poly(brk, (150, 150, 170), 2)
for sgn in (0, 1):
    off = np.array([15.0, 0]) if sgn else np.array([0, 0])
    for hx in (-29.1, 20.5):
        for hy in (-30.4, -20.4, -10.0, 0.0):
            c = np.array([hx, hy]) + off
            x, y = M(c, ox, oy, sc)
            col = (255, 120, 120) if (sgn == 0 and hy in (-30.4, -20.4)) or (sgn == 1 and hy in (-30.4, -20.4)) else (120, 200, 255)
            dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill=col)
    x, y = M(np.array([-14.29, -5.0]) + off, ox, oy, sc)
    x2, y2 = M(np.array([-14.29, -25.4]) + off, ox, oy, sc)
for c, col, lab in ((O1, (255, 120, 120), 'O1 old'), (O1N, (120, 255, 150), 'O1 new (+15)'), (O2, (120, 200, 255), 'O2 hip')):
    x, y = M(c, ox, oy, sc)
    dr.ellipse([x - 7, y - 7, x + 7, y + 7], outline=col, width=2)
    dr.text((x + 9, y - 6), lab, fill=col)
dr.text((20, 20), 'TOP VIEW  bracket outline / servo screw grid (red = old, green = new servo-1 position)',
        fill=(230, 230, 230))

# ---------- right: leg schematic ----------
sc2, ox2, oy2 = 5.0, 900, 700
def L2(a, b, col, w=5):
    dr.line([M(a, ox2, oy2, sc2), M(b, ox2, oy2, sc2)], fill=col, width=w)
for pts, col in ((thigh, (105, 115, 55)), (shin, (95, 95, 105)), (foot, (120, 60, 85)), (brk, (90, 60, 60))):
    dr.line([M(p, ox2, oy2, sc2) for p in pts] + [M(pts[0], ox2, oy2, sc2)], fill=col, width=1)
L2(O2, K, (215, 225, 95))
L2(K, A, (175, 175, 190))
L2(A, TOE, (245, 115, 155))
L2(O1, C_OLD, (120, 90, 110), 3)
L2(C_OLD, Q, (120, 90, 110), 3)
L2(O1N, C_NEW, (95, 235, 150), 5)
L2(C_NEW, Q, (95, 235, 150), 5)
L2(O1, O1N, (255, 220, 0), 3)
for p, lab, col in ((O1, 'O1', (255, 120, 120)), (O1N, "O1' +15", (95, 235, 150)), (O2, 'O2/H', (120, 200, 255)),
                    (C_OLD, 'C old', (150, 120, 140)), (C_NEW, "C new", (95, 235, 150)), (Q, 'Q', (255, 255, 255)),
                    (K, 'K', (255, 255, 255)), (A, 'A', (255, 255, 255)), (TOE, 'toe', (245, 115, 155))):
    x, y = M(p, ox2, oy2, sc2)
    dr.ellipse([x - 5, y - 5, x + 5, y + 5], outline=col, width=2)
    dr.text((x + 8, y - 6), lab, fill=col)
dr.text((900, 20), 'NEW knee drive: crank 24 mm @115deg, coupler 85.4 mm (runs ABOVE the thigh, Z 20.3-25.3)',
        fill=(230, 230, 230))
dr.text((900, 44), 'mu = 59 deg, ratio = 0.58..0.86, knee travel 92 deg, servo torque for 0.5 kg toe = 1.0 kg.cm',
        fill=(255, 220, 120))
img.save(r'D:\MyProg\DOGBOT\analysis\o1_15mm.png')
print('ok')
