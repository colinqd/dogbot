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
Q = np.array([-18.09, -68.15]); TOE = np.array([36.78, -183.61])
C_OLD = np.array([-47.21, -12.82]); C_NEW = np.array([-9.46, 16.81])

def make_view(pts, w, h, margin=60):
    lo = np.array(pts).min(0); hi = np.array(pts).max(0)
    sc = min((w - 2 * margin) / (hi[0] - lo[0]), (h - 2 * margin) / (hi[1] - lo[1]))
    ox = (w - sc * (hi[0] - lo[0])) / 2 - lo[0] * sc
    oy = (h + sc * (hi[1] - lo[1])) / 2 + lo[1] * sc
    return lambda p: (ox + p[0] * sc, oy - p[1] * sc), sc

# ---------------- figure 1: leg mechanism old vs new ----------------
W1, H1 = 1500, 1000
img = Image.new('RGB', (W1, H1), (14, 14, 18)); dr = ImageDraw.Draw(img)
allpts = np.vstack([thigh, shin, foot, [C_OLD, C_NEW, O1N]])
M, sc = make_view(allpts, W1, H1, 80)
for pts, col in ((thigh, (110, 120, 55)), (shin, (95, 95, 105)), (foot, (120, 60, 85))):
    dr.line([M(p) for p in pts] + [M(pts[0])], fill=col, width=2)
def seg(a, b, col, w):
    dr.line([M(a), M(b)], fill=col, width=w)
seg(O2, K, (215, 225, 95), 8)
seg(K, A, (175, 175, 190), 8)
seg(A, TOE, (245, 115, 155), 8)
seg(O1, C_OLD, (120, 90, 110), 4)
seg(C_OLD, Q, (120, 90, 110), 4)
seg(O1N, C_NEW, (95, 235, 150), 8)
seg(C_NEW, Q, (95, 235, 150), 8)
dr.line([M(O1), M(O1N)], fill=(255, 220, 0), width=3)
for p, lab, col in ((O1, 'O1 (servo1 old)', (255, 120, 120)), (O1N, "O1' (servo1 +15mm)", (95, 235, 150)),
                    (O2, 'O2 = hip', (120, 200, 255)), (C_OLD, 'C old (cam 33.8)', (160, 130, 150)),
                    (C_NEW, 'C new (crank 24)', (95, 235, 150)), (Q, 'Q', (255, 255, 255)),
                    (K, 'K knee', (255, 255, 255)), (A, 'A ankle', (255, 255, 255)), (TOE, 'toe', (245, 115, 155))):
    x, y = M(p)
    dr.ellipse([x - 6, y - 6, x + 6, y + 6], outline=col, width=2)
    dr.text((x + 9, y - 6), lab, fill=col)
dr.text((20, 20), 'knee drive after moving servo 1 by +15 mm in X', fill=(235, 235, 235))
dr.text((20, 44), 'mu 25 -> 59 deg   |   ratio 3.06 -> 0.58   |   servo torque for 0.5 kg at toe: 5.45 -> 1.02 kg.cm',
        fill=(255, 220, 120))
dr.text((20, 68), 'green coupler must run ABOVE the thigh (Z 20.3..25.3); servo horn rotated -65 deg; 3.2 mm spacer under pin',
        fill=(190, 190, 190))
img.save(r'D:\MyProg\DOGBOT\analysis\o1_15mm_leg.png')

# ---------------- figure 2: bracket top view ----------------
W2, H2 = 1200, 700
img2 = Image.new('RGB', (W2, H2), (14, 14, 18)); dr2 = ImageDraw.Draw(img2)
allp = np.vstack([brk, [[-34.4, -40.6], [40.8, 8.0]]])
M2, sc2 = make_view(allp, W2, H2, 70)
dr2.line([M2(p) for p in brk] + [M2(brk[0])], fill=(160, 160, 180), width=2)
for hy in (-30.4, -20.4, -10.0, 0.0):
    for hx in (-29.1, 20.5):
        c = np.array([hx, hy]); x, y = M2(c)
        col = (255, 110, 110) if hy in (-30.4, -20.4) else (110, 190, 255)
        dr2.ellipse([x - 5, y - 5, x + 5, y + 5], fill=col)
        c2 = np.array([hx + 15.0, hy]); x2, y2 = M2(c2)
        dr2.ellipse([x2 - 5, y2 - 5, x2 + 5, y2 + 5], outline=(95, 235, 150), width=2)
for c, lab, col in ((O1, 'O1', (255, 110, 110)), (O1N, "O1' +15", (95, 235, 150)), (O2, 'O2', (110, 190, 255))):
    x, y = M2(c)
    dr2.ellipse([x - 8, y - 8, x + 8, y + 8], outline=col, width=3)
    dr2.text((x + 11, y - 6), lab, fill=col)
dr2.text((20, 20), 'bracket top view: red = servo-1 screw holes (old), green ring = holes after +15 mm, blue = servo-2',
         fill=(235, 235, 235))
dr2.text((20, 44), 'bracket must be extended ~15 mm on +X; servo bay 1 moves with it', fill=(190, 190, 190))
img2.save(r'D:\MyProg\DOGBOT\analysis\o1_15mm_bracket.png')
print('ok', sc, sc2)
