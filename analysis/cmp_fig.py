import numpy as np, math
from PIL import Image, ImageDraw

PX = 6.0
W, H = 1500, 1000
img = Image.new('RGB', (W, H), (14, 14, 18))
dr = ImageDraw.Draw(img)
O1 = np.array([-14.29, -5.00]); Hp = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); Q = np.array([-18.09, -68.15]); S = np.array([5.61, -68.64])
TOE = np.array([36.78, -183.61]); C0 = np.array([-47.21, -12.82]); C1 = np.array([-38.29, -5.18])

def M(p, dx=0):
    return (120 + (p[0] + 60 + dx) * PX, 80 + (0 - p[1]) * PX)

def link(a, b, col, w=6, dx=0):
    dr.line([M(a, dx), M(b, dx)], fill=col, width=w)

def dot(p, col=(255, 255, 255), dx=0, r=6):
    x, y = M(p, dx)
    dr.ellipse([x - r, y - r, x + r, y + r], outline=col, width=2)

def panel(dx, C, title, tq):
    link(O1, C, (250, 120, 220), 7, dx)          # crank
    link(C, Q, (90, 210, 230), 7, dx)            # coupler
    link(Hp, K, (210, 220, 90), 7, dx)           # thigh
    link(K, A, (160, 160, 175), 7, dx)           # shin
    link(A, TOE, (240, 110, 150), 7, dx)         # foot
    link(S, np.array([47.46, -104.33]), (120, 205, 120), 4, dx)
    for p in (O1, Hp, K, A, C, Q):
        dot(p, dx=dx)
    x, y = M(np.array([-60, 0]) + C * 0, dx)
    dr.text((x + 10, y + 10), title, fill=(240, 240, 240))
    dr.text((x + 10, y + 34), tq, fill=(255, 220, 120))

panel(0, C0, 'OLD: cam crank 33.8 mm  (ratio 3.06, mu 25 deg)', 'servo torque 5.45 kg.cm for 0.5 kg at toe')
panel(70, C1, 'NEW: direct horn drive 24.0 mm (ratio 1.59, mu 35 deg)', 'servo torque 2.82 kg.cm  ->  1.93x stronger')
dr.text((20, 20), 'knee drive comparison  (delete the cam, hang the coupler on the horn pin)', fill=(230, 230, 230))
img.save(r'D:\MyProg\DOGBOT\analysis\knee_compare.png')
print('ok')
