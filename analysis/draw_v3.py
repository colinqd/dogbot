"""Dimensioned drawing of the two parts to change."""
import json, math
import numpy as np
from PIL import Image, ImageDraw

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
SHIN = np.array(spec['小腿骨']['outline'], float)
C = np.array([-47.21, -12.82]); Q = np.array([-24.0, -72.0])
O1 = np.array([-14.29, -5.0]); F0 = np.array([-16.0, -66.0])

def stadium_pts(p1, p2, r, n=48):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]]); a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

def circ(c, r, n=72):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([c[0] + r * np.cos(t), c[1] + r * np.sin(t)])

W, H = 1700, 950
img = Image.new('RGB', (W, H), (12, 12, 16)); dr = ImageDraw.Draw(img)

# ---- left: new coupler ----
sc = 6.0
def M1(p):
    return (330 + (p[0] + 55) * sc, 470 + (p[1] + 40) * sc)
outline = [stadium_pts(C, Q, 4.5), circ(C, 8.5), circ(Q, 8.5)]
for lp in outline:
    dr.line([M1(p) for p in lp] + [M1(lp[0])], fill=(110, 210, 240), width=2)
for c, r, lab in ((C, 3.6, 'phi7.2'), (Q, 5.0, 'phi10')):
    dr.line([M1(p) for p in circ(c, r)], fill=(255, 230, 120), width=2)
    x, y = M1(c)
    dr.ellipse([x - 6, y - 6, x + 6, y + 6], outline=(255, 255, 255))
    dr.text((x + 12, y), lab, fill=(255, 230, 120))
x1, y1 = M1(C); x2, y2 = M1(Q)
dr.line([x1, y1 + 18, x2, y2 + 18], fill=(130, 255, 160), width=1)
dr.text(((x1 + x2) / 2 - 30, (y1 + y2) / 2 + 26), '63.57', fill=(130, 255, 160))
dr.text((60, 40), '大腿肌_V3  (new coupler)', fill=(240, 240, 240))
dr.text((60, 66), 'centres 63.57 apart | waist 9 mm | end bosses R8.5 | thickness 5.5 | Z 14.6-20.1', fill=(200, 200, 200))
dr.text((60, 90), 'C = (-47.21,-12.82) on the cam pin  |  Q = (-24.00,-72.00) new shin pin', fill=(200, 200, 200))
dr.text((60, 114), 'clearance to thigh: 5.6 mm centre-line  ->  ~1.1 mm at the 9 mm waist', fill=(255, 200, 120))

# ---- right: shin with horn extension ----
sc2 = 5.0
def M2(p):
    return (1150 + (p[0] - 0) * sc2, 620 + (p[1] + 95) * sc2)
dr.line([M2(p) for p in SHIN] + [M2(SHIN[0])], fill=(110, 110, 125), width=2)
lobe = stadium_pts(F0, Q, 9.0)
dr.line([M2(p) for p in lobe] + [M2(lobe[0])], fill=(95, 235, 150), width=2)
dr.line([M2(p) for p in circ(Q, 2.4)], fill=(255, 230, 120), width=2)
for p, lab, col in ((Q, "Q' (-24,-72)  phi4.8", (95, 235, 150)), (F0, 'start (-16,-66)', (200, 200, 200))):
    x, y = M2(p)
    dr.ellipse([x - 5, y - 5, x + 5, y + 5], outline=col, width=2)
    dr.text((x + 9, y - 6), lab, fill=col)
dr.text((880, 40), '小腿骨_V2  (horn extension + new pin)', fill=(240, 240, 240))
dr.text((880, 66), 'add a stadium R9 from (-16,-66) to (-24,-72), same thickness 12 mm, merge', fill=(200, 200, 200))
dr.text((880, 90), 'then cut a phi4.8 hole at the new pin (old pin hole removed)', fill=(200, 200, 200))
dr.text((880, 114), 'this moves the drive pin 8.5 mm outboard: mu 25 -> 45 deg, torque x1.83', fill=(255, 200, 120))
img.save(r'D:\MyProg\DOGBOT\analysis\v3_drawing.png')
print('ok')
