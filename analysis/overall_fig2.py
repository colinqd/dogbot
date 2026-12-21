"""Clean overall simulation figure."""
import numpy as np, math, json
from PIL import Image, ImageDraw
import collide as CB

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
THIGH = np.array(spec['大腿骨']['outline'], float)
SHIN = np.array(spec['小腿骨']['outline'], float)
FOOT = np.array(spec['脚']['outline'], float)
H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17]); Q0 = np.array([-18.09, -68.15])
A0 = np.array([45.86, -116.22]); TOE0 = np.array([36.78, -183.61])
C = np.array([-47.21, -12.82]); O1 = np.array([-14.29, -5.00])
L_t = 60.0; r_c = float(np.linalg.norm(C - O1))
T2_0 = math.atan2(K0[1] - H[1], K0[0] - H[0])
Q_NEW = np.array([-24.0, -76.0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = np.asarray(p, float) - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(Qn, dt, dh):
    r_q = float(np.linalg.norm(Qn - K0)); L = float(np.linalg.norm(C - Qn))
    Cd = O1 + r_c * np.array([math.cos(math.atan2(C[1]-O1[1], C[0]-O1[0]) + dt),
                              math.sin(math.atan2(C[1]-O1[1], C[0]-O1[0]) + dt)])
    Kd = H + L_t * np.array([math.cos(T2_0 + dh), math.sin(T2_0 + dh)])
    d = float(np.linalg.norm(Kd - Cd))
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Qn) < np.linalg.norm(q2 - Qn) else q2
    if np.linalg.norm(Qd - (Qn - K0) - Kd) > 400:
        return None
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Qn - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    if abs(dth) > math.radians(150):
        return None
    return dict(C=Cd, K=Kd, Q=Qd, dth=dth,
                thigh=np.array([rot(p, dh, H) for p in THIGH]),
                shin=np.array([rot(p, dth, Kd) for p in SHIN]),
                foot=np.array([rot(p, dth, Kd) for p in FOOT]),
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd))

W, Hh = 1700, 1000
img = Image.new('RGB', (W, Hh), (13, 13, 17)); dr = ImageDraw.Draw(img)
sc = 4.6; ox = 470; oy = 120
def M(p):
    return (ox + p[0] * sc, oy - p[1] * sc)

# design pose, new Q
r = fk(Q_NEW, 0.0, 0.0)
def draw_pose(rr, alpha_col, lw):
    for poly, col in ((rr['thigh'], alpha_col[0]), (rr['shin'], alpha_col[1]), (rr['foot'], alpha_col[2])):
        dr.line([M(p) for p in poly] + [M(poly[0])], fill=col, width=lw)
for dh, w in ((-12, 1), (0, 2), (12, 1)):
    rr = fk(Q_NEW, 0.0, math.radians(dh))
    if rr:
        draw_pose(rr, ((105, 115, 55), (85, 85, 95), (110, 55, 80)), w)
rr = r
for a, b, col, w in ((rr['C'], rr['Q'], (255, 175, 60), 5), (H, rr['K'], (205, 215, 85), 5),
                     (rr['K'], rr['A'], (160, 160, 175), 5), (rr['A'], rr['toe'], (235, 105, 145), 5)):
    dr.line([M(a), M(b)], fill=col, width=w)
dr.line([M(O1), M(C)], fill=(210, 110, 210), width=4)
dr.line([M(K0), M(Q_NEW)], fill=(95, 235, 150), width=2)
dr.line([M(K0), M(Q0)], fill=(120, 120, 120), width=1)
for p, lab, col in ((H, 'H  hip', (120, 200, 255)), (O1, 'O1  servo1', (255, 120, 120)),
                    (C, 'C  cam pin', (255, 175, 60)), (Q0, 'Q old', (170, 170, 170)),
                    (Q_NEW, "Q'  new", (95, 235, 150)), (K0, 'K  knee', (205, 215, 85)),
                    (A0, 'A  ankle', (200, 200, 200)), (TOE0, 'toe', (235, 105, 145))):
    x, y = M(p)
    dr.ellipse([x - 6, y - 6, x + 6, y + 6], outline=col, width=2)
    dr.text((x + 9, y - 6), lab, fill=col)
dr.text((30, 22), 'DUAL-SERVO HIP LEG  —  whole-leg simulation', fill=(240, 240, 240))
dr.text((30, 46), "only the shin's drive pin moves out:  Q (-18.1,-68.2) -> Q' (-24,-76)", fill=(200, 200, 200))
dr.text((30, 70), "mu 25.3 -> 54.4 deg | ratio 3.06 -> 1.54 | 0.5 kg toe load: 5.45 -> 2.73 kg.cm", fill=(255, 220, 120))
dr.text((30, 94), "hip range before coupler hits thigh:  -10..+30  ->  -21.5..+26 deg", fill=(150, 220, 150))
dr.text((30, 118), "no Z change, no servo move, cam and thigh untouched", fill=(160, 160, 160))
dr.text((30, 930), 'thin outlines = hip at -12 / +12 deg    thick = design pose', fill=(150, 150, 150))

# ---- curves ----
def panel(x0, y0, w, h, title, xr, yr, series, xl):
    dr.rectangle([x0, y0, x0 + w, y0 + h], outline=(65, 65, 78))
    dr.text((x0 + 4, y0 - 18), title, fill=(215, 215, 215))
    for k in range(5):
        dr.line([x0, y0 + h * k / 4, x0 + w, y0 + h * k / 4], fill=(32, 32, 42))
    for xs, ys, col in series:
        pts = [(x0 + (x - xr[0]) / (xr[1] - xr[0]) * w, y0 + h - (y - yr[0]) / (yr[1] - yr[0]) * h)
               for x, y in zip(xs, ys) if yr[0] <= y <= yr[1]]
        if len(pts) > 1:
            dr.line(pts, fill=col, width=3)
    dr.text((x0, y0 + h + 5), xl, fill=(165, 165, 165))
    dr.text((x0 + 6, y0 + 4), '%.0f' % yr[1], fill=(140, 140, 140))

hips = np.arange(-22, 22.01, 1.0)
def clr_at(Qn, dh, dt=0.0):
    rr = fk(Qn, dt, math.radians(dh))
    if rr is None:
        return None
    return CB.seg_poly(rr['C'], rr['Q'], rr['thigh'])
def clr_min(Qn, dh):
    vals = []
    for dt in np.arange(-40, 40.1, 5.0):
        v = clr_at(Qn, dh, math.radians(dt))
        if v is not None:
            vals.append(v)
    return min(vals) if vals else 0.0
co = [clr_min(Q0, h) for h in hips]
cn = [clr_min(Q_NEW, h) for h in hips]
panel(1000, 70, 640, 250, 'coupler -> thigh clearance (mm)  vs hip angle',
      (-22, 22), (0, 14), [(hips, [v if v is not None else 0 for v in co], (150, 150, 160)),
                            (hips, [v if v is not None else 0 for v in cn], (95, 235, 150))],
      'hip angle (deg)    grey = today, green = new')
dts = np.arange(-42, 42.01, 2.0)
def tau_curve(Qn):
    xs, ys = [], []
    for dt in dts:
        a = fk(Qn, math.radians(dt), 0.0); b = fk(Qn, math.radians(dt) + 1e-5, 0.0)
        if a is None or b is None:
            continue
        v = abs((b['toe'][1] - a['toe'][1]) / 1e-5 * 5) / 98.07
        if v < 30:
            xs.append(dt); ys.append(v)
    return xs, ys
x1, y1 = tau_curve(Q0); x2, y2 = tau_curve(Q_NEW)
panel(1000, 420, 640, 250, 'servo1 torque for 0.5 kg at toe (kg.cm)  vs crank angle',
      (-42, 42), (0, 9), [(x1, y1, (150, 150, 160)), (x2, y2, (95, 235, 150))],
      'knee crank angle (deg)    grey = today, green = new')
img.save(r'D:\MyProg\DOGBOT\analysis\overall_sim2.png')
print('ok', 'min clr old', round(min(v for v in co if v is not None), 2), 'new', round(min(v for v in cn if v is not None), 2))

