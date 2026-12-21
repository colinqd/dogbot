"""Overall simulation figure: poses, clearance, torque, toe path."""
import numpy as np, math, json
from PIL import Image, ImageDraw
import collide as CB

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
THIGH = np.array(spec['大腿骨']['outline'], float)
SHIN = np.array(spec['小腿骨']['outline'], float)
FOOT = np.array(spec['脚']['outline'], float)
H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17]); Q0 = np.array([-18.09, -68.15])
A0 = np.array([45.86, -116.22]); TOE0 = np.array([36.78, -183.61]); S0 = np.array([5.61, -68.64])
C = np.array([-47.21, -12.82]); O1 = np.array([-14.29, -5.00])
L_t = 60.0; r_c = float(np.linalg.norm(C - O1))
T2_0 = math.atan2(K0[1] - H[1], K0[0] - H[0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = p - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(Qn, t1, t2):
    r_q = float(np.linalg.norm(Qn - K0)); L = float(np.linalg.norm(C - Qn))
    Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Qn) < np.linalg.norm(q2 - Qn) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Qn - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(C=Cd, K=Kd, Q=Qd, dth=dth,
                thigh=np.array([rot(p, t2 - T2_0, H) for p in THIGH]),
                shin=np.array([rot(p, dth, Kd) for p in SHIN]),
                foot=np.array([rot(p, dth, Kd) for p in FOOT]),
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd),
                S=rot(S0, t2 - T2_0, H), body=np.array([rot(p, t2 - T2_0, H) for p in np.array([[5.61, -68.64]])]))

Q_NEW = np.array([-24.0, -76.0])
psi0 = math.atan2(C[1] - O1[1], C[0] - O1[0])

W, Hh = 1900, 1150
img = Image.new('RGB', (W, Hh), (13, 13, 17)); dr = ImageDraw.Draw(img)
allp = np.vstack([THIGH, SHIN, FOOT, [C, TOE0, Q_NEW]])
lo = allp.min(0); hi = allp.max(0)
sc = min(760 / (hi[0] - lo[0]), 900 / (hi[1] - lo[1]))
ox = 60 - lo[0] * sc + (760 - sc * (hi[0] - lo[0])) / 2
oy = 60 + hi[1] * sc
def M(p, dx=0, dy=0):
    return (ox + p[0] * sc + dx, oy - p[1] * sc + dy)

# --- poses over hip angle, new Q ---
COLS = [(60, 70, 90), (80, 90, 110), (110, 120, 140), (80, 90, 110), (60, 70, 90)]
for i, d2 in enumerate((-20, -10, 0, 10, 20)):
    t2 = T2_0 + math.radians(d2)
    r = fk(Q_NEW, psi0, t2)
    if r is None:
        continue
    for poly, col in ((r['thigh'], (110, 120, 55)), (r['shin'], (85, 85, 95)), (r['foot'], (110, 55, 80))):
        dr.line([M(p) for p in poly] + [M(poly[0])], fill=col, width=1)
    dr.line([M(r['C']), M(r['Q'])], fill=(255, 170, 60) if d2 == 0 else (120, 110, 70), width=2)
    dr.line([M(H), M(r['K'])], fill=(200, 210, 80), width=2)
    dr.line([M(r['K']), M(r['A'])], fill=(150, 150, 165), width=2)
    dr.line([M(r['A']), M(r['toe'])], fill=(220, 100, 140), width=2)
    x, y = M(r['toe'])
    dr.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(255, 120, 160))

for p, lab, col in ((H, 'H hip', (120, 200, 255)), (O1, 'O1 servo1', (255, 120, 120)), (C, 'C cam pin 33.84', (255, 170, 60)),
                    (Q0, 'Q old', (200, 200, 200)), (Q_NEW, "Q' new (-24,-76)", (95, 235, 150)),
                    (K0, 'K knee', (200, 210, 80))):
    x, y = M(p)
    dr.ellipse([x - 6, y - 6, x + 6, y + 6], outline=col, width=2)
    dr.text((x + 9, y - 6), lab, fill=col)
# new horn (dashed)
dr.line([M(K0), M(Q_NEW)], fill=(95, 235, 150), width=1)
dr.text((40, 24), 'WHOLE-LEG SIMULATION  -  knee pin moved out instead of the link crossing the thigh', fill=(235, 235, 235))
dr.text((40, 48), "Q' = (-24,-76):  mu 54.4 deg (was 25.3)  ratio 1.54 (was 3.06)  servo torque for 0.5 kg toe: 2.73 kg.cm (was 5.45)",
        fill=(255, 225, 120))
dr.text((40, 72), "no Z change, no servo move, cam kept.   hip range limited by clearance: today -10..+30 deg (asymmetric), new -21.5..+26 deg",
        fill=(170, 200, 170))

# --- right: curves ---
def panel(x0, y0, w, h, title, xr, yr, curves, xlabel, ylabel):
    dr.rectangle([x0, y0, x0 + w, y0 + h], outline=(70, 70, 80))
    dr.text((x0 + 6, y0 - 18), title, fill=(210, 210, 210))
    for k in range(5):
        yy = y0 + h * k / 4
        dr.line([x0, yy, x0 + w, yy], fill=(35, 35, 45))
    for (xs, ys, col) in curves:
        pts = []
        for xv, yv in zip(xs, ys):
            px = x0 + (xv - xr[0]) / (xr[1] - xr[0]) * w
            py = y0 + h - (yv - yr[0]) / (yr[1] - yr[0]) * h
            pts.append((px, py))
        if len(pts) > 1:
            dr.line(pts, fill=col, width=3)
    dr.text((x0, y0 + h + 4), xlabel, fill=(170, 170, 170))
    dr.text((x0 + 4, y0 + 4), ylabel, fill=(170, 170, 170))

# clearance vs hip angle
def clr(Qn, hips):
    out = []
    for d2 in hips:
        t2 = T2_0 + math.radians(d2)
        worst = 1e9
        for dt in np.arange(-40, 40.1, 4.0):
            r = fk(Qn, psi0 + math.radians(dt), t2)
            if r is None:
                continue
            worst = min(worst, CB.seg_poly(r['C'], r['Q'], r['thigh']))
        out.append(worst)
    return out
hips = np.arange(-22, 22.1, 2.0)
c_old = clr(Q0, hips); c_new = clr(Q_NEW, hips)
panel(830, 80, 480, 230, 'coupler -> thigh clearance (mm) vs hip angle', (-22, 22), (0, 12),
      [(hips, c_old, (140, 140, 150)), (hips, c_new, (95, 235, 150))], 'hip angle (deg)  grey = today, green = new', '')

# torque vs crank angle
def tau(Qn):
    xs, ys = [], []
    for dt in np.arange(-45, 45.1, 3.0):
        a = fk(Qn, psi0 + math.radians(dt), T2_0)
        b = fk(Qn, psi0 + math.radians(dt) + 1e-5, T2_0)
        if a is None or b is None:
            continue
        xs.append(dt)
        ys.append(abs((b['toe'][1] - a['toe'][1]) / 1e-5 * 5) / 98.07)
    return xs, ys
x1, y1 = tau(Q0); x2, y2 = tau(Q_NEW)
panel(830, 380, 480, 230, 'servo1 torque for 0.5 kg at toe (kg.cm)', (-45, 45), (0, 9),
      [(x1, y1, (140, 140, 150)), (x2, y2, (95, 235, 150))], 'knee crank angle (deg)', '')

# toe path
xs, ys = [], []
for d2 in np.arange(-20, 20.1, 2.0):
    for dt in np.arange(-35, 35.1, 3.0):
        r = fk(Q_NEW, psi0 + math.radians(dt), T2_0 + math.radians(d2))
        if r:
            xs.append(r['toe'][0]); ys.append(r['toe'][1])
panel(830, 680, 480, 250, 'toe workspace (mm)', (min(xs) - 15, max(xs) + 15), (min(ys) - 15, max(ys) + 15),
      [(xs, ys, (120, 190, 255))], 'toe X', '')
dr.text((830, 960), 'hip +-20 deg x crank +-35 deg', fill=(160, 160, 160))
img.save(r'D:\MyProg\DOGBOT\analysis\overall_sim.png')
print('ok', 'clearance old/new:', round(min(c_old), 2), round(min(c_new), 2))

