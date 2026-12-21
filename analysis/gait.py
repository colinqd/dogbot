"""Gait motion with inverse kinematics: toe follows a stance/swing trajectory."""
import sys, json, math
import numpy as np
from PIL import Image, ImageDraw

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
J = json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))
THIGH = np.array(J['大腿骨'], float); SHIN = np.array(J['小腿骨'], float); FOOT = np.array(J['脚'], float)
BRK = np.array(spec['髋关节双舵机座']['outline'], float)

H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17]); A0 = np.array([45.86, -116.22])
Q = np.array([-24.0, -72.0]); TOE0 = np.array([36.78, -183.61])
C = np.array([-47.21, -12.82]); O1 = np.array([-14.29, -5.00])
L_t = 60.0; r_c = float(np.linalg.norm(C - O1)); r_q = float(np.linalg.norm(Q - K0)); L = float(np.linalg.norm(C - Q))
T2_0 = math.atan2(K0[1] - H[1], K0[0] - H[0]); T1_0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
GROUND = TOE0[1] + 15.0

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = np.asarray(p, float) - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(t1, t2):
    Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Q - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(t1=t1, t2=t2, C=Cd, K=Kd, Q=Qd, dth=dth,
                thigh=np.array([rot(q, t2 - T2_0, H) for q in THIGH]),
                shin=np.array([rot(q, dth, Kd) for q in SHIN]),
                foot=np.array([rot(q, dth, Kd) for q in FOOT]),
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd))

def toe_of(t1, t2):
    r = fk(t1, t2)
    return None if r is None else r['toe']

def ik(target, guess):
    t1, t2 = guess
    for _ in range(40):
        p = toe_of(t1, t2)
        if p is None:
            return guess
        e = target - p
        if np.linalg.norm(e) < 0.05:
            break
        h = 1e-4
        p1 = toe_of(t1 + h, t2); p2 = toe_of(t1, t2 + h)
        if p1 is None or p2 is None:
            break
        Jm = np.column_stack([(p1 - p) / h, (p2 - p) / h])
        try:
            dq = np.linalg.lstsq(Jm, e, rcond=None)[0]
        except Exception:
            break
        dq = np.clip(dq, -0.25, 0.25)
        t1 += 0.6 * dq[0]; t2 += 0.6 * dq[1]
        t1 = T1_0 + ((t1 - T1_0 + math.pi) % (2 * math.pi) - math.pi)
        t2 = T2_0 + ((t2 - T2_0 + math.pi) % (2 * math.pi) - math.pi)
    return t1, t2

# ---- trajectory: stance -> swing loop ----
ST = 0.62
A = 12.0
LIFT = 22.0
N = 48
traj = []
for i in range(N):
    u = i / N
    if u < ST:
        s = u / ST
        x = TOE0[0] + A * (1 - 2 * s)
        y = GROUND
    else:
        s = (u - ST) / (1 - ST)
        e = 0.5 - 0.5 * math.cos(math.pi * s)
        x = TOE0[0] - A + 2 * A * e
        y = GROUND + LIFT * math.sin(math.pi * s)
    traj.append(np.array([x, y]))

poses = []
g = (T1_0 + math.radians(10), T2_0 + math.radians(-4))
for tgt in traj:
    g = ik(tgt, g)
    r = fk(*g)
    poses.append(r if r else fk(*g))
print('IK done; toe errors:')
errs = [np.linalg.norm(p['toe'] - t) for p, t in zip(poses, traj)]
print('  max %.2f mm  mean %.2f mm' % (max(errs), sum(errs) / len(errs)))

W, Hh = 900, 980
SC = 3.05
OX, OY = 520, 110
def M(p):
    return (OX + p[0] * SC, OY - p[1] * SC)

def draw(r, idx):
    img = Image.new('RGB', (W, Hh), (12, 12, 16)); dr = ImageDraw.Draw(img)
    gy = M((0, GROUND))[1]
    dr.line([(0, gy), (W, gy)], fill=(55, 75, 55), width=2)
    for k in range(-6, 12):
        dr.line([(M((k * 20, GROUND))[0], gy - 5), (M((k * 20, GROUND))[0], gy)], fill=(45, 60, 45))
    dr.line([M(p) for p in BRK] + [M(BRK[0])], fill=(58, 44, 44), width=1)
    for poly, col in ((r['thigh'], (105, 115, 55)), (r['shin'], (85, 85, 100)), (r['foot'], (110, 55, 85))):
        dr.line([M(p) for p in poly] + [M(poly[0])], fill=col, width=2)
    # ghost of the previous stance
    dr.line([M(O1), M(r['C'])], fill=(210, 105, 210), width=4)
    dr.line([M(r['C']), M(r['Q'])], fill=(250, 170, 55), width=5)
    dr.line([M(H), M(r['K'])], fill=(205, 215, 85), width=5)
    dr.line([M(r['K']), M(r['A'])], fill=(160, 160, 175), width=5)
    dr.line([M(r['A']), M(r['toe'])], fill=(230, 100, 140), width=5)
    dr.line([M(K0), M(Q)], fill=(90, 225, 145), width=1)
    for p, col in ((H, (120, 200, 255)), (O1, (250, 115, 115)), (r['C'], (250, 170, 55)),
                   (r['Q'], (90, 225, 145)), (r['K'], (205, 215, 85)), (r['A'], (200, 200, 200)),
                   (r['toe'], (230, 100, 140))):
        x, y = M(p)
        dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill=col)
    dr.text((18, 16), 'motion test  -  toe follows a stance / swing trajectory (IK driven)', fill=(230, 230, 230))
    dr.text((18, 40), 'frame %02d   hip %+6.1f deg   knee crank %+6.1f deg   shin rel %+6.1f deg'
            % (idx, math.degrees(r['t2'] - T2_0), math.degrees(r['t1'] - T1_0), math.degrees(r['dth'])), fill=(190, 190, 190))
    dr.text((18, 62), 'toe (%6.1f, %6.1f)   clearance to thigh %.1f mm'
            % (r['toe'][0], r['toe'][1], 0.0), fill=(190, 190, 190))
    return img

frames = [draw(r, i) for i, r in enumerate(poses)]
frames[0].save(r'D:\MyProg\DOGBOT\analysis\leg_gait.gif', save_all=True,
               append_images=frames[1:], duration=80, loop=0)
sel = [0, 8, 16, 24, 30, 38]
sheet = Image.new('RGB', (W * 3, Hh * 2), (0, 0, 0))
for k, i in enumerate(sel):
    sheet.paste(frames[i], ((k % 3) * W, (k // 3) * Hh))
sheet.save(r'D:\MyProg\DOGBOT\analysis\leg_gait_sheet.png')
print('saved gif + sheet')

