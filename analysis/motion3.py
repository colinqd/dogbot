"""Final motion simulation: continuous branch, toe trail, clean labels."""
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
SHIN0 = math.atan2(A0[1] - K0[1], A0[0] - K0[0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = np.asarray(p, float) - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(dhip, dcrank, Qref):
    t2 = T2_0 + dhip; t1 = T1_0 + dcrank
    Cd = O1 + r_c * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Qref) < np.linalg.norm(q2 - Qref) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Q - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(t1=t1, t2=t2, dth=dth, C=Cd, K=Kd, Q=Qd,
                thigh=np.array([rot(q, dhip, H) for q in THIGH]),
                shin=np.array([rot(q, dth, Kd) for q in SHIN]),
                foot=np.array([rot(q, dth, Kd) for q in FOOT]),
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd))

N = 48
AMP_H = math.radians(11); AMP_C = math.radians(13)
poses = []
qref = Q.copy()
for i in range(N):
    ph = 2 * math.pi * i / N
    r = fk(AMP_H * math.sin(ph), AMP_C * math.sin(ph - 0.9), qref)
    if r is None:
        r = poses[-1]
    qref = r['Q']
    poses.append(r)

W, Hh = 900, 1000
SC = 3.15
OX, OY = 520, 200
def M(p):
    return (OX + p[0] * SC, OY - p[1] * SC)
GROUND_Y = -190

def draw(idx):
    r = poses[idx]
    img = Image.new('RGB', (W, Hh), (12, 12, 16)); dr = ImageDraw.Draw(img)
    gy = M((0, GROUND_Y))[1]
    dr.line([(0, gy), (W, gy)], fill=(50, 70, 50), width=2)
    for k in range(-8, 16):
        x0 = M((k * 20, GROUND_Y))[0]
        dr.line([(x0, gy - 6), (x0, gy)], fill=(40, 55, 40))
    dr.line([M(p) for p in BRK] + [M(BRK[0])], fill=(56, 42, 42), width=1)
    tr = [poses[j]['toe'] for j in range(max(0, idx - 18), idx + 1)]
    for a, b in zip(tr[:-1], tr[1:]):
        dr.line([M(a), M(b)], fill=(72, 62, 95), width=2)
    for poly, col in ((r['thigh'], (105, 115, 55)), (r['shin'], (85, 85, 100)), (r['foot'], (110, 55, 85))):
        dr.line([M(p) for p in poly] + [M(poly[0])], fill=col, width=2)
    for a, b, col, w in ((O1, r['C'], (210, 105, 210), 4), (r['C'], r['Q'], (250, 170, 55), 5),
                         (H, r['K'], (205, 215, 85), 5), (r['K'], r['A'], (160, 160, 175), 5),
                         (r['A'], r['toe'], (230, 100, 140), 5), (K0, Q, (90, 225, 145), 1)):
        dr.line([M(a), M(b)], fill=col, width=w)
    for p, col in ((H, (120, 200, 255)), (O1, (250, 115, 115)), (r['C'], (250, 170, 55)),
                   (r['Q'], (90, 225, 145)), (r['K'], (205, 215, 85)), (r['A'], (200, 200, 200)),
                   (r['toe'], (230, 100, 140))):
        x, y = M(p)
        dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill=col)
    knee_deg = math.degrees(r['dth'] + SHIN0 - (r['t2']))
    dr.text((16, 14), 'knee drive with the shin pin moved out  -  motion test', fill=(235, 235, 235))
    dr.text((16, 38), 'frame %02d/%d    hip %+5.1f deg    knee crank %+5.1f deg    knee angle %+5.1f deg'
            % (idx, N, math.degrees(r['t2'] - T2_0), math.degrees(r['t1'] - T1_0), knee_deg), fill=(195, 195, 195))
    dr.text((16, 60), 'toe (%6.1f, %6.1f)   leg length %.1f mm' % (r['toe'][0], r['toe'][1], np.linalg.norm(r['toe'] - H)), fill=(195, 195, 195))
    dr.text((16, 82), 'purple trail = toe path', fill=(120, 110, 150))
    return img

frames = [draw(i) for i in range(N)]
frames[0].save(r'D:\MyProg\DOGBOT\analysis\leg_gait.gif', save_all=True,
               append_images=frames[1:], duration=80, loop=0)
sel = [0, 8, 16, 24, 32, 40]
sheet = Image.new('RGB', (W * 3, Hh * 2), (0, 0, 0))
for k, i in enumerate(sel):
    sheet.paste(frames[i], ((k % 3) * W, (k // 3) * Hh))
sheet.save(r'D:\MyProg\DOGBOT\analysis\leg_gait_sheet.png')
knee = [math.degrees(p['dth'] + SHIN0 - p['t2']) for p in poses]
print('knee range %.1f..%.1f   toe x %.1f..%.1f' % (min(knee), max(knee), min(p['toe'][0] for p in poses), max(p['toe'][0] for p in poses)))
print('saved')

