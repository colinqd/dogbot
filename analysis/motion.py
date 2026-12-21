"""Motion simulation: gait-like sequence of the leg (animated GIF + contact sheet)."""
import sys, json, math
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from layout import part_loops

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
THIGH = np.array(spec['大腿骨']['outline'], float)
SHIN = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))['小腿骨'], float)
FOOT = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))['脚'], float)
BRK = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json')).get('髋关节双舵机座', spec['髋关节双舵机座']['outline']), float)

H = np.array([-14.29, -25.40]); K0 = np.array([1.90, -83.17]); A0 = np.array([45.86, -116.22])
Q = np.array([-24.0, -72.0]); TOE0 = np.array([36.78, -183.61])
C = np.array([-47.21, -12.82]); O1 = np.array([-14.29, -5.00])
L_t = 60.0; r_c = float(np.linalg.norm(C - O1)); r_q = float(np.linalg.norm(Q - K0))
L = float(np.linalg.norm(C - Q))
T2_0 = math.atan2(K0[1] - H[1], K0[0] - H[0])
T1_0 = math.atan2(C[1] - O1[1], C[0] - O1[0])
SHIN_T = math.atan2(A0[1] - K0[1], A0[0] - K0[0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = np.asarray(p, float) - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(dhip, dcrank):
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
    Qd = q1 if np.linalg.norm(q1 - Q) < np.linalg.norm(q2 - Q) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Q - K0)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(C=Cd, K=Kd, Q=Qd,
                thigh=np.array([rot(q, dhip, H) for q in THIGH]),
                shin=np.array([rot(q, dth, Kd) for q in SHIN]),
                foot=np.array([rot(q, dth, Kd) for q in FOOT]),
                A=rot(A0, dth, Kd), toe=rot(TOE0, dth, Kd))

W, Hh = 760, 900
SC = 4.2
OX, OY = 400, 130
def M(p):
    return (OX + p[0] * SC, OY - p[1] * SC)

def frame(dhip, dcrank, idx, note=''):
    img = Image.new('RGB', (W, Hh), (12, 12, 16)); dr = ImageDraw.Draw(img)
    dr.line([(0, M((0, -190))[1]), (W, M((0, -190))[1])], fill=(40, 45, 40), width=2)
    # bracket ghost
    dr.line([M(p) for p in BRK] + [M(BRK[0])], fill=(60, 45, 45), width=1)
    r = fk(dhip, dcrank)
    if r is None:
        dr.text((20, 20), 'unreachable', fill=(255, 80, 80))
        return img
    for poly, col, w in ((r['thigh'], (110, 120, 55), 2), (r['shin'], (95, 95, 110), 2), (r['foot'], (120, 60, 90), 2)):
        dr.line([M(p) for p in poly] + [M(poly[0])], fill=col, width=w)
    for a, b, col, w in ((O1, r['C'], (215, 110, 215), 4), (r['C'], r['Q'], (255, 175, 60), 5),
                         (H, r['K'], (210, 220, 90), 5), (r['K'], r['A'], (165, 165, 180), 5),
                         (r['A'], r['toe'], (235, 105, 145), 5), (K0, Q, (95, 235, 150), 1)):
        dr.line([M(a), M(b)], fill=col, width=w)
    for p, col in ((H, (120, 200, 255)), (O1, (255, 120, 120)), (r['C'], (255, 175, 60)),
                   (r['Q'], (95, 235, 150)), (r['K'], (210, 220, 90)), (r['toe'], (235, 105, 145))):
        x, y = M(p)
        dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill=col)
    dr.text((18, 16), 'dual-servo hip leg  -  motion test', fill=(230, 230, 230))
    dr.text((18, 40), 'hip %+5.1f deg   knee-crank %+5.1f deg   shin rel %+5.1f deg'
            % (math.degrees(dhip), math.degrees(dcrank), math.degrees(r['K'][0] - r['K'][0]) + 0), fill=(190, 190, 190))
    dr.text((18, 62), 'toe  (%7.1f, %7.1f)' % (r['toe'][0], r['toe'][1]), fill=(190, 190, 190))
    if note:
        dr.text((18, 86), note, fill=(255, 200, 120))
    return img

# gait-like: stance (slow, knee extends) then swing (fast, knee folds)
frames = []
N = 36
for i in range(N):
    ph = 2 * math.pi * i / N
    # hip swings; knee crank does 2:1 (typical walk)
    dhip = math.radians(17) * math.sin(ph)
    dcrank = math.radians(22) * math.sin(ph - 0.9) + math.radians(8)
    frames.append(frame(dhip, dcrank, i))

frames[0].save(r'D:\MyProg\DOGBOT\analysis\leg_motion.gif', save_all=True,
               append_images=frames[1:], duration=90, loop=0)
print('gif frames', len(frames))

# contact sheet
sel = [0, 6, 12, 18, 24, 30]
sheet = Image.new('RGB', (W * 3, Hh * 2), (0, 0, 0))
for k, i in enumerate(sel):
    sheet.paste(frames[i], ((k % 3) * W, (k // 3) * Hh))
sheet.save(r'D:\MyProg\DOGBOT\analysis\leg_motion_sheet.png')
print('saved sheet')
