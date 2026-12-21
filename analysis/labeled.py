"""Annotated reference drawing with lettered joints + animated version."""
import sys, json, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import os
_fp = r'C:\Windows\Fonts\msyh.ttc'
FONT = ImageFont.truetype(_fp, 15) if os.path.exists(_fp) else ImageFont.load_default()
FS = ImageFont.truetype(_fp, 13) if os.path.exists(_fp) else ImageFont.load_default()

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
J = json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))
THIGH = np.array(J['大腿骨'], float); SHIN = np.array(J['小腿骨'], float); FOOT = np.array(J['脚'], float)
BRK = np.array(spec['髋关节双舵机座']['outline'], float)
MUS = np.array(spec['大腿肌']['outline'], float)

A_ = np.array([-14.29, -5.00]); B_ = np.array([-14.29, -25.40])
C_ = np.array([-47.21, -12.82]); D_ = np.array([-7.82, -48.51])
E_ = np.array([-24.00, -72.00]); F_ = np.array([1.90, -83.17])
G_ = np.array([45.86, -116.22]); H_ = np.array([5.61, -68.64])
J_ = np.array([47.46, -104.33]); K_ = np.array([36.78, -183.61])

PTS = [
    ('A', A_, '舵机1 输出轴（膝驱动曲柄的回转中心）', (250, 115, 115)),
    ('B', B_, '舵机2 输出轴 = 髋关节（大腿骨绕其转动）', (120, 200, 255)),
    ('C', C_, '凸轮销（曲柄端，R33.84）', (250, 170, 55)),
    ('D', D_, '摇臂销（髋驱动，R24，摇臂→大腿骨）', (240, 150, 90)),
    ('E', E_, '膝驱动销（小腿骨上，R28.2，本次要外移的点）', (90, 225, 145)),
    ('F', F_, '膝关节（大腿骨 与 小腿骨）', (205, 215, 85)),
    ('G', G_, '踝关节（小腿骨 与 脚）', (200, 200, 200)),
    ('H', H_, '斜撑销·上（大腿骨 与 小腿肌）', (150, 210, 190)),
    ('J', J_, '斜撑销·下（脚 与 小腿肌）', (150, 210, 190)),
    ('K', K_, '趾尖（脚端）', (230, 100, 140)),
]

W, Hh = 1500, 1050
SC = 4.1
OX, OY = 620, 160
def M(p):
    return (OX + p[0] * SC, OY - p[1] * SC)

img = Image.new('RGB', (W, Hh), (12, 12, 16)); dr = ImageDraw.Draw(img)
dr.line([M(p) for p in BRK] + [M(BRK[0])], fill=(58, 44, 44), width=2)
dr.line([M(p) for p in THIGH] + [M(THIGH[0])], fill=(105, 115, 55), width=2)
dr.line([M(p) for p in SHIN] + [M(SHIN[0])], fill=(85, 85, 100), width=2)
dr.line([M(p) for p in FOOT] + [M(FOOT[0])], fill=(110, 55, 85), width=2)
for a, b, col, w in ((A_, C_, (210, 105, 210), 5), (C_, E_, (250, 170, 55), 6),
                      (B_, F_, (205, 215, 85), 6), (F_, G_, (160, 160, 175), 6),
                      (G_, K_, (230, 100, 140), 6), (B_, D_, (235, 150, 90), 5),
                      (D_, F_, (205, 215, 85), 6), (H_, J_, (120, 200, 175), 4),
                      (F_, H_, (205, 215, 85), 6), (G_, J_, (230, 100, 140), 6)):
    dr.line([M(a), M(b)], fill=col, width=w)

for lab, p, txt, col in PTS:
    x, y = M(p)
    dr.ellipse([x - 11, y - 11, x + 11, y + 11], fill=(15, 15, 20), outline=col, width=3)
    bb = dr.textbbox((0, 0), lab)
    dr.text((x - (bb[2] - bb[0]) / 2, y - 8), lab, fill=col)

dr.text((30, 24), '双舵机髋部 —— 点位字母对照图（设计位姿）', fill=(240, 240, 240), font=FS)
lx, ly = 950, 90
for lab, p, txt, col in PTS:
    dr.ellipse([lx, ly + 2, lx + 16, ly + 18], outline=col, width=2)
    bb = dr.textbbox((0, 0), lab)
    dr.text((lx + 8 - (bb[2] - bb[0]) / 2, ly + 4), lab, fill=col)
    dr.text((lx + 26, ly + 3), '%s  (%6.2f, %7.2f)' % (lab, p[0], p[1]), fill=(230, 230, 230))
    dr.text((lx + 250, ly + 3), txt, fill=(160, 160, 160), font=FS)
    ly += 34
dr.text((30, 990), '粉色 = 舵机曲柄  橙色 = 大腿肌连杆  黄绿 = 大腿骨  灰 = 小腿骨  粉 = 脚  青 = 小腿肌',
        fill=(150, 150, 150))
img.save(r'D:\MyProg\DOGBOT\analysis\points_labeled.png')

# ---------- animated version ----------
L_t = 60.0; r_c = float(np.linalg.norm(C_ - A_)); r_q = float(np.linalg.norm(E_ - F_)); L = float(np.linalg.norm(C_ - E_))
T2_0 = math.atan2(F_[1] - B_[1], F_[0] - B_[0]); T1_0 = math.atan2(C_[1] - A_[1], C_[0] - A_[0])
SHIN0 = math.atan2(G_[1] - F_[1], G_[0] - F_[0])

def rot(p, a, o):
    c, s = math.cos(a), math.sin(a); d = np.asarray(p, float) - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def fk(dhip, dcrank, Qref):
    t2 = T2_0 + dhip; t1 = T1_0 + dcrank
    Cd = A_ + r_c * np.array([math.cos(t1), math.sin(t1)])
    Kd = B_ + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L + r_q or d < abs(L - r_q):
        return None
    a = (L**2 - r_q**2 + d**2) / (2 * d); h = math.sqrt(max(0.0, L**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - Qref) < np.linalg.norm(q2 - Qref) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(E_ - F_)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(t1=t1, t2=t2, dth=dth, C=Cd, K=Kd, Q=Qd,
                thigh=np.array([rot(q, dhip, B_) for q in THIGH]),
                shin=np.array([rot(q, dth, Kd) for q in SHIN]),
                foot=np.array([rot(q, dth, Kd) for q in FOOT]),
                G=rot(G_, dth, Kd), J=rot(J_, dth, Kd), H=rot(H_, dhip, B_),
                toe=rot(K_, dth, Kd))

N = 48
poses = []
qref = E_.copy()
for i in range(N):
    ph = 2 * math.pi * i / N
    r = fk(math.radians(11) * math.sin(ph), math.radians(13) * math.sin(ph - 0.9), qref)
    if r is None:
        r = poses[-1]
    qref = r['Q']
    poses.append(r)

W2, H2 = 900, 1000
SC2 = 3.15
OX2, OY2 = 520, 200
def M2(p):
    return (OX2 + p[0] * SC2, OY2 - p[1] * SC2)

def draw(idx):
    r = poses[idx]
    img = Image.new('RGB', (W2, H2), (12, 12, 16)); dr = ImageDraw.Draw(img)
    gy = M2((0, -190))[1]
    dr.line([(0, gy), (W2, gy)], fill=(50, 70, 50), width=2)
    dr.line([M2(p) for p in BRK] + [M2(BRK[0])], fill=(56, 42, 42), width=1)
    tr = [poses[j]['toe'] for j in range(max(0, idx - 18), idx + 1)]
    for a, b in zip(tr[:-1], tr[1:]):
        dr.line([M2(a), M2(b)], fill=(72, 62, 95), width=2)
    for poly, col in ((r['thigh'], (105, 115, 55)), (r['shin'], (85, 85, 100)), (r['foot'], (110, 55, 85))):
        dr.line([M2(p) for p in poly] + [M2(poly[0])], fill=col, width=2)
    for a, b, col, w in ((A_, r['C'], (210, 105, 210), 4), (r['C'], r['Q'], (250, 170, 55), 5),
                         (B_, r['K'], (205, 215, 85), 5), (r['K'], r['G'], (160, 160, 175), 5),
                         (r['G'], r['toe'], (230, 100, 140), 5), (r['K'], r['H'], (205, 215, 85), 4),
                         (r['H'], r['J'], (120, 200, 175), 3), (r['G'], r['J'], (230, 100, 140), 4)):
        dr.line([M2(a), M2(b)], fill=col, width=w)
    for lab, p in (('A', A_), ('B', B_), ('C', r['C']), ('E', r['Q']), ('F', r['K']),
                   ('G', r['G']), ('H', r['H']), ('J', r['J']), ('K', r['toe'])):
        x, y = M2(p)
        dr.ellipse([x - 12, y - 12, x + 12, y + 12], fill=(230, 230, 235), outline=(30, 30, 30), width=2)
        bb = dr.textbbox((0, 0), lab)
        dr.text((x - (bb[2] - bb[0]) / 2, y - 8), lab, fill=(15, 15, 20), font=FONT)
    dr.text((16, 12), 'motion test  -  A..K = joints (see points_labeled.png)', fill=(230, 230, 230), font=FS)
    dr.text((16, 34), 'frame %02d/%d   hip %+5.1f  crank %+5.1f  knee %+5.1f deg'
            % (idx, N, math.degrees(r['t2'] - T2_0), math.degrees(r['t1'] - T1_0),
               math.degrees(r['dth'] + SHIN0 - r['t2'])), fill=(190, 190, 190))
    return img

frames = [draw(i) for i in range(N)]
frames[0].save(r'D:\MyProg\DOGBOT\analysis\leg_motion_labeled.gif', save_all=True,
               append_images=frames[1:], duration=80, loop=0)
sel = [0, 8, 16, 24, 32, 40]
sheet = Image.new('RGB', (W2 * 3, H2 * 2), (0, 0, 0))
for k, i in enumerate(sel):
    sheet.paste(frames[i], ((k % 3) * W2, (k // 3) * H2))
sheet.save(r'D:\MyProg\DOGBOT\analysis\leg_motion_labeled_sheet.png')
print('saved')


