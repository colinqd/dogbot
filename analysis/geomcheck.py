"""Overlay: original shin silhouette vs new shin (both in assembly coords) + hole check."""
import sys, json, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import os
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

FP = r'C:\Windows\Fonts\msyh.ttc'
F1 = ImageFont.truetype(FP, 16) if os.path.exists(FP) else ImageFont.load_default()
F2 = ImageFont.truetype(FP, 13) if os.path.exists(FP) else ImageFont.load_default()

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, geom_rep.get(rep), T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
seen = set(); parts = {}
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo or 'Servo' in nm:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.setdefault(nm, (geo, T))

orig = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))['小腿骨'], float)[:, :2]
new = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly4.json')), float)

J = {'F': (1.90, -83.17), 'G': (45.86, -116.22), 'E_new': (-24.00, -72.00), 'E_old': (-18.09, -68.15)}

W, H = 1250, 980
lo = np.minimum(np.minimum(orig.min(0), new.min(0)), [-40, -130]) - 3
hi = np.maximum(np.maximum(orig.max(0), new.max(0)), [55, -55]) + 3
sc = min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1])) * 0.86
ox = W / 2 - sc * (lo[0] + hi[0]) / 2
oy = H / 2 + sc * (lo[1] + hi[1]) / 2
def M(p):
    return (ox + p[0] * sc, oy - p[1] * sc)

img = Image.new('RGB', (W, H), (12, 12, 16)); dr = ImageDraw.Draw(img)
dr.line([M(p) for p in orig] + [M(orig[0])], fill=(120, 120, 135), width=2)
dr.line([M(p) for p in new] + [M(new[0])], fill=(95, 235, 150), width=3)
for k, (x, y) in J.items():
    c = (255, 175, 60) if k.startswith('E') else (200, 210, 240)
    if k == 'E_old':
        c = (150, 90, 90)
    px, py = M((x, y))
    dr.ellipse([px - 8, py - 8, px + 8, py + 8], outline=c, width=3)
    dr.text((px + 12, py - 7), '%s (%.1f, %.1f)' % (k, x, y), fill=c, font=F2)

# key dimensions
def ang(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
F_, G_ = np.array(J['F']), np.array(J['G'])
En, Eo = np.array(J['E_new']), np.array(J['E_old'])
txt = [
    ('灰 = 原小腿骨轮廓  绿 = 新小腿骨轮廓（同一装配坐标系）', (230, 230, 230), F1),
    ('F→E_新 臂长 %.2f mm，方向 %.2f°' % (np.linalg.norm(En - F_), ang(F_, En)), (130, 230, 160), F2),
    ('F→E_旧 臂长 %.2f mm，方向 %.2f°' % (np.linalg.norm(Eo - F_), ang(F_, Eo)), (200, 150, 150), F2),
    ('F→G 轴线方向 %.2f°   → 新臂与轴线夹角 %.2f°（旧 %.2f°）'
     % (ang(F_, G_), (ang(F_, En) - ang(F_, G_)) % 360, (ang(F_, Eo) - ang(F_, G_)) % 360), (200, 200, 200), F2),
]
y = 18
for t, c, f in txt:
    dr.text((22, y), t, fill=c, font=f)
    y += 26
img.save(r'D:\MyProg\DOGBOT\analysis\shin_geom_check.png')
print('saved')
print('new bbox', np.round(new.min(0), 2), np.round(new.max(0), 2))
print('orig bbox', np.round(orig.min(0), 2), np.round(orig.max(0), 2))
for k, (x, yv) in J.items():
    print('%s (%.2f,%.2f) r=%.2f ang_from_F=%.2f' % (k, x, yv, np.linalg.norm(np.array([x, yv]) - F_), ang(F_, (x, yv))))
