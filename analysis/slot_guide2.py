"""Find a lightening slot that is fully INSIDE the shin, then draw the guide."""
import sys, json, math, os
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

FP = r'C:\Windows\Fonts\msyh.ttc'
F1 = ImageFont.truetype(FP, 20) if os.path.exists(FP) else ImageFont.load_default()
F2 = ImageFont.truetype(FP, 15) if os.path.exists(FP) else ImageFont.load_default()
F3 = ImageFont.truetype(FP, 13) if os.path.exists(FP) else ImageFont.load_default()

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
T = parts['小腿骨'][1]
R = T[:3, :3]; t = T[:3, 3]
poly = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly5.json')), float)
loc = (np.column_stack([poly[:, 0], poly[:, 1], np.zeros(len(poly))]) - t) @ R
LO = loc[:, :2]

def tl(x, y):
    q = R.T @ (np.array([x, y, 0.0]) - t)
    return np.array([q[0], q[1]])

F = tl(1.90, -83.17); G = tl(45.86, -116.22); E = tl(-24.0, -72.0)

def segdist(pt, a, b):
    ab = b - a
    tt = max(0.0, min(1.0, (pt - a) @ ab / (ab @ ab)))
    return float(np.linalg.norm(pt - (a + tt * ab)))

def inside(pt, p):
    x, y = pt; c = False
    for i in range(len(p)):
        x1, y1 = p[i]; x2, y2 = p[(i + 1) % len(p)]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1):
            c = not c
    return c

def cl(pt, p):
    b = 1e9
    for i in range(len(p)):
        a, c = p[i], p[(i + 1) % len(p)]
        ab = c - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b

u = (G - F); Lfg = np.linalg.norm(u); u = u / Lfg
n = np.array([-u[1], u[0]])
best = None
for r in (4.0, 3.5, 3.0, 2.5):
    for off in np.arange(-10, 10.1, 0.5):
        for ln in (20.0, 18.0, 16.0, 14.0, 12.0, 10.0):
            for c0 in np.arange(0.10, 0.95, 0.01):
                c = F + u * (Lfg * c0) + n * off
                a = c - u * (ln / 2); b = c + u * (ln / 2)
                if not (inside(a, LO) and inside(b, LO) and inside(c, LO)):
                    continue
                if min(cl(a, LO), cl(b, LO), cl(c, LO)) < r + 1.5:
                    continue
                if min(segdist(F, a, b) - 7.5, segdist(G, a, b) - 7.5,
                       segdist(E, a, b) - 3.4) < r + 1.0:
                    continue
                best = (r, a, b)
                break
            if best:
                break
        if best:
            break
    if best:
        break
if best is None:
    print('NO FEASIBLE SLOT'); sys.exit(0)
sr, sa, sb = best
print('slot r=%.1f len=%.1f  local A=(%.2f,%.2f) B=(%.2f,%.2f)' %
      (sr, np.linalg.norm(sb - sa), sa[0], sa[1], sb[0], sb[1]))
print('clearance %.2f %.2f %.2f' % (cl(sa, LO), cl((sa + sb) / 2, LO), cl(sb, LO)))
ang = math.degrees(math.atan2(u[1], u[0]))

def stadium(p1, p2, r, n_=40):
    d = p2 - p1; L = np.linalg.norm(d); uu = d / L
    nrm = np.array([-uu[1], uu[0]]); a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n_), math.sin(a0 - math.pi * i / n_)]) for i in range(n_ + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n_), math.sin(a0 + math.pi - math.pi * i / n_)]) for i in range(n_ + 1)]
    return np.array(pts)

slot = stadium(sa, sb, sr)
CEN = (sa + sb) / 2
LEN = float(np.linalg.norm(sb - sa))
removed = (math.pi * sr * sr + 2 * sr * LEN) * 12
final_vol = 14048 - removed

W, H = 1500, 980
lo = LO.min(0) - 12; hi = LO.max(0) + 12
sc = min((W - 470) / (hi[0] - lo[0]), (H - 110) / (hi[1] - lo[1]))
ox = 30 - lo[0] * sc
oy = H - 45 + lo[1] * sc
def M(p):
    return (ox + p[0] * sc, oy - p[1] * sc)

img = Image.new('RGB', (W, H), (18, 18, 22)); dr = ImageDraw.Draw(img)
dr.line([M(p) for p in LO] + [M(LO[0])], fill=(140, 200, 255), width=3)
dr.line([M(p) for p in slot] + [M(slot[0])], fill=(255, 160, 60), width=3)
dr.ellipse([M(sa)[0] - 4, M(sa)[1] - 4, M(sa)[0] + 4, M(sa)[1] + 4], fill=(255, 160, 60))
for p, lab, col in ((F, 'F 膝孔 φ4.8', (205, 215, 85)), (G, 'G 踝孔 φ4.8', (205, 215, 85)),
                    (E, 'E 驱动孔 φ4.8', (95, 235, 150))):
    x, y = M(p)
    dr.ellipse([x - 9, y - 9, x + 9, y + 9], outline=col, width=3)
    dr.text((x + 13, y - 9), lab, fill=col, font=F3)
for h in (F, G):
    ring = [h + 7.5 * np.array([math.cos(a), math.sin(a)]) for a in np.linspace(0, 2 * math.pi, 72)]
    dr.line([M(q) for q in ring], fill=(125, 125, 85), width=1)
c = M(CEN)
dr.line([(c[0] - 20, c[1]), (c[0] + 20, c[1])], fill=(255, 255, 255), width=1)
dr.line([(c[0], c[1] - 20), (c[0], c[1] + 20)], fill=(255, 255, 255), width=1)
dr.text((12, 12), '小腿骨_V2 —— 手工开减重槽（零件坐标系，单位 mm）', fill=(245, 245, 245), font=F1)
dr.text((12, 44), '基准面：零件顶面   槽中心 (%.2f, %.2f)   端心距 %.1f / 总长 %.1f   宽 %.1f (R%.1f)   深 12 贯穿'
        % (CEN[0], CEN[1], LEN, LEN + 2 * sr, 2 * sr, sr), fill=(205, 205, 205), font=F2)
dr.text((12, 70), '槽方向：与 F–G 连线平行（%.2f°）   距外形最小 %.1f mm' % (ang, min(cl(sa, LO), cl(sb, LO)) - sr),
        fill=(150, 220, 170), font=F3)
dr.text((12, 94), 'F/G 外圆为 Ø15×2 沉孔；槽边与沉孔壁已保留 ≥1 mm 实体',
        fill=(150, 220, 170), font=F3)
steps = [
    ('操作步骤', F2, (255, 255, 255)),
    ('① 打开 小腿骨_V2.SLDPRT，选【顶面】→ 草图绘制', F3, (220, 220, 220)),
    ('② 画【直槽口】：中心 (%.2f, %.2f)' % (CEN[0], CEN[1]), F3, (220, 220, 220)),
    ('     端心距 %.1f（总长 %.1f），宽 %.1f，方向 %.2f°' % (LEN, LEN + 2 * sr, 2 * sr, ang), F3, (220, 220, 220)),
    ('③ 特征 →【拉伸切除】→ 完全贯穿 (12 mm)', F3, (220, 220, 220)),
    ('④ 保存：体积 %.0f → %.0f mm³' % (14048, final_vol), F3, (255, 210, 120)),
    ('     质量 %.1f g（原 %.1f g）' % (final_vol / 1000 * 1.24, 14048 / 1000 * 1.24), F3, (255, 210, 120)),
]
y = 620
for txt, fnt, col in steps:
    dr.text((980, y), txt, fill=col, font=fnt)
    y += 30
img.save(r'D:\MyProg\DOGBOT\analysis\slot_guide.png')
print('saved; final vol %.0f (%.1f g)' % (final_vol, final_vol / 1000 * 1.24))
