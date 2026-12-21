"""Final assembly drawing (2D): all parts, balloons, detail of the E joint, BOM, specs."""
import sys, json, math, os
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

FP = r'C:\Windows\Fonts\msyh.ttc'
def _f(sz):
    return ImageFont.truetype(FP, sz) if os.path.exists(FP) else ImageFont.load_default()
F_TITLE = _f(34); F_H = _f(22); F_T = _f(17); F_S = _f(14); F_XS = _f(12)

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

J = {p['name']: p['outline'] for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
J.update(json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json', encoding='gb18030')))
shin = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly5.json')), float)
coupler = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\coupler_poly.json')), float)

OUT = {
    '髋关节双舵机座': np.array(J['髋关节双舵机座'], float)[:, :2],
    '凸轮': np.array(J['凸轮'], float)[:, :2],
    '大腿骨': np.array(J['大腿骨'], float)[:, :2],
    '小腿骨_V2': shin,
    '脚': np.array(J['脚'], float)[:, :2],
    '大腿肌_V3': coupler,
    '小腿肌': np.array(J['小腿肌'], float)[:, :2],
}
COL = {
    '髋关节双舵机座': (120, 120, 132),
    '凸轮': (215, 140, 215),
    '大腿骨': (150, 165, 90),
    '小腿骨_V2': (120, 190, 240),
    '脚': (200, 110, 150),
    '大腿肌_V3': (250, 175, 60),
    '小腿肌': (110, 205, 185),
}

A = np.array([-14.29, -5.00]); B = np.array([-14.29, -25.40]); C = np.array([-47.21, -12.82])
D = np.array([-7.82, -48.51]); E = np.array([-24.00, -72.00]); F = np.array([1.90, -83.17])
G = np.array([45.86, -116.22]); H = np.array([5.61, -68.64]); JJ = np.array([47.46, -104.33])
K = np.array([36.78, -183.61])
PTS = [('A', A), ('B', B), ('C', C), ('D', D), ('E', E, '新'), ('F', F), ('G', G), ('H', H), ('J', JJ), ('K', K)]

W, Himg = 2400, 1650
img = Image.new('RGB', (W, Himg), (255, 255, 255))
dr = ImageDraw.Draw(img)

# ---------- main view ----------
VX0, VY0, VW, VH = 40, 90, 1330, 1330
lo = np.array([-60, -195]); hi = np.array([80, 10])
sc = min(VW / (hi[0] - lo[0]), VH / (hi[1] - lo[1]))
ox = VX0 + VW / 2 - sc * (lo[0] + hi[0]) / 2
oy = VY0 + VH / 2 + sc * (lo[1] + hi[1]) / 2
def M(p):
    return (ox + p[0] * sc, oy - p[1] * sc)

order = ['髋关节双舵机座', '凸轮', '大腿骨', '小腿肌', '小腿骨_V2', '大腿肌_V3', '脚']
for k in order:
    poly = OUT[k]
    dr.line([M(q) for q in poly] + [M(poly[0])], fill=COL[k], width=3)

# centre lines
for p1, p2 in ((A, C), (B, F), (F, G), (G, K), (B, D), (H, JJ)):
    dr.line([M(p1), M(p2)], fill=(180, 190, 200), width=1)
for lab, p in [(x[0], x[1]) for x in PTS]:
    x, y = M(p)
    dr.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(255, 255, 255), outline=(30, 30, 40), width=2)
    dr.text((x + 9, y - 9), lab, fill=(20, 20, 30), font=F_T)

dr.text((50, 40), '双舵机髋部腿 —— 总装图（V2）', fill=(15, 15, 20), font=F_TITLE)
dr.text((50, 80), '视图：装配正视图（XY 平面）  单位：mm', fill=(90, 90, 100), font=F_S)

# ---------- detail of E joint ----------
DX0, DY0, DW, DH = 1410, 90, 950, 560
lo2 = np.array([-36, -88]); hi2 = np.array([10, -61])
sc2 = min(DW / (hi2[0] - lo2[0]), DH / (hi2[1] - lo2[1])) * 0.90
ox2 = DW / 2 - sc2 * (lo2[0] + hi2[0]) / 2
oy2 = DH / 2 + sc2 * (lo2[1] + hi2[1]) / 2
dr_main = dr
detail = Image.new('RGB', (DW, DH), (255, 255, 255))
dr = ImageDraw.Draw(detail)
def M2(p):
    return (ox2 + p[0] * sc2, oy2 - p[1] * sc2)
for k in ('大腿骨', '小腿骨_V2', '大腿肌_V3', '凸轮'):
    poly = OUT[k]
    dr.line([M2(q) for q in poly] + [M2(poly[0])], fill=COL[k], width=3)
for p, lab, col in ((E, 'E 新孔', (20, 110, 60)), (F, 'F 膝孔', (30, 30, 40)),
                    (np.array([-18.09, -68.15]), 'E0 旧孔', (130, 130, 140))):
    x, y = M2(p)
    dr.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(255, 255, 255), outline=col, width=2)
    dr.text((x + 8, y - 8), lab, fill=col, font=F_T)
dr.text((14, 10), 'A 向详图 —— 驱动臂 E（本次改动）', fill=(15, 15, 20), font=F_H)
dr.text((14, 44), 'F→E = 28.21（原 25.00）   方向 156.67°', fill=(70, 70, 80), font=F_S)
dr.text((14, 68), '与 F–G 夹角 166.39°（原约 180°），外旋 13.61°', fill=(70, 70, 80), font=F_S)
dr.text((14, 92), 'φ4.8 新销孔；旧孔取消，连杆中心距 C–E = 63.57', fill=(70, 70, 80), font=F_S)
img.paste(detail, (DX0, DY0))
dr = dr_main
dr.rectangle([DX0, DY0, DX0 + DW, DY0 + DH], outline=(120, 120, 130), width=2)

# ---------- BOM ----------
BX, BY = 1410, 690
dr.text((BX, BY), '明细表', fill=(15, 15, 20), font=F_H)
rows = [
    ('1', '髋关节双舵机座', 1, 'PLA', '19.0 g', '—'),
    ('2', '凸轮', 1, 'PLA', '5.2 g', '—'),
    ('3', '大腿骨', 1, 'PLA', '5.8 g', '—'),
    ('4', '小腿骨', 1, 'PLA', '15.0 g', '★ 改+槽'),
    ('5', '脚', 1, 'PLA', '7.7 g', '—'),
    ('6', '大腿肌', 1, 'PLA', '5.1 g', '★ 改'),
    ('7', '小腿肌', 1, 'PLA', '2.7 g', '—'),
    ('8', 'DS3225 25kg 舵机', 2, '成品', '60 g', '—'),
]
hdr = ['序号', '名称', '数量', '材料', '质量', '备注']
cw = [60, 250, 60, 80, 90, 90]
y = BY + 38
x = BX
for i, h in enumerate(hdr):
    dr.rectangle([x, y, x + cw[i], y + 30], fill=(232, 236, 242), outline=(140, 145, 155))
    dr.text((x + 8, y + 6), h, fill=(20, 20, 30), font=F_S)
    x += cw[i]
y += 30
for r in rows:
    x = BX
    for i, v in enumerate(r):
        dr.rectangle([x, y, x + cw[i], y + 28], outline=(175, 180, 190))
        dr.text((x + 8, y + 5), str(v), fill=(35, 35, 45), font=F_S)
        x += cw[i]
    y += 28

# ---------- specs ----------
SY = y + 26
dr.text((BX, SY), '主要技术参数', fill=(15, 15, 20), font=F_H)
specs = [
    '大腿 60.00   小腿 55.00   脚 68.00   曲柄 R33.84   连杆 63.57',
    '传动角 μ = 45.3°（原 25.3°）      传动比 1.67（原 3.06）',
    '0.5 kg 趾载舵机力矩 2.98 kg·cm（原 5.45，改善 1.83 倍）',
    '髋关节行程 −21° … +26°            膝关节 13.5° … 52.4°',
    '整机 3 kg / 4 腿 时，舵机1 峰值约 4.4 kg·cm（21 kg·cm 的 21%）',
    '连杆与大腿骨中心线间隙 5.6 mm（9 mm 腰身实体余量约 1.1 mm）',
    '小腿减重槽：宽 8、端心距 14（总长 22）、深 12 贯穿；避让 F/G 的 Ø15 沉孔',
]
yy = SY + 36
for t in specs:
    dr.text((BX, yy), '· ' + t, fill=(55, 55, 65), font=F_S)
    yy += 26

# ---------- title block ----------
tx, ty, tw, th = 40, Himg - 130, W - 80, 100
dr.rectangle([tx, ty, tx + tw, ty + th], outline=(30, 30, 40), width=3)
dr.line([(tx + tw - 620, ty), (tx + tw - 620, ty + th)], fill=(30, 30, 40), width=2)
dr.line([(tx + tw - 620, ty + 50), (tx + tw, ty + 50)], fill=(30, 30, 40), width=2)
dr.text((tx + 18, ty + 16), '双舵机髋部腿 V2', fill=(15, 15, 20), font=F_H)
dr.text((tx + 18, ty + 56), '比例 1:1    单位 mm    2026-12-05', fill=(70, 70, 80), font=F_S)
dr.text((tx + tw - 600, ty + 12), '设计：DSH 自动化建模    材料：PLA / 成品舵机', fill=(70, 70, 80), font=F_S)
dr.text((tx + tw - 600, ty + 62), '图号 DB-HIP-V2-00    版本 B    共 1 页', fill=(70, 70, 80), font=F_S)

img.save(r'D:\MyProg\DOGBOT\analysis\assembly_drawing.png')
print('saved assembly_drawing.png', img.size)
