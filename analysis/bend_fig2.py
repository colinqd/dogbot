import math, os
import numpy as np
from PIL import Image, ImageDraw, ImageFont
FP = r'C:\Windows\Fonts\msyh.ttc'
F1 = ImageFont.truetype(FP, 16) if os.path.exists(FP) else ImageFont.load_default()
F2 = ImageFont.truetype(FP, 13) if os.path.exists(FP) else ImageFont.load_default()

F = np.array([1.90, -83.17]); G = np.array([45.86, -116.22]); C = np.array([-47.21, -12.82])
E0 = np.array([-18.09, -68.15]); E1 = np.array([-24.0, -72.0])

W = H = 900
xr = (-38, 62); yr = (-128, -58)
sc = min(W / (xr[1] - xr[0]), H / (yr[1] - yr[0])) * 0.80
ox = W / 2 - sc * (xr[0] + xr[1]) / 2
oy = H / 2 + sc * (yr[0] + yr[1]) / 2
def M(p):
    return (ox + p[0] * sc, oy - p[1] * sc)

img = Image.new('RGB', (W, H), (12, 12, 16)); dr = ImageDraw.Draw(img)
dr.line([M(F), M(G)], fill=(160, 160, 175), width=4)
dr.text(M(G), 'G 踝', fill=(190, 190, 200), font=F1, anchor='lm')
dr.text((((M(F)[0] + M(G)[0]) / 2) + 6, ((M(F)[1] + M(G)[1]) / 2) - 18), '小腿轴线 F→G', fill=(150, 150, 165), font=F2)

def dashed(a, b, col, w=2, dash=9):
    a = np.array(a); b = np.array(b); L = np.linalg.norm(b - a); n = max(2, int(L // dash))
    for i in range(n + 1):
        t0 = i / (n + 1); t1 = (i + 0.5) / (n + 1)
        dr.line([tuple(a + (b - a) * t0), tuple(a + (b - a) * t1)], fill=col, width=w)

dashed(M(F), M(E0), (155, 125, 125), 3)
dr.line([M(F), M(E1)], fill=(95, 235, 150), width=6)

# coupler stubs (truncated)
def stub(E, col, L=34):
    v = C - E; u = v / np.linalg.norm(v)
    dr.line([M(E), M(E + u * L)], fill=col, width=5)
    p = M(E + u * L)
    dr.polygon([(p[0] + 10, p[1] - 2), (p[0] + 10, p[1] + 2), (p[0] + 16, p[1])], fill=col)
stub(E0, (120, 92, 92))
stub(E1, (250, 170, 55))

a0 = math.atan2((E0 - F)[1], (E0 - F)[0]); a1 = math.atan2((E1 - F)[1], (E1 - F)[0])
r = 120
dr.line([(M(F)[0] + r * math.cos(t), M(F)[1] - r * math.sin(t)) for t in np.linspace(a0, a1, 40)],
        fill=(255, 230, 120), width=3)
mid = (a0 + a1) / 2
dr.text((M(F)[0] + (r + 16) * math.cos(mid) - 14, M(F)[1] - (r + 16) * math.sin(mid) - 10),
        '13.6°', fill=(255, 230, 120), font=F1)

for p, lab, col, dx in ((F, 'F  膝关节', (205, 215, 85), 14),
                        (E0, 'E0  旧位（共线 180°）', (155, 125, 125), 14),
                        (E1, "E1  新位（166.4°）", (95, 235, 150), 14)):
    x, y = M(p)
    dr.ellipse([x - 9, y - 9, x + 9, y + 9], outline=col, width=3)
    dr.text((x + dx, y), lab, fill=col, font=F2, anchor='lm')

dr.text((22, 20), '驱动臂 E–F 与小腿轴线 F–G 的夹角', fill=(238, 238, 238), font=F1)
dr.text((22, 48), '旧：E、F、G 三点共线（180.0°）→ 传动角 μ = 25.3°', fill=(205, 150, 150), font=F2)
dr.text((22, 72), '新：把 E 绕 F 外旋 13.6°，夹角 166.4° → μ = 45.3°，膝力矩 ×1.83', fill=(130, 230, 160), font=F2)
dr.text((22, 96), '若只加长不旋转（E 仍在 F–G 延长线上），μ 只从 25.3° 变 26.6° —— 等于没用', fill=(230, 200, 120), font=F2)
dr.text((22, 862), '虚线 = 旧驱动臂  绿 = 新驱动臂  橙/暗红箭头 = 连杆 E→C 方向', fill=(150, 150, 150), font=F2)
img.save(r'D:\MyProg\DOGBOT\analysis\lever_bend.png')
print('saved')

