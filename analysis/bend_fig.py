import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import os
FP = r'C:\Windows\Fonts\msyh.ttc'
F1 = ImageFont.truetype(FP, 15) if os.path.exists(FP) else ImageFont.load_default()
F2 = ImageFont.truetype(FP, 13) if os.path.exists(FP) else ImageFont.load_default()

F = np.array([1.90, -83.17]); G = np.array([45.86, -116.22]); C = np.array([-47.21, -12.82])
E0 = np.array([-18.09, -68.15]); E1 = np.array([-24.0, -72.0])

W = H = 900
SC = 7.4
OX, OY = 470, 640
def M(p):
    return (OX + p[0] * SC, OY - p[1] * SC)

img = Image.new('RGB', (W, H), (12, 12, 16)); dr = ImageDraw.Draw(img)
# shin axis F->G
dr.line([M(F), M(G)], fill=(150, 150, 165), width=3)
dr.text((M(G)[0] + 8, M(G)[1] - 8), '小腿轴线 F→G', fill=(150, 150, 165), font=F2)
# lever old (dashed)
def dashed(a, b, col, w=2, dash=7):
    a = np.array(a); b = np.array(b); L = np.linalg.norm(b - a)
    n = int(L // dash)
    for i in range(n + 1):
        t0 = i / (n + 1); t1 = (i + 0.55) / (n + 1)
        dr.line([tuple(a + (b - a) * t0), tuple(a + (b - a) * t1)], fill=col, width=w)
dashed(M(F), M(E0), (150, 120, 120), 2)
dashed(M(E0), M(C), (120, 90, 90), 2)
# lever new
dr.line([M(F), M(E1)], fill=(95, 235, 150), width=5)
dr.line([M(E1), M(C)], fill=(250, 170, 55), width=5)
# angle arc
r = 150
a0 = math.atan2((E0 - F)[1], (E0 - F)[0])
a1 = math.atan2((E1 - F)[1], (E1 - F)[0])
pts = []
for t in np.linspace(a0, a1, 30):
    pts.append((M(F)[0] + r * math.cos(t), M(F)[1] - r * math.sin(t)))
dr.line(pts, fill=(255, 230, 120), width=2)
mid = (a0 + a1) / 2
dr.text((M(F)[0] + (r + 12) * math.cos(mid) - 26, M(F)[1] - (r + 12) * math.sin(mid) - 8),
        '13.6°', fill=(255, 230, 120), font=F1)
for p, lab, col in ((F, 'F 膝', (205, 215, 85)), (E0, 'E0 旧 (180°)', (150, 120, 120)),
                    (E1, "E1 新 (166.4°)", (95, 235, 150)), (C, 'C 凸轮销', (250, 170, 55))):
    x, y = M(p)
    dr.ellipse([x - 7, y - 7, x + 7, y + 7], outline=col, width=2)
    dr.text((x + 11, y - 8), lab, fill=col, font=F2)
dr.text((20, 18), '驱动臂 E–F 与小腿轴线 F–G 的夹角', fill=(235, 235, 235), font=F1)
dr.text((20, 44), '旧：三点共线（180.0°）→ 传动角 μ=25.3°', fill=(200, 150, 150), font=F2)
dr.text((20, 68), '新：弯折 13.6°（166.4°）→ μ=45.3°，力矩 ×1.83', fill=(120, 230, 150), font=F2)
dr.text((20, 860), '虚线=旧连杆路径  绿=新驱动臂(E–F)  橙=连杆(E–C)', fill=(150, 150, 150), font=F2)
img.save(r'D:\MyProg\DOGBOT\analysis\lever_bend.png')
print('saved')

