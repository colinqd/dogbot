import numpy as np, math
from PIL import Image, ImageDraw, ImageFont
O1 = np.array([-14.29, -5.00]); O2 = np.array([-14.29, -25.40]); H = O2.copy()
K = np.array([1.90, -83.17]); C = np.array([-47.21, -12.82]); Q = np.array([-18.09, -68.15])
A = np.array([45.86, -116.22]); S = np.array([5.61, -68.64]); F = np.array([47.46, -104.33])
TOE = np.array([36.78, -183.61]); P2 = np.array([-7.82, -48.51])
L_t = np.linalg.norm(K - H); L_s = np.linalg.norm(A - K); L_cr = np.linalg.norm(C - O1)
L_cp = np.linalg.norm(Q - C); L_arm = np.linalg.norm(Q - K); L_h2 = np.linalg.norm(P2 - O2)

W, Hh = 1500, 1250
img = Image.new('RGB', (W, Hh), (14, 14, 18)); dr = ImageDraw.Draw(img)
SC = 5.4
def M(p):
    return (140 + (p[0] + 60) * SC, 90 + (0 - p[1]) * SC)

def link(a, b, col, w=7):
    dr.line([M(a), M(b)], fill=col, width=w)
# ground
dr.rectangle([M((-34.4, 10.2)), M((64.9, -40.6))], outline=(120, 120, 140), width=2)
# links
link(O1, C, (235, 120, 220))           # crank (凸轮)
link(C, Q, (90, 200, 220))             # 大腿肌
link(K, H, (200, 210, 90))             # thigh bone
link(O2, P2, (240, 150, 80))           # horn2
link(P2, K, (200, 210, 90))
link(Q, K, (200, 210, 90))
link(K, A, (150, 150, 160))            # shin
link(A, TOE, (240, 100, 140))          # foot
link(S, F, (120, 200, 120))            # 小腿肌
link(S, K, (200, 210, 90))
link(A, F, (240, 100, 140))
dr.line([M(O1), M(O2)], fill=(120, 120, 140), width=2, )
for p, lab in [(O1, 'O1 (servo1)'), (O2, 'O2/H (servo2=hip)'), (C, 'C crank pin'), (Q, 'Q knee drive'),
               (K, 'K knee'), (A, 'A ankle'), (TOE, 'toe'), (S, 'S strut'), (F, 'F strut'), (P2, 'P horn pin')]:
    x, y = M(p)
    dr.ellipse([x - 7, y - 7, x + 7, y + 7], outline=(255, 255, 255), width=2)
    dr.text((x + 10, y - 6), lab, fill=(255, 255, 255))
dr.text((20, 20), 'dual-servo hip leg  |  links: thigh %.1f  shin %.1f  crank %.1f  coupler %.1f  knee-arm %.1f  horn2 %.1f'
        % (L_t, L_s, L_cr, L_cp, L_arm, L_h2), fill=(230, 230, 230))
img.save(r'D:\MyProg\DOGBOT\analysis\leg_schematic.png')
print('ok')
