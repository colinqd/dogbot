import struct, sys
import numpy as np
from PIL import Image, ImageDraw

def read_stl(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    return a[:, 12:48].copy().view('<f4').astype(np.float64).reshape(n, 3, 3)

def vol(tri):
    v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
    return abs(np.einsum('ij,ij->i', v0, np.cross(v1, v2)).sum() / 6.0)

files = [('小腿骨_V2', r'D:\MyProg\DOGBOT\cad\优化版\小腿骨_V2.STL'),
         ('大腿肌_V3', r'D:\MyProg\DOGBOT\cad\优化版\大腿肌_V3.STL')]
imgs = []
W = H = 760
for name, f in files:
    tri = read_stl(f)
    print('%-10s tris=%6d  volume=%9.1f mm3  (%.2f cm3, %.1f g PLA)' % (name, len(tri), vol(tri), vol(tri) / 1000, vol(tri) / 1000 * 1.24))
    pts = tri.reshape(-1, 3)
    lo, hi = pts.min(0), pts.max(0)
    sc = min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1])) * 0.85
    ox = (W - sc * (hi[0] - lo[0])) / 2 - lo[0] * sc
    oy = (H + sc * (hi[1] - lo[1])) / 2 + lo[1] * sc
    img = Image.new('RGB', (W, H), (14, 14, 18)); dr = ImageDraw.Draw(img)
    order = np.argsort(-tri[:, :, 2].mean(1))
    light = np.array([0.3, 0.45, 0.84]); light /= np.linalg.norm(light)
    for i in order:
        t = tri[i]
        n = np.cross(t[1] - t[0], t[2] - t[0])
        ln = np.linalg.norm(n)
        if ln < 1e-12:
            continue
        n = n / ln
        sh = 0.35 + 0.65 * abs(n @ light)
        c = tuple(int(min(255, v * sh)) for v in (95, 200, 235))
        dr.polygon([(ox + p[0] * sc, oy - p[1] * sc) for p in t], fill=c)
    dr.text((10, 10), name, fill=(255, 255, 255))
    imgs.append(img)
combo = Image.new('RGB', (W * 2, H))
for i, im in enumerate(imgs):
    combo.paste(im, (W * i, 0))
combo.save(r'D:\MyProg\DOGBOT\analysis\v2_parts.png')
print('saved v2_parts.png')
