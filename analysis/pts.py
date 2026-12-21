import sys, os
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, cylinders, solid_points
from steplib import axis_placement
from PIL import Image, ImageDraw

np.set_printoptions(suppress=True, precision=2)

def build(conv='A1invA2'):
    s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
    inst = []
    def walk(pd, T, depth, hist):
        rep = pd_rep.get(pd)
        inst.append(dict(pd=pd, rep=rep, geo=geom_rep.get(rep), T=T.copy(), depth=depth, hist=hist))
        for k in children.get(pd, []):
            krep = pd_rep.get(k)
            key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
            ts = pair_rel.get(key, [])
            for i, t in enumerate(ts):
                ap = s.refs(t)
                A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
                M = A1 @ np.linalg.inv(A2) if conv == 'A1invA2' else A2 @ np.linalg.inv(A1)
                walk(k, T @ M, depth + 1, hist + (i,))
    root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
    walk(root, np.eye(4), 0, ())
    return s, inst

s, inst = build()
seen = set()
items = []
for r in inst:
    if r['depth'] == 0 or not r['geo']:
        continue
    key = (r['pd'], tuple(np.round(r['T'], 2).ravel()))
    if key in seen:
        continue
    seen.add(key)
    T = r['T']
    P = solid_points(s, r['geo'])
    W = P @ T[:3, :3].T + T[:3, 3]
    cz = []
    for rad, p, ax in cylinders(s, r['geo']):
        cz.append((rad, T[:3, :3] @ np.array(p) + T[:3, 3], T[:3, :3] @ np.array(ax)))
    items.append((r['pd'], W, cz))

cols = [(230, 80, 80), (80, 160, 230), (90, 200, 120), (240, 190, 70), (170, 110, 220),
        (240, 130, 60), (60, 210, 210), (200, 80, 160), (140, 200, 60), (120, 120, 220),
        (220, 180, 140), (100, 220, 180), (200, 200, 90), (150, 150, 150), (255, 120, 160)]
W_, H_ = 900, 900
views = [('XY', 0, 1), ('XZ', 0, 2), ('YZ', 1, 2)]
imgs = []
allP = np.vstack([it[1] for it in items])
for vn, ax, ay in views:
    lo, hi = allP[:, [ax, ay]].min(0), allP[:, [ax, ay]].max(0)
    pad = 0.06 * max(hi - lo)
    lo -= pad; hi += pad
    sc = min(W_ / (hi[0] - lo[0]), H_ / (hi[1] - lo[1]))
    ox = (W_ - sc * (hi[0] - lo[0])) / 2
    oy = (H_ - sc * (hi[1] - lo[1])) / 2
    img = Image.new('RGB', (W_, H_), (15, 15, 20))
    dr = ImageDraw.Draw(img)
    for k, (pd, W, cz) in enumerate(items):
        c = cols[k % len(cols)]
        sx = ox + (W[:, ax] - lo[0]) * sc
        sy = oy + (hi[1] - W[:, ay]) * sc
        for x, y in zip(sx, sy):
            dr.point((x, y), fill=c)
        # cylinders as circles
        for rad, p, a in cz:
            if rad < 0.8:
                continue
            if abs(a[ax]) < 0.9 and abs(a[ay]) < 0.9:
                continue
            cx = ox + (p[ax] - lo[0]) * sc
            cy = oy + (hi[1] - p[ay]) * sc
            dr.ellipse([cx - rad * sc, cy - rad * sc, cx + rad * sc, cy + rad * sc], outline=(255, 255, 255))
    dr.text((8, 8), vn, fill=(255, 255, 255))
    imgs.append(img)
combo = Image.new('RGB', (W_ * 3, H_))
for i, im in enumerate(imgs):
    combo.paste(im, (W_ * i, 0))
combo.save(r'D:\MyProg\DOGBOT\analysis\points.png')
print('ok')
for pd, W, cz in items:
    print(pd, 'bbox', np.round(W.min(0), 1), np.round(W.max(0), 1))
    for rad, p, a in sorted(cz, key=lambda x: -x[0])[:6]:
        print('    r=%.2f p=%s a=%s' % (rad, np.round(p, 1), np.round(a, 2)))
