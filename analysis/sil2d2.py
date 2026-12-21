import sys, os, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from layout import part_loops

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
seen = set(); parts = []
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key)
    parts.append((nm, geo, T))

W = H = 1500
cols = [(235, 75, 75), (65, 140, 235), (85, 205, 105), (240, 190, 55), (175, 95, 240),
        (250, 135, 35), (55, 215, 215), (230, 75, 175), (155, 215, 55), (105, 105, 245),
        (230, 185, 135), (85, 225, 185), (210, 210, 85), (165, 165, 165), (255, 115, 155)]

def area(loop):
    x, y = loop[:, 0], loop[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

pl = [(nm, part_loops(s, geo), T) for nm, geo, T in parts]
allp = np.vstack([lp @ T[:3, :3].T + T[:3, 3] for nm, lps, T in pl for lp in lps])
lo, hi = allp[:, :2].min(0), allp[:, :2].max(0)
sc = min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1])) * 0.93
ox = (W - sc * (hi[0] - lo[0])) / 2
oy = (H - sc * (hi[1] - lo[1])) / 2
def S(p):
    return (ox + (p[0] - lo[0]) * sc, oy + (hi[1] - p[1]) * sc)

img = Image.new('RGB', (W, H), (12, 12, 16))
dr = ImageDraw.Draw(img, 'RGBA')
for k, (nm, lps, T) in enumerate(pl):
    P = [lp @ T[:3, :3].T + T[:3, 3] for lp in lps]
    big = max(P, key=area)
    c = cols[k % len(cols)]
    dr.polygon([S(p) for p in big[:, :2]], fill=c + (200,), outline=(255, 255, 255, 255))
img.save(r'D:\MyProg\DOGBOT\analysis\sil2.png')
print('ok')
