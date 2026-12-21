"""Tessellate STEP BREP faces (fan from centroid) and paint 3 orthographic views."""
import sys, math, os
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from layout import part_loops, face_loops

OUTDIR = r'D:\MyProg\DOGBOT\analysis'
s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
E = s.ent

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
    seen.add(key); parts.append((nm, geo, T))

def faces_of(geo):
    out = []
    seen = set(); stack = list(s.refs(geo))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        if E.get(u, '').startswith('ADVANCED_FACE'):
            out.append(u)
        stack.extend(v for v in s.refs(u) if v not in seen)
    return out

# Build triangles: (part_idx, verts(N,3))
tris = []
for pi, (nm, geo, T) in enumerate(parts):
    R, t = T[:3, :3], T[:3, 3]
    for f in faces_of(geo):
        refs = s.refs(f)
        surf = refs[-2] if len(refs) >= 2 else None
        sn = E.get(surf, '')
        for lp in face_loops(s, f):
            W = lp @ R.T + t
            c = W.mean(0)
            n = len(W)
            for i in range(n):
                tris.append((pi, np.array([c, W[i], W[(i + 1) % n]])))
print('triangles', len(tris))

cols = [(235, 75, 75), (65, 140, 235), (85, 205, 105), (240, 190, 55), (175, 95, 240),
        (250, 135, 35), (55, 215, 215), (230, 75, 175), (155, 215, 55), (105, 105, 245),
        (230, 185, 135), (85, 225, 185), (210, 210, 85), (165, 165, 165), (255, 115, 155)]

W_ = H_ = 1000
views = [('XY', 0, 1, 2), ('XZ', 0, 2, 1), ('YZ', 1, 2, 0), ('Y-X', 1, 0, 2)]
imgs = []
allv = np.vstack([t[1] for t in tris])
for vn, ax, ay, az in views:
    lo = allv[:, [ax, ay]].min(0); hi = allv[:, [ax, ay]].max(0)
    sc = min(W_ / (hi[0] - lo[0]), H_ / (hi[1] - lo[1])) * 0.94
    ox = (W_ - sc * (hi[0] - lo[0])) / 2
    oy = (H_ - sc * (hi[1] - lo[1])) / 2
    def P(v):
        return (ox + (v[ax] - lo[0]) * sc, oy + (hi[1] - v[ay]) * sc)
    order = sorted(range(len(tris)), key=lambda i: -tris[i][1][:, az].mean())
    img = Image.new('RGB', (W_, H_), (14, 14, 18))
    dr = ImageDraw.Draw(img)
    light = np.array([0.35, 0.45, 0.82])
    light = light / np.linalg.norm(light)
    for i in order:
        pi, v = tris[i]
        n = np.cross(v[1] - v[0], v[2] - v[0])
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n = n / ln
        sh = 0.35 + 0.65 * abs(n @ light)
        c = tuple(int(min(255, x * sh)) for x in cols[pi % len(cols)])
        dr.polygon([P(v[0]), P(v[1]), P(v[2])], fill=c)
    dr.text((8, 8), vn, fill=(255, 255, 255))
    imgs.append(img)
combo = Image.new('RGB', (W_ * 4, H_))
for i, im in enumerate(imgs):
    combo.paste(im, (W_ * i, 0))
combo.save(os.path.join(OUTDIR, 'solid_views.png'))
print('saved')
