"""Shin V2: union(outline, horn lobe) via raster tracing + moved pin hole."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

OUT = r'D:\MyProg\DOGBOT\cad'
shin = np.array(json.load(open(OUT + r'\outlines_fixed.json'))['小腿骨'], float)
spec = {p['name']: p for p in json.load(open(OUT + r'\spec_raw.json', encoding='utf-8'))}
C = np.array([-47.21, -12.82]); Q = np.array([-24.00, -72.00])
HORN = np.array([-16.0, -66.0]); RLOBE = 9.0

def inside_poly_vec(X, Y, poly):
    """even-odd inside test, vectorised over the grid."""
    inside = np.zeros(X.shape, bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % n]
        if y1 == y2:
            continue
        cond = ((y1 > Y) != (y2 > Y))
        xin = (x2 - x1) * (Y - y1) / (y2 - y1) + x1
        inside ^= (cond & (X < xin))
    return inside

lo = np.minimum(shin.min(0), Q - RLOBE) - 1
hi = np.maximum(shin.max(0), Q + RLOBE) + 1
h = 0.1
gx = np.arange(lo[0], hi[0] + h, h)
gy = np.arange(lo[1], hi[1] + h, h)
X, Y = np.meshgrid(gx, gy)
G = inside_poly_vec(X, Y, shin)
# lobe capsule
d = Q - HORN; L2 = d @ d
tt = np.clip(((X - HORN[0]) * d[0] + (Y - HORN[1]) * d[1]) / L2, 0, 1)
px = HORN[0] + tt * d[0]; py = HORN[1] + tt * d[1]
G |= ((X - px) ** 2 + (Y - py) ** 2) <= RLOBE ** 2
print('grid', G.shape, 'inside', G.sum())

ny, nx = G.shape
start = None
for j in range(ny):
    idx = np.flatnonzero(G[j])
    if len(idx):
        start = (j, idx[0]); break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
contour = [start]; cur = start; prev_dir = 6
for _ in range(400000):
    found = False
    for k in range(8):
        dd = (prev_dir + k) % 8
        nb = (cur[0] + neigh[dd][0], cur[1] + neigh[dd][1])
        if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
            cur = nb; prev_dir = (dd + 5) % 8; found = True; break
    if not found:
        break
    if cur == start and len(contour) > 10:
        break
    contour.append(cur)
pts = np.array([[gx[i], gy[j]] for (j, i) in contour])
print('contour', len(pts))

def rdp(p, eps):
    keep = np.zeros(len(p), bool); keep[0] = keep[-1] = True
    st = [(0, len(p) - 1)]
    while st:
        i, j = st.pop()
        a, b = p[i], p[j]
        ab = b - a; L = np.linalg.norm(ab)
        best, bi = -1, -1
        for k in range(i + 1, j):
            dd = abs(ab[0] * (p[k][1] - a[1]) - ab[1] * (p[k][0] - a[0])) / L if L > 1e-12 else np.linalg.norm(p[k] - a)
            if dd > best:
                best, bi = dd, k
        if best > eps:
            keep[bi] = True
            st += [(i, bi), (bi, j)]
    return p[keep]

p = rdp(pts, 0.1)
x, y = p[:, 0], p[:, 1]
A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
print('outline pts', len(p), 'area', round(A, 1), 'volume@12', round(A * 12, 0))
json.dump([[float(a), float(b)] for a, b in p], open(OUT + r'\shin_poly.json', 'w'))
print('bbox', np.round(p.min(0), 2), np.round(p.max(0), 2))
