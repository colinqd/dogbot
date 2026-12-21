"""Shin silhouette = union of ALL face-loop projections (robust to bad individual loops)."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
from outline_fix2 import part_loops2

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

geo, T = parts['小腿骨']
R, t = T[:3, :3], T[:3, 3]
loops = [lp @ R.T + t for lp in part_loops2(geo)]
print('faces loops', len(loops))
Q = np.array([-24.0, -72.0]); HORN = np.array([-16.0, -66.0]); RLOBE = 9.0

allp = np.vstack([lp[:, :2] for lp in loops] + [Q[None, :] + RLOBE, Q[None, :] - RLOBE])
lo = allp.min(0) - 1; hi = allp.max(0) + 1
h = 0.12
gx = np.arange(lo[0], hi[0] + h, h); gy = np.arange(lo[1], hi[1] + h, h)
X, Y = np.meshgrid(gx, gy)
G = np.zeros(X.shape, bool)
for lp in loops:
    P = lp[:, :2]
    ins = np.zeros(X.shape, bool)
    for i in range(len(P)):
        x1, y1 = P[i]; x2, y2 = P[(i + 1) % len(P)]
        if y1 == y2:
            continue
        cond = ((y1 > Y) != (y2 > Y))
        xin = (x2 - x1) * (Y - y1) / (y2 - y1) + x1
        ins ^= (cond & (X < xin))
    G |= ins
# lobe
d = Q - HORN; L2 = d @ d
tt = np.clip(((X - HORN[0]) * d[0] + (Y - HORN[1]) * d[1]) / L2, 0, 1)
G |= ((X - (HORN[0] + tt * d[0])) ** 2 + (Y - (HORN[1] + tt * d[1])) ** 2) <= RLOBE ** 2
print('inside cells', G.sum())

ny, nx = G.shape
start = None
for j in range(ny):
    idx = np.flatnonzero(G[j])
    if len(idx):
        start = (j, idx[0]); break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
contour = [start]; cur = start; prev_dir = 6
for _ in range(600000):
    for k in range(8):
        dd = (prev_dir + k) % 8
        nb = (cur[0] + neigh[dd][0], cur[1] + neigh[dd][1])
        if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
            cur = nb; prev_dir = (dd + 5) % 8; break
    else:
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

p = rdp(pts, 0.12)
x, y = p[:, 0], p[:, 1]
A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
print('outline pts', len(p), 'area %.1f' % A)
json.dump([[float(a), float(b)] for a, b in p], open(r'D:\MyProg\DOGBOT\cad\shin_poly2.json', 'w'))
print('bbox', np.round(p.min(0), 1), np.round(p.max(0), 1))
