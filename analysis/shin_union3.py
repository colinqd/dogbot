"""Shin V2: silhouette = traced union + a disc of (hole_r+4) around every hole, then cut holes."""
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
Q = np.array([-24.0, -72.0]); HORN = np.array([-16.0, -66.0]); RLOBE = 9.0

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
holes_w = [(h['x'], h['y'], max(h['r'], 2.4)) for h in spec['小腿骨']['holes'] if h['r'] > 0.3]
holes_w = [h for h in holes_w if not (abs(h[0] + 18.09) < 0.6 and abs(h[1] + 68.15) < 0.6)]
holes_w.append((Q[0], Q[1], 2.4))
print('holes', [(round(a, 1), round(b, 1), c) for a, b, c in holes_w])

allp = np.vstack([lp[:, :2] for lp in loops] + [[h[0], h[1]] for h in holes_w]
                 + [Q[None, :] + RLOBE + 4, Q[None, :] - RLOBE - 4])
lo = allp.min(0) - 1; hi = allp.max(0) + 1
hgrid = 0.12
gx = np.arange(lo[0], hi[0] + hgrid, hgrid); gy = np.arange(lo[1], hi[1] + hgrid, hgrid)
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
d = Q - HORN; L2 = d @ d
tt = np.clip(((X - HORN[0]) * d[0] + (Y - HORN[1]) * d[1]) / L2, 0, 1)
G |= ((X - (HORN[0] + tt * d[0])) ** 2 + (Y - (HORN[1] + tt * d[1])) ** 2) <= RLOBE ** 2
for (hx, hy, hr) in holes_w:
    G |= ((X - hx) ** 2 + (Y - hy) ** 2) <= (hr + 4.0) ** 2
print('inside cells', G.sum())

ny, nx = G.shape
start = None
for j in range(ny):
    idx = np.flatnonzero(G[j])
    if len(idx):
        start = (j, idx[0]); break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
contour = [start]; cur = start; prev_dir = 6
for _ in range(800000):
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

def rdp(p, eps):
    keep = np.zeros(len(p), bool); keep[0] = keep[-1] = True
    st = [(0, len(p) - 1)]
    while st:
        i, j = st.pop()
        a, b = p[i], p[j]
        ab = b - a; Ln = np.linalg.norm(ab)
        best, bi = -1, -1
        for k in range(i + 1, j):
            dd = abs(ab[0] * (p[k][1] - a[1]) - ab[1] * (p[k][0] - a[0])) / Ln if Ln > 1e-12 else np.linalg.norm(p[k] - a)
            if dd > best:
                best, bi = dd, k
        if best > eps:
            keep[bi] = True
            st += [(i, bi), (bi, j)]
    return p[keep]

p = rdp(pts, 0.12)
x, y = p[:, 0], p[:, 1]
A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
print('outline pts', len(p), 'area %.1f  vol@12 %.0f' % (A, A * 12))
# verify holes inside
def inside(pt, poly):
    xx, yy = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % len(poly)]
        if ((y1 > yy) != (y2 > yy)) and (xx < (x2 - x1) * (yy - y1) / (y2 - y1 + 1e-15) + x1):
            c = not c
    return c
def dist(pt, poly):
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        ab = b - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        best = min(best, np.linalg.norm(pt - (a + tt * ab)))
    return best
ok = True
for (hx, hy, hr) in holes_w:
    dd = dist(np.array([hx, hy]), p)
    flag = dd > hr + 0.8
    ok &= flag
    print('  hole (%.1f,%.1f) r=%.1f  edge_dist=%.2f  %s' % (hx, hy, hr, dd, 'OK' if flag else 'TOO CLOSE'))
print('all holes OK:', ok)
json.dump([[float(a), float(b)] for a, b in p], open(r'D:\MyProg\DOGBOT\cad\shin_poly3.json', 'w'))
json.dump([[float(a), float(b), float(c)] for a, b, c in holes_w], open(r'D:\MyProg\DOGBOT\cad\shin_holes.json', 'w'))
