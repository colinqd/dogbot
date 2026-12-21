"""Shin V3: outline = body + disc(r9 @ E) + band (no protruding cap at the body end)."""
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
big = max(loops, key=lambda l: 0.5 * abs(np.dot(l[:, 0], np.roll(l[:, 1], -1)) - np.dot(l[:, 1], np.roll(l[:, 0], -1))))

Q = np.array([-24.0, -72.0]); F = np.array([1.90, -83.17]); G = np.array([45.86, -116.22])
RLOBE = 9.0

def dist_to(pt, poly):
    b = 1e9
    for i in range(len(poly)):
        a, c = poly[i], poly[(i + 1) % len(poly)]
        ab = c - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b

# pick a band end A along Q->F that is comfortably inside the body
best = None
for tt in np.arange(0.25, 1.01, 0.05):
    A = Q + (F - Q) * tt
    dd = dist_to(A, big[:, :2])
    if dd >= RLOBE + 2.0:
        best = (tt, A, dd); break
if best is None:
    for tt in np.arange(0.1, 1.01, 0.05):
        A = Q + (F - Q) * tt
        dd = dist_to(A, big[:, :2])
        if best is None or dd > best[2]:
            best = (tt, A, dd)
tt, A, ddA = best
print('band A =', np.round(A, 2), 't=%.2f clearance=%.2f' % (tt, ddA))

spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
holes = [(h['x'], h['y'], max(h['r'], 2.4)) for h in spec['小腿骨']['holes'] if h['r'] > 0.3]
holes = [h for h in holes if not (abs(h[0] + 18.09) < 0.6 and abs(h[1] + 68.15) < 0.6)]
holes.append((Q[0], Q[1], 2.4))

allp = np.vstack([big[:, :2], [Q + RLOBE + 3, Q - RLOBE - 3], [A]])
lo = allp.min(0) - 2; hi = allp.max(0) + 2
g = 0.1
gx = np.arange(lo[0], hi[0] + g, g); gy = np.arange(lo[1], hi[1] + g, g)
X, Y = np.meshgrid(gx, gy)
P = big[:, :2]
ins = np.zeros(X.shape, bool)
for i in range(len(P)):
    x1, y1 = P[i]; x2, y2 = P[(i + 1) % len(P)]
    if y1 == y2:
        continue
    ins ^= (((y1 > Y) != (y2 > Y)) & (X < (x2 - x1) * (Y - y1) / (y2 - y1) + x1))
G = ins.copy()
G |= ((X - Q[0]) ** 2 + (Y - Q[1]) ** 2) <= RLOBE ** 2
# band = intersection of two half-planes around the Q->A axis
u = (A - Q); Lb = np.linalg.norm(u); u = u / Lb
n = np.array([-u[1], u[0]])
rel_x = X - Q[0]; rel_y = Y - Q[1]
proj = rel_x * u[0] + rel_y * u[1]
per = rel_x * n[0] + rel_y * n[1]
R2 = 4.0
G |= ((X - A[0]) ** 2 + (Y - A[1]) ** 2) <= R2 ** 2
rad = RLOBE + (R2 - RLOBE) * np.clip(proj / Lb, 0, 1)
G |= (proj >= 0) & (proj <= Lb) & (np.abs(per) <= rad)

ny, nx = G.shape
start = None
for j in range(ny):
    idx = np.flatnonzero(G[j])
    if len(idx):
        start = (j, idx[0]); break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
ct = [start]; cur = start; pdir = 6
for _ in range(900000):
    for k in range(8):
        dd = (pdir + k) % 8
        nb = (cur[0] + neigh[dd][0], cur[1] + neigh[dd][1])
        if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
            cur = nb; pdir = (dd + 5) % 8; break
    else:
        break
    if cur == start and len(ct) > 10:
        break
    ct.append(cur)
pts = np.array([[gx[i], gy[j]] for (j, i) in ct])

def rdp(p, eps):
    keep = np.zeros(len(p), bool); keep[0] = keep[-1] = True
    st = [(0, len(p) - 1)]
    while st:
        i, j = st.pop()
        a, b = p[i], p[j]
        ab = b - a; L = np.linalg.norm(ab)
        bst, bi = -1, -1
        for k in range(i + 1, j):
            dd = abs(ab[0] * (p[k][1] - a[1]) - ab[1] * (p[k][0] - a[0])) / L if L > 1e-12 else np.linalg.norm(p[k] - a)
            if dd > bst:
                bst, bi = dd, k
        if bst > eps:
            keep[bi] = True
            st += [(i, bi), (bi, j)]
    return p[keep]

p = rdp(pts, 0.1)
A2 = 0.5 * abs(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))
print('outline pts', len(p), 'area %.1f vol@12 %.0f' % (A2, A2 * 12))
print('bbox', np.round(p.min(0), 2), np.round(p.max(0), 2))
ok = True
for (hx, hy, hr) in holes:
    dd = dist_to(np.array([hx, hy]), p)
    ok &= dd > hr + 1.0
    print('  hole (%7.2f,%8.2f) r=%.1f edge=%.2f' % (hx, hy, hr, dd))
print('holes ok', ok)
# how far does the lobe exceed the original body?
extra = [pt for pt in p if not (0.5 * abs(np.dot(big[:, 0], np.roll(big[:, 1], -1)) - np.dot(big[:, 1], np.roll(big[:, 0], -1))) and False)]
json.dump([[float(a), float(b)] for a, b in p], open(r'D:\MyProg\DOGBOT\cad\shin_poly5.json', 'w'))
json.dump([[float(a), float(b), float(c)] for a, b, c in holes], open(r'D:\MyProg\DOGBOT\cad\shin_holes5.json', 'w'))
print('saved')
