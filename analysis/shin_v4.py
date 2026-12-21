"""Shin V2 with a faithful silhouette: union of FACE_OUTER_BOUND loops only."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, solid_points
from steplib import axis_placement
from outline_fix2 import edge_points
import re

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
E = s.ent

def outer_loops(geo):
    """Only FACE_OUTER_BOUND loops -> holes are not subtracted."""
    out = []
    seen, stack = set(), list(s.refs(geo))
    faces = []
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        if E.get(u, '').startswith('ADVANCED_FACE'):
            faces.append(u)
        stack.extend(v for v in s.refs(u) if v not in seen)
    for f in faces:
        for b in s.refs(f):
            if not E.get(b, '').startswith('FACE_OUTER_BOUND'):
                continue
            lp = s.refs(b)
            if not lp:
                continue
            pts = []
            for o in s.refs(lp[0]):
                m = re.search(r"ORIENTED_EDGE\s*\(\s*'[^']*'\s*,\s*\*\s*,\s*\*\s*,\s*#(\d+)\s*,\s*\.(T|F)\.", E.get(o, ''))
                if not m:
                    continue
                seg = edge_points(int(m.group(1)), m.group(2))
                if not seg:
                    continue
                if m.group(2) == 'F':
                    seg = seg[::-1]
                if pts and np.linalg.norm(pts[-1] - seg[0]) > 1e-6:
                    pts.append(seg[0])
                pts.extend(seg)
            if len(pts) > 2:
                out.append(np.array(pts))
    return out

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
loops = [lp @ R.T + t for lp in outer_loops(geo)]
print('outer loops', len(loops), 'areas', [round(float(abs(np.dot(l[:, 0], np.roll(l[:, 1], -1)) - np.dot(l[:, 1], np.roll(l[:, 0], -1)))) / 2, 1) for l in loops])

Q = np.array([-24.0, -72.0]); HORN = np.array([-16.0, -66.0]); RLOBE = 9.0
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
holes = [(h['x'], h['y'], max(h['r'], 2.4)) for h in spec['小腿骨']['holes'] if h['r'] > 0.3]
holes = [h for h in holes if not (abs(h[0] + 18.09) < 0.6 and abs(h[1] + 68.15) < 0.6)]
holes.append((Q[0], Q[1], 2.4))

allp = np.vstack([l[:, :2] for l in loops] + [[h[0], h[1]] for h in holes]
                 + [Q[None, :] + RLOBE + 2, Q[None, :] - RLOBE - 2, HORN[None, :]])
lo = allp.min(0) - 2; hi = allp.max(0) + 2
g = 0.1
gx = np.arange(lo[0], hi[0] + g, g); gy = np.arange(lo[1], hi[1] + g, g)
X, Y = np.meshgrid(gx, gy)
G = np.zeros(X.shape, bool)
for lp in loops:
    P = lp[:, :2]
    ins = np.zeros(X.shape, bool)
    for i in range(len(P)):
        x1, y1 = P[i]; x2, y2 = P[(i + 1) % len(P)]
        if y1 == y2:
            continue
        ins ^= (((y1 > Y) != (y2 > Y)) & (X < (x2 - x1) * (Y - y1) / (y2 - y1) + x1))
    G |= ins
d = Q - HORN; L2 = d @ d
tt = np.clip(((X - HORN[0]) * d[0] + (Y - HORN[1]) * d[1]) / L2, 0, 1)
G |= ((X - (HORN[0] + tt * d[0])) ** 2 + (Y - (HORN[1] + tt * d[1])) ** 2) <= RLOBE ** 2
print('cells', G.sum())

ny, nx = G.shape
start = None
for j in range(ny):
    idx = np.flatnonzero(G[j])
    if len(idx):
        start = (j, idx[0]); break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
ct = [start]; cur = start; pd_ = 6
for _ in range(900000):
    for k in range(8):
        dd = (pd_ + k) % 8
        nb = (cur[0] + neigh[dd][0], cur[1] + neigh[dd][1])
        if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
            cur = nb; pd_ = (dd + 5) % 8; break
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
print('outline pts', len(p), 'area %.1f  vol@12 %.0f' % (A, A * 12))

def dist(pt, poly):
    b = 1e9
    for i in range(len(poly)):
        a, c = poly[i], poly[(i + 1) % len(poly)]
        ab = c - a; L2 = ab @ ab
        tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
        b = min(b, np.linalg.norm(pt - (a + tt * ab)))
    return b
okall = True
for (hx, hy, hr) in holes:
    dd = dist(np.array([hx, hy]), p)
    st = 'OK' if dd > hr + 0.8 else 'CLOSE'
    okall &= (dd > hr + 0.8)
    print('  hole (%7.2f,%8.2f) r=%.1f edge=%.2f %s' % (hx, hy, hr, dd, st))
print('all holes ok:', okall)
json.dump([[float(a), float(b)] for a, b in p], open(r'D:\MyProg\DOGBOT\cad\shin_poly4.json', 'w'))
json.dump([[float(a), float(b), float(c)] for a, b, c in holes], open(r'D:\MyProg\DOGBOT\cad\shin_holes4.json', 'w'))
