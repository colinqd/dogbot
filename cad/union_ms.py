"""Union outline via raster + Moore boundary tracing (deterministic, no arc algebra)."""
import math, json
import numpy as np

C = np.array([-47.21, -12.82]); Q = np.array([-24.00, -72.00])
R = 8.5; w = 4.5

def inside_shapes(p):
    # capsule around C-Q of half width w
    d = Q - C; L2 = d @ d
    t = np.clip(((p - C) @ d) / L2, 0, 1)
    if np.linalg.norm(p - (C + t * d)) <= w:
        return True
    return (np.linalg.norm(p - C) <= R) or (np.linalg.norm(p - Q) <= R)

lo = np.minimum(C, Q) - R - 1
hi = np.maximum(C, Q) + R + 1
h = 0.1
nx = int((hi[0] - lo[0]) / h) + 1
ny = int((hi[1] - lo[1]) / h) + 1
gx = lo[0] + np.arange(nx) * h
gy = lo[1] + np.arange(ny) * h
G = np.zeros((ny, nx), bool)
for j in range(ny):
    for i in range(nx):
        G[j, i] = inside_shapes(np.array([gx[i], gy[j]]))
print('grid', G.shape, 'inside', G.sum())

# Moore boundary tracing
start = None
for j in range(ny):
    for i in range(nx):
        if G[j, i]:
            start = (j, i); break
    if start: break
neigh = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
contour = [start]
cur = start
prev_dir = 6  # start looking from left
for _ in range(200000):
    found = False
    for k in range(8):
        d = (prev_dir + k) % 8
        nb = (cur[0] + neigh[d][0], cur[1] + neigh[d][1])
        if 0 <= nb[0] < ny and 0 <= nb[1] < nx and G[nb[0], nb[1]]:
            cur = nb
            prev_dir = (d + 5) % 8
            found = True
            break
    if not found:
        break
    if cur == start and len(contour) > 10:
        break
    contour.append(cur)
pts = np.array([[gx[i], gy[j]] for (j, i) in contour])
print('contour pts', len(pts))

def rdp(pts, eps):
    keep = np.zeros(len(pts), bool); keep[0] = keep[-1] = True
    st = [(0, len(pts) - 1)]
    while st:
        i, j = st.pop()
        a, b = pts[i], pts[j]
        ab = b - a; L = np.linalg.norm(ab)
        best, bi = -1, -1
        for k in range(i + 1, j):
            dd = abs(ab[0] * (pts[k][1] - a[1]) - ab[1] * (pts[k][0] - a[0])) / L if L > 1e-12 else np.linalg.norm(pts[k] - a)
            if dd > best:
                best, bi = dd, k
        if best > eps:
            keep[bi] = True
            st += [(i, bi), (bi, j)]
    return pts[keep]

for eps in (0.05, 0.1, 0.2):
    p = rdp(pts, eps)
    x, y = p[:, 0], p[:, 1]
    A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
    print('eps %.2f pts %3d area %.1f vol@5.5 %.0f' % (eps, len(p), A, A * 5.5))
    if eps == 0.1:
        np.save(r'D:\MyProg\DOGBOT\cad\coupler_poly.npy', p)
        json.dump([[float(a), float(b)] for a, b in p], open(r'D:\MyProg\DOGBOT\cad\coupler_poly.json', 'w'))
