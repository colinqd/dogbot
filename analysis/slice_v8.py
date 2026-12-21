"""STL z-slice occupancy helper + feasibility of V8 pivots on the real V7 parts."""
from __future__ import annotations
import struct, math, json
import numpy as np

CAD = r'D:\MyProg\DOGBOT\cad'
NEW = CAD + r'\优化版'


def load_stl(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    off = 84
    V = np.empty((n, 3, 3), dtype=np.float64)
    for i in range(n):
        v = struct.unpack('<12f', d[off:off + 48])
        off += 50
        V[i, 0] = v[3:6]; V[i, 1] = v[6:9]; V[i, 2] = v[9:12]
    return V


def slice_segments(tris, z):
    """Return list of 2D segments (p1,p2) where triangles cross plane z."""
    zs = tris[:, :, 2]
    lo = zs.min(axis=1); hi = zs.max(axis=1)
    sel = (lo < z) & (hi > z)
    segs = []
    for t in tris[sel]:
        pts = []
        for i in range(3):
            a = t[i]; b = t[(i + 1) % 3]
            if (a[2] - z) * (b[2] - z) < 0:
                u = (z - a[2]) / (b[2] - a[2])
                pts.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
        if len(pts) == 2:
            segs.append(pts)
    return segs


def point_in_slice(pt, segs):
    x, y = pt
    c = False
    for (x1, y1), (x2, y2) in segs:
        if ((y1 > y) != (y2 > y)) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1:
            c = not c
    return c


def dist_to_slice(pt, segs):
    p = np.asarray(pt, float)
    d = 1e9
    for a, b in segs:
        a = np.asarray(a); b = np.asarray(b)
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
        d = min(d, float(np.linalg.norm(p - (a + t * ab))))
    return d


# ---- shin V7: STL frame = local + (63.73, 32.83, 12.0); world = R@local + t ----
R = np.array([[0.7994, 0.6009], [-0.6009, 0.7994]])
T = np.array([34.1353, -85.7993])
SH_OFF = np.array([63.73, 32.83, 12.0])


def shin_to_world(tris):
    loc = tris - SH_OFF
    w = np.empty_like(tris)
    w[:, :, 0] = loc[:, :, 0] * R[0, 0] + loc[:, :, 1] * R[0, 1] + T[0]
    w[:, :, 1] = loc[:, :, 0] * R[1, 0] + loc[:, :, 1] * R[1, 1] + T[1]
    w[:, :, 2] = tris[:, :, 2] + 7.1   # STL z -12 = part local z; world = local + 19.1
    return w


shin = shin_to_world(load_stl(NEW + r'\小腿骨_V7.STL'))
print('shin world bbox X %.1f..%.1f Y %.1f..%.1f Z %.1f..%.1f'
      % (shin[:, :, 0].min(), shin[:, :, 0].max(), shin[:, :, 1].min(), shin[:, :, 1].max(),
         shin[:, :, 2].min(), shin[:, :, 2].max()))

for z in (10.0, 14.0, 18.0, 21.0, 25.0):
    segs = slice_segments(shin, z)
    print(' z=%.1f segs=%d' % (z, len(segs)))
    for tag, pt in (('Q_base', (-24.0, -72.0)), ('Q_rec', (-30.89, -74.18))):
        ins = point_in_slice(pt, segs)
        print('    %s inside=%-5s dist=%.2f' % (tag, ins, dist_to_slice(pt, segs)))
