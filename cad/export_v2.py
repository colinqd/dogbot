"""Export STL/DXF of the V2 coupler, compute payload envelope, draw before/after schematic."""
import sys, json, math, struct
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')

OUT = r'D:\MyProg\DOGBOT\cad\优化版'
C_NEW = np.array([-38.29, -5.18]); Q = np.array([-18.09, -68.15])
O1 = np.array([-14.29, -5.00]); H = np.array([-14.29, -25.40]); K = np.array([1.90, -83.17])
A = np.array([45.86, -116.22]); S = np.array([5.61, -68.64]); TOE = np.array([36.78, -183.61])
C0 = np.array([-47.21, -12.82])

def stadium(p1, p2, r, n=48):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]])
    a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

poly = stadium(C_NEW, Q, 8.0)
holes = [(C_NEW[0], C_NEW[1], 3.6), (Q[0], Q[1], 5.0)]
TH = 5.0; Z0, Z1 = 0.0, 5.0

def circle(cx, cy, r, n=48, rev=False):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    p = np.column_stack([cx + r * np.cos(t), cy + r * np.sin(t)])
    return p[::-1] if rev else p

# ---- watertight STL (bottom cap, top cap, outer wall, hole walls) ----
tris = []
def add_tri(a, b, c):
    tris.append((a, b, c))
def fan(loop, z, up=True):
    c = np.array([loop[:, 0].mean(), loop[:, 1].mean(), z])
    n = len(loop)
    for i in range(n):
        a = np.array([loop[i, 0], loop[i, 1], z])
        b = np.array([loop[(i + 1) % n, 0], loop[(i + 1) % n, 1], z])
        if up:
            add_tri(c, a, b)
        else:
            add_tri(c, b, a)
def wall(loop, za, zb, inward=False):
    n = len(loop)
    for i in range(n):
        a0 = np.array([loop[i, 0], loop[i, 1], za]); a1 = np.array([loop[i, 0], loop[i, 1], zb])
        b0 = np.array([loop[(i + 1) % n, 0], loop[(i + 1) % n, 1], za]); b1 = np.array([loop[(i + 1) % n, 0], loop[(i + 1) % n, 1], zb])
        if not inward:
            add_tri(a0, b0, b1); add_tri(a0, b1, a1)
        else:
            add_tri(a0, b1, b0); add_tri(a0, a1, b1)

# ensure outline CCW
def signed_area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * (np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
if signed_area(poly) < 0:
    poly = poly[::-1]
fan(poly, Z1, up=True)
fan(poly, Z0, up=False)
wall(poly, Z0, Z1, inward=False)
for (hx, hy, hr) in holes:
    c = circle(hx, hy, hr)
    if signed_area(c) > 0:
        c = c[::-1]
    fan(c, Z1, up=False)
    fan(c, Z0, up=True)
    wall(c, Z0, Z1, inward=True)

with for _skip in (0,):
  pass
if False:
  with open(OUT + r'\大腿肌_V2.STL', 'wb') as f:
    f.write(b'\0' * 80)
    f.write(struct.pack('<I', len(tris)))
    for a, b, c in tris:
        n = np.cross(b - a, c - a)
        n = n / (np.linalg.norm(n) + 1e-12)
        f.write(struct.pack('<3f', *n))
        for v in (a, b, c):
            f.write(struct.pack('<3f', *v))
        f.write(b'\0\0')
vol = np.einsum('ij,ij->i', np.array([t[0] for t in tris]), np.cross(np.array([t[1] for t in tris]), np.array([t[2] for t in tris]))).sum() / 6
print('STL tris=%d  volume=%.1f mm3' % (len(tris), abs(vol)))

# ---- DXF (outline + holes as polylines) ----
lines = ['0', 'SECTION', '2', 'ENTITIES']
def pl(pts, closed=True):
    lines.extend(['0', 'POLYLINE', '8', '0', '66', '1', '70', '1'])
    for p in pts:
        lines.extend(['0', 'VERTEX', '8', '0', '10', '%.4f' % p[0], '20', '%.4f' % p[1]])
    lines.extend(['0', 'SEQEND'])
pl(poly)
for (hx, hy, hr) in holes:
    pl(circle(hx, hy, hr, 64))
lines.extend(['0', 'ENDSEC', '0', 'EOF'])
open(OUT + r'\大腿肌_V2.dxf', 'w').write('\n'.join(lines))
print('wrote DXF')

# ---------- payload envelope ----------
def build(C, Qpt):
    r_c = float(np.linalg.norm(C - O1)); L = float(np.linalg.norm(C - Qpt)); r_q = float(np.linalg.norm(Qpt - K))
    def solve(psi):
        Cd = O1 + r_c * np.array([math.cos(psi), math.sin(psi)])
        d = np.linalg.norm(K - Cd)
        if d > L + r_q or d < abs(L - r_q):
            return None
        a = (L**2 - r_q**2 + d**2) / (2 * d)
        h = math.sqrt(max(0.0, L**2 - a**2))
        p = Cd + a * (K - Cd) / d
        off = np.array([-(K - Cd)[1], (K - Cd)[0]]) / d * h
        q1, q2 = p + off, p - off
        Qd = q1 if np.linalg.norm(q1 - Qpt) < np.linalg.norm(q2 - Qpt) else q2
        dth = math.atan2(*(Qd - K)[::-1]) - math.atan2(*(Qpt - K)[::-1])
        c, s = math.cos(dth), math.sin(dth)
        v = TOE - K
        return K + np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])
    return solve, math.atan2(C[1] - O1[1], C[0] - O1[0])

print('\n--- payload envelope (toe vertical load, servo1 21 kg.cm @6V) ---')
for tag, C, Qpt in (('OLD (cam, 33.8mm crank)', C0, Q), ('NEW (direct horn, 24mm)', C_NEW, Q)):
    solve, psi0 = build(C, Qpt)
    taus = []
    for t in np.arange(-30, 30.1, 2.0):
        h = 1e-5
        a = solve(psi0 + math.radians(t)); b = solve(psi0 + math.radians(t) + h)
        if a is None or b is None:
            continue
        dt = (b - a) / h
        taus.append(abs(dt[1] * 1.0))   # Nmm per N
    t = np.array(taus)
    servo = 2060.0  # Nmm, 21 kg.cm at 6 V
    print('  %-26s worst %.1f Nmm/N -> %.1f N/leg static (%.1f kg total)  best %.1f N'
          % (tag, t.max(), servo / t.max(), 4 * servo / t.max() / 9.81, servo / t.min()))


