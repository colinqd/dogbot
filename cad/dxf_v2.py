import math, numpy as np
C_NEW = np.array([-38.29, -5.18]); Q = np.array([-18.09, -68.15])
OUT = r'D:\MyProg\DOGBOT\cad\优化版\大腿肌_V2.dxf'

def stadium(p1, p2, r, n=64):
    p1 = np.array(p1, float); p2 = np.array(p2, float)
    d = p2 - p1; L = np.linalg.norm(d); u = d / L
    nrm = np.array([-u[1], u[0]]); a0 = math.atan2(nrm[1], nrm[0])
    pts = [p2 + r * np.array([math.cos(a0 - math.pi * i / n), math.sin(a0 - math.pi * i / n)]) for i in range(n + 1)]
    pts += [p1 + r * np.array([math.cos(a0 + math.pi - math.pi * i / n), math.sin(a0 + math.pi - math.pi * i / n)]) for i in range(n + 1)]
    return np.array(pts)

def circ(cx, cy, r, n=64):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(t), cy + r * np.sin(t)])

lines = ['0', 'SECTION', '2', 'ENTITIES']
def pl(pts):
    lines.extend(['0', 'POLYLINE', '8', '0', '66', '1', '70', '1'])
    for p in pts:
        lines.extend(['0', 'VERTEX', '8', '0', '10', '%.4f' % p[0], '20', '%.4f' % p[1]])
    lines.extend(['0', 'SEQEND'])

pl(stadium(C_NEW, Q, 8.0))
pl(circ(C_NEW[0], C_NEW[1], 3.6))
pl(circ(Q[0], Q[1], 5.0))
lines.extend(['0', 'ENDSEC', '0', 'EOF'])
open(OUT, 'w').write('\n'.join(lines))
print('wrote', OUT)
print('coupler length', np.linalg.norm(Q - C_NEW))
