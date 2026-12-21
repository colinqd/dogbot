"""Build a proper dumbbell outline and verify its area before touching SolidWorks."""
import math
import numpy as np

C = np.array([-47.21, -12.82]); Q = np.array([-24.00, -72.00])
R = 8.5; w = 4.5

d = Q - C; L = np.linalg.norm(d)
u = d / L
n = np.array([-u[1], u[0]])
s = math.sqrt(R * R - w * w)
phi = math.asin(w / R)

def pt(c, su, sw, ang):
    return c + R * np.array([math.cos(ang), math.sin(ang)])

th = math.atan2(u[1], u[0])
pts = []
# c1 arc: far end (-u direction = th+180), from (th+180-phi) going CCW? build with explicit angles
a_start = th + math.pi - phi     # -w side? compute
# point at angle th+pi-phi: components along u: R*cos(pi-phi) = -R cos phi = -s ; along n: R*sin(pi-phi)= R sin phi = +w
# => that is c1 - u*s + n*w  (the +w side, far from c2)
# point at angle th+pi+phi: along u = -s, along n = -w  => c1 - u*s - n*w
# arc on c1 must pass through th+pi (the far end, -u)
# from th+pi-phi to th+pi+phi  (CCW, sweep 2phi) passes through th+pi  -> that is the FAR end. good.
for i in range(41):
    a = (th + math.pi - phi) + (2 * phi) * i / 40
    pts.append(C + R * np.array([math.cos(a), math.sin(a)]))
# now at c1 - u*s - n*w ; straight line to c2 - u*s - n*w
# point on c2 at angle th-phi: u comp = R cos phi = s? no: cos(-phi)=cos phi => +s ; n comp = -w
# we want c2 - u*s - n*w => angle th+pi+... let's compute directly
p_end = Q + (-u * s) + (-n * w)
pts.append(p_end)
# arc on c2 through the far end (+u = th) from th+pi+phi to th+pi-phi going CW (through th)
for i in range(41):
    a = (th + math.pi + phi) - (2 * (math.pi - phi)) * i / 40
    pts.append(Q + R * np.array([math.cos(a), math.sin(a)]))
# arrives at Q - u*s + n*w ; straight back to C - u*s + n*w
p_back = C + (-u * s) + (n * w)
pts.append(p_back)
poly = np.array(pts)
x, y = poly[:, 0], poly[:, 1]
A = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
print('area %.1f  volume@5.5 %.0f' % (A, A * 5.5))
print('bbox', np.round(poly.min(0), 2), np.round(poly.max(0), 2))
# check self intersection
def seg_int(p1, p2, p3, p4):
    d1 = p2 - p1; d2 = p4 - p3
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-14: return False
    t = ((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / den
    uu = ((p3[0] - p1[0]) * d1[1] - (p3[1] - p1[1]) * d1[0]) / den
    return 0 < t < 1 and 0 < uu < 1
n_ = len(poly); bad = 0
for i in range(n_):
    for j in range(i + 2, n_):
        if i == 0 and j == n_ - 1: continue
        if seg_int(poly[i], poly[(i + 1) % n_], poly[j], poly[(j + 1) % n_]): bad += 1
print('self intersections', bad)
np.save(r'D:\MyProg\DOGBOT\cad\coupler_poly.npy', poly)
