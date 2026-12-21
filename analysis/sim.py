"""Kinematic + static simulation of the dual-servo hip leg (2-DOF planar 5-bar)."""
import numpy as np
import math, json
from PIL import Image, ImageDraw

# ---------------- geometry (mm, from assembly) ----------------
O1 = np.array([-14.29, -5.00])    # servo1 (knee drive) shaft
O2 = np.array([-14.29, -25.40])   # servo2 (hip) shaft
H = O2.copy()                      # hip joint
K = np.array([1.90, -83.17])       # knee (thigh <-> shin)
C = np.array([-47.21, -12.82])     # crank pin (凸轮 -> 大腿肌)
Q = np.array([-18.09, -68.15])     # shin drive pin (大腿肌 -> 小腿骨)
A = np.array([45.86, -116.22])     # ankle (shin <-> foot)
S = np.array([5.61, -68.64])       # strut pin on thigh (小腿肌)
F = np.array([47.46, -104.33])     # strut pin on ankle (小腿肌)
TOE = np.array([36.78, -183.61])   # toe

L_thigh = np.linalg.norm(K - H)
L_shin = np.linalg.norm(A - K)
L_crank = np.linalg.norm(C - O1)
L_coupler = np.linalg.norm(Q - C)
L_crank2 = np.linalg.norm(Q - K)
L_horn2 = np.linalg.norm(F - S)
L_foot = np.linalg.norm(TOE - A)
L_strut = np.linalg.norm(F - S)
base = np.linalg.norm(O1 - H)
print(f'thigh {L_thigh:.2f}  shin {L_shin:.2f}  crank(servo1) {L_crank:.2f}  coupler {L_coupler:.2f}  '
      f'shin-arm {L_crank2:.2f}  horn2(servo2) {np.linalg.norm(np.array([-7.82,-48.51])-O2):.2f}  foot {L_foot:.2f}  strut {L_strut:.2f}  base {base:.2f}')

def rot(p, a, o=np.zeros(2)):
    c, s = math.cos(a), math.sin(a)
    return o + np.array([c * (p[0] - o[0]) - s * (p[1] - o[1]), s * (p[0] - o[0]) + c * (p[1] - o[1])])

def circle_intersect(c1, r1, c2, r2, pick):
    d = np.linalg.norm(c2 - c1)
    if d > r1 + r2 or d < abs(r1 - r2):
        return None
    a = (r1**2 - r2**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, r1**2 - a**2))
    p = c1 + a * (c2 - c1) / d
    off = np.array([-(c2 - c1)[1], (c2 - c1)[0]]) / d * h
    p1, p2 = p + off, p - off
    return p1 if np.linalg.norm(p1 - pick) < np.linalg.norm(p2 - pick) else p2

def fk(t1, t2, ref=None):
    """t1 = absolute crank angle (servo1), t2 = absolute thigh angle (servo2)."""
    Cd = O1 + L_crank * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_thigh * np.array([math.cos(t2), math.sin(t2)])
    Qd = circle_intersect(Cd, L_coupler, Kd, L_crank2, Q)
    if Qd is None:
        return None
    # shin: rigid body with K, Q, A
    a_kq = math.atan2(Q[1] - K[1], Q[0] - K[0])
    a_kq_d = math.atan2(Qd[1] - Kd[1], Qd[0] - Kd[0])
    dth = a_kq_d - a_kq
    Ad = rot(A - K, dth) + Kd
    # foot: rigid with shin (bolted at ankle), toe
    Toed = rot(TOE - K, dth) + Kd
    return dict(C=Cd, K=Kd, Q=Qd, A=Ad, toe=Toed, dth=dth, H=H.copy())

th0_1 = math.atan2(C[1] - O1[1], C[0] - O1[0])
th0_2 = math.atan2(K[1] - H[1], K[0] - H[0])
print(f'pose: servo1={math.degrees(th0_1):.1f}deg  thigh={math.degrees(th0_2):.1f}deg')
cur = fk(th0_1, th0_2)
print('check Q', np.round(cur['Q'], 2), 'A', np.round(cur['A'], 2), 'toe', np.round(cur['toe'], 2))

# ---------------- Jacobian / transmission ratio ----------------
def jac(t1, t2, h=1e-4):
    p0 = fk(t1, t2)
    p1 = fk(t1 + h, t2)
    p2 = fk(t1, t2 + h)
    J = np.zeros((2, 2))
    J[:, 0] = (p1['toe'] - p0['toe']) / h
    J[:, 1] = (p2['toe'] - p0['toe']) / h
    return J

print('\n-- transmission (toe Jacobian) at current pose --')
J = jac(th0_1, th0_2)
print('J =', np.round(J, 2))
print('singular values', np.round(np.linalg.svd(J)[1], 2))

# knee 4-bar transmission angle
def trans_angle(t1, t2):
    p = fk(t1, t2)
    v1 = p['C'] - p['Q']
    v2 = p['K'] - p['Q']
    ang = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    return ang

print('\n-- knee 4-bar transmission angle vs servo1 --')
for d in range(-60, 61, 20):
    p = fk(th0_1 + math.radians(d), th0_2)
    if p:
        print(f'  d1={d:+4d}  trans={trans_angle(th0_1+math.radians(d), th0_2):5.1f}  knee_angle={math.degrees(p["dth"]):6.1f}  toe={np.round(p["toe"],1)}')

# ---------------- workspace scan ----------------
print('\n-- workspace (leg length hip->toe) --')
rows = []
for d2 in range(-40, 41, 10):
    for d1 in range(-70, 61, 10):
        p = fk(th0_1 + math.radians(d1), th0_2 + math.radians(d2))
        if p is None:
            continue
        rows.append((d1, d2, np.linalg.norm(p['toe'] - H), p['toe'], math.degrees(p['dth'])))
if rows:
    Ls = [r[2] for r in rows]
    print(f'  reachable samples {len(rows)}  leg length {min(Ls):.1f} .. {max(Ls):.1f} mm')

# ---------------- static torque ----------------
# mass table (g) from volumes (PLA 1.24 g/cm3) + hardware
vol = {'髋座': 24.24, '大腿骨': 4.66, '小腿骨': 8.79, '脚': 6.22, '大腿肌': 4.10, '小腿肌': 2.14,
       '凸轮': 4.21, '25臂': 0.9}
rho = 1.24
m = {k: v * rho for k, v in vol.items()}
print('\n-- masses (PLA, g) --')
for k, v in m.items():
    print(f'  {k:<8}{v:6.1f}')
servo = 60.0
print('  servo x2', 2 * servo, ' total printed', round(sum(m.values()), 1))

# simplified: toe force -> joint torques via J^T
print('\n-- required servo torque for 5 N vertical toe force --')
tau = J.T @ np.array([0, 5.0])
print('  tau_servo1 = %.1f Nmm = %.2f kg.cm' % (tau[0], abs(tau[0]) / 98.07))
print('  tau_servo2 = %.1f Nmm = %.2f kg.cm' % (tau[1], abs(tau[1]) / 98.07))
