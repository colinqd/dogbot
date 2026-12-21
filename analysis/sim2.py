"""Final leg simulation: kinematics, transmission, torque, workspace + figure."""
import numpy as np, math
from PIL import Image, ImageDraw

O1 = np.array([-14.29, -5.00]); O2 = np.array([-14.29, -25.40]); H = O2.copy()
K = np.array([1.90, -83.17]); C = np.array([-47.21, -12.82]); Q = np.array([-18.09, -68.15])
A = np.array([45.86, -116.22]); S = np.array([5.61, -68.64]); F = np.array([47.46, -104.33])
TOE = np.array([36.78, -183.61]); P2 = np.array([-7.82, -48.51])
L_t = np.linalg.norm(K - H); L_s = np.linalg.norm(A - K); L_cr = np.linalg.norm(C - O1)
L_cp = np.linalg.norm(Q - C); L_arm = np.linalg.norm(Q - K); L_h2 = np.linalg.norm(P2 - O2)
L_strut = np.linalg.norm(F - S); L_ft = np.linalg.norm(TOE - A)
BASE = np.linalg.norm(O1 - H)

def rot_about(p, a, o):
    c, s = math.cos(a), math.sin(a)
    d = p - o
    return o + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])

def solve(t1, t2, refQ):
    Cd = O1 + L_cr * np.array([math.cos(t1), math.sin(t1)])
    Kd = H + L_t * np.array([math.cos(t2), math.sin(t2)])
    d = np.linalg.norm(Kd - Cd)
    if d > L_cp + L_arm or d < abs(L_cp - L_arm):
        return None
    a = (L_cp**2 - L_arm**2 + d**2) / (2 * d)
    h = math.sqrt(max(0.0, L_cp**2 - a**2))
    p = Cd + a * (Kd - Cd) / d
    off = np.array([-(Kd - Cd)[1], (Kd - Cd)[0]]) / d * h
    q1, q2 = p + off, p - off
    Qd = q1 if np.linalg.norm(q1 - refQ) < np.linalg.norm(q2 - refQ) else q2
    dth = math.atan2(*(Qd - Kd)[::-1]) - math.atan2(*(Q - K)[::-1])
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return dict(C=Cd, K=Kd, Q=Qd, dth=dth, toe=rot_about(TOE, dth, Kd), A=rot_about(A, dth, Kd),
                F=rot_about(F, dth, Kd))

t1_0 = math.atan2(C[1] - O1[1], C[0] - O1[0]); t2_0 = math.atan2(K[1] - H[1], K[0] - H[0])
p0 = solve(t1_0, t2_0, Q)
print('links: thigh %.2f shin %.2f crank %.2f coupler %.2f knee-arm %.2f horn2 %.2f strut %.2f foot %.2f base %.2f'
      % (L_t, L_s, L_cr, L_cp, L_arm, L_h2, L_strut, L_ft, BASE))
print('design pose: servo1 %.1f deg, servo2 %.1f deg, toe %s' % (math.degrees(t1_0), math.degrees(t2_0), np.round(p0['toe'], 1)))

def dth_ds1(t2):
    """shin rotation rate vs servo1 angle, tracking branch."""
    n = 721; out = []
    q = Q.copy()
    for t1 in np.linspace(t1_0 - math.radians(90), t1_0 + math.radians(90), n):
        r = solve(t1, t2, q)
        if r is None:
            out.append((t1, None, None)); continue
        q = r['Q']
        out.append((t1, math.degrees(r['dth']), r['toe']))
    return out

print('\n--- servo1 sweep (thigh fixed at design pose) ---')
curve = dth_ds1(t2_0)
prev = None
for t1, dth, toe in curve[::30]:
    if dth is None:
        print('  %.0f  UNREACHABLE' % math.degrees(t1)); continue
    print('  s1=%7.1f  shin_rel=%7.1f  toe=(%7.1f,%7.1f)' % (math.degrees(t1), dth, toe[0], toe[1]))

# ratio
def ratio(t1, t2):
    h = 1e-5
    a = solve(t1, t2, Q); b = solve(t1 + h, t2, Q)
    if a is None or b is None:
        return None
    return (b['dth'] - a['dth']) / h

print('\n--- transmission dTheta_shin/dTheta_servo1 ---')
for dd in (-40, -20, 0, 20, 40):
    r = ratio(t1_0 + math.radians(dd), t2_0)
    print('  d1=%+4d  ratio=%.2f' % (dd, r) if r else '  d1=%+4d  unreachable' % dd)

# ---------------- torque map ----------------
print('\n--- toe payload torque (Nmm) ---')
for t2d in (-20, 0, 20):
    for dd in (-30, 0, 30):
        t1 = t1_0 + math.radians(dd); t2 = t2_0 + math.radians(t2d)
        h = 1e-4
        a = solve(t1, t2, Q); b = solve(t1 + h, t2, Q); c = solve(t1, t2 + h, Q)
        if not (a and b and c):
            continue
        J = np.column_stack([(b['toe'] - a['toe']) / h, (c['toe'] - a['toe']) / h])
        tau = J.T @ np.array([0, 5.0])
        print('  thigh%+3d s1%+3d  tau1=%6.0f (%.1f kgcm)  tau2=%6.0f (%.1f kgcm)  reach=%.0f'
              % (t2d, dd, tau[0], abs(tau[0]) / 98.07, tau[1], abs(tau[1]) / 98.07, np.linalg.norm(a['toe'] - H)))

# ---------------- figure ----------------
W, Hh = 1800, 700
img = Image.new('RGB', (W, Hh), (16, 16, 22)); dr = ImageDraw.Draw(img)
def mapf(x, y):
    return (80 + (x + 70) * 6.0, 90 + (0 - y) * 3.3)
for t2d in (-30, -15, 0, 15, 30):
    t2 = t2_0 + math.radians(t2d)
    q = Q.copy()
    for t1 in np.linspace(t1_0 - math.radians(75), t1_0 + math.radians(75), 151):
        r = solve(t1, t2, q)
        if r is None:
            continue
        q = r['Q']
        px, py = mapf(*r['toe'])
        dr.ellipse([px - 1.5, py - 1.5, px + 1.5, py + 1.5], fill=(120, 200, 255))
r = p0
segs = [(O1, r['C']), (r['C'], r['Q']), (r['Q'], r['K']), (r['K'], r['A']), (r['A'], r['toe']),
        (O2, r['K']), (O1, O2), (S, F)]
for a_, b_ in segs:
    dr.line([mapf(*a_), mapf(*b_)], fill=(255, 220, 120), width=2)
for k in ['K', 'Q', 'C', 'A', 'toe']:
    px, py = mapf(*r[k])
    dr.ellipse([px - 4, py - 4, px + 4, py + 4], outline=(255, 255, 255))
dr.text((10, 10), 'leg poses / toe workspace (yellow = design pose)', fill=(255, 255, 255))
img.save(r'D:\MyProg\DOGBOT\analysis\leg_sim.png')
print('\nsaved leg_sim.png')
