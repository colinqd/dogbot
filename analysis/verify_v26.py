"""V26 verification: kinematics + full-pose interference sweep in SolidWorks."""
import math, os
import numpy as np
import pythoncom, win32com.client as win32

H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
P = dict(Lt=60.0, Ls=55.0, Ltoe=68.0, th0=-70.11, beta0=34.0, alpha_KS=156.665, rKS=12.924,
         rq=33.64, alpha_Q=208.33, rc=22.02, psi_C=182.09)


def u(d):
    a = math.radians(d); return np.array([math.cos(a), math.sin(a)])


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def circle_int(c1, r1, c2, r2):
    dv = c2 - c1; d = float(np.linalg.norm(dv))
    if d < 1e-9 or d > r1 + r2 + 1e-9 or d < abs(r1 - r2) - 1e-9:
        return None
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h2 = r1 * r1 - a * a
    if h2 < -1e-6:
        return None
    h = math.sqrt(max(0.0, h2))
    p = c1 + a * dv / d
    n = np.array([-dv[1], dv[0]]) / d
    return p + h * n, p - h * n


K0_ = H + P['Lt'] * u(P['th0'])
Q0_ = K0_ + P['rq'] * u(P['th0'] + P['beta0'] + P['alpha_Q'])
C0_ = O1 + P['rc'] * u(P['psi_C'])
LCQ = float(np.linalg.norm(C0_ - Q0_))
SIGN = float(np.sign(np.cross(C0_ - K0_, Q0_ - K0_)))


def solve(h, psi):
    th = P['th0'] + h
    K = H + P['Lt'] * u(th)
    C = O1 + P['rc'] * u(P['psi_C'] + psi)
    sols = circle_int(K, P['rq'], C, LCQ)
    if sols is None:
        return None
    Q = None
    for cand in sols:
        if abs(np.sign(np.cross(C - K, cand - K)) - SIGN) < 0.5:
            Q = cand; break
    if Q is None:
        return None
    shin = math.degrees(math.atan2(Q[1] - K[1], Q[0] - K[0])) - P['alpha_Q']
    beta = wrap(shin - th)
    v1 = C - Q; v2 = K - Q
    mu = math.degrees(math.acos(np.clip(np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
    mu = min(mu, 180.0 - mu)
    A = K + P['Ls'] * u(shin)
    S = K + P['rKS'] * u(th + P['alpha_KS'])
    F = A + P['rKS'] * u(th + P['alpha_KS'])
    TOE = A + P['Ltoe'] * u(th + P['alpha_KS'] - 180.0)
    return dict(K=K, C=C, Q=Q, A=A, S=S, F=F, TOE=TOE, th=th, shin=shin, beta=beta, mu=mu)


st0 = solve(0.0, 0.0)
K0, A0, Q0, C0, S0, F0 = st0['K'], st0['A'], st0['Q'], st0['C'], st0['S'], st0['F']
SH0 = st0['shin']

out = []
def P_(s):
    print(s, flush=True); out.append(s)


P_('=== V26 KINEMATICS ===')
bmin = 1e9; bmax = -1e9; mumin = 1e9; none_ct = 0; wb = None; wm = None
for h in range(-40, 41, 2):
    for psi in range(-10, 61, 2):
        s = solve(h, psi)
        if s is None:
            none_ct += 1; continue
        if s['beta'] < bmin: bmin = s['beta']; wb = (h, psi)
        if s['beta'] > bmax: bmax = s['beta']
        if s['mu'] < mumin: mumin = s['mu']; wm = (h, psi)
P_('fine grid h[-40,40] psi[-10,60] step2: unsolved=%d beta=[%.1f, %.1f] (min at %s) mu_min=%.1f (at %s)' % (none_ct, bmin, bmax, wb, mumin, wm))
P_('design pose: K=%s A=%s Q=%s C=%s S=%s F=%s TOE=%s' % tuple(np.round(x, 2).tolist() for x in (K0, A0, Q0, C0, S0, F0, st0['TOE'])))
P_('design beta=%.1f mu=%.1f Lcq=%.2f' % (st0['beta'], st0['mu'], LCQ))


def R2(d):
    a = math.radians(d); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def rigid(p, d, dst=None):
    p = np.asarray(p, float); q = p if dst is None else np.asarray(dst, float)
    T = np.eye(4); T[:2, :2] = R2(d); T[:2, 3] = q - R2(d) @ p
    return T


def map2(p1, q1, p2, q2):
    a1 = math.atan2((q1 - p1)[1], (q1 - p1)[0]); a2 = math.atan2((q2 - p2)[1], (q2 - p2)[0])
    d = math.degrees(a2 - a1)
    T = np.eye(4); T[:2, :2] = R2(d); T[:2, 3] = p2 - R2(d) @ p1
    return T


# ---------- SolidWorks ----------
pythoncom.CoInitialize()
try:
    sw = win32.GetActiveObject('SldWorks.Application')
except Exception:
    sw = win32.Dispatch('SldWorks.Application')
sw.Visible = True
sw.CloseAllDocuments(True)
ASM = r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V26.SLDASM'
sp = sw.GetOpenDocSpec(ASM); sp.Silent = True
sw.OpenDoc7(sp)
asm = sw.ActiveDoc
mathutil = sw._oleobj_.InvokeTypes(132, 0, 1, (9, 0), ())


def setxf(c, T):
    R = T[:3, :3].T
    data = [R[0, 0], R[0, 1], R[0, 2], R[1, 0], R[1, 1], R[1, 2], R[2, 0], R[2, 1], R[2, 2],
            T[0, 3] / 1000, T[1, 3] / 1000, T[2, 3] / 1000, 1, 0, 0, 0]
    v = win32.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data)
    c.Transform2 = mathutil.InvokeTypes(1, 0, 1, (9, 0), ((12, 1),), v)


def getxf(c):
    a = [float(x) for x in c.Transform2.ArrayData]
    T = np.eye(4); T[:3, :3] = np.array(a[:9]).reshape(3, 3).T; T[:3, 3] = np.array(a[9:12]) * 1000.0
    return T


comps = {}
TB = {}
for c in asm.GetComponents(False):
    n = c.Name2
    if '/' in n:
        continue
    comps[n] = c
    TB[n] = getxf(c)
P_('components: ' + ', '.join(sorted(comps)))


def apply(h, psi):
    s = solve(float(h), float(psi))
    if s is None:
        return None
    dsh = s['shin'] - SH0
    for n, c in comps.items():
        base = TB[n]
        if n.startswith('大腿骨'):
            M = rigid(H, h)
        elif n.startswith('脚'):
            M = rigid(A0, h, s['A'])
        elif n.startswith('小腿骨'):
            M = rigid(K0, dsh, s['K'])
        elif n.startswith('凸轮') or n.startswith('25舵机臂'):
            M = rigid(O1, psi)
        elif n.startswith('大腿肌'):
            M = map2(C0, Q0, s['C'], s['Q'])
        elif n.startswith('小腿肌'):
            M = map2(S0, F0, s['S'], s['F'])
        else:
            continue
        setxf(c, M @ base)
    return s


def check():
    idm = asm.InterferenceDetectionManager
    idm.TreatCoincidenceAsInterference = False
    idm.IncludeMultibodyPartInterferences = True
    idm.TreatSubAssembliesAsComponents = False
    rows = []
    for x in idm.GetInterferences:
        try:
            c1, c2 = x.Components; n1 = c1.Name2; n2 = c2.Name2
        except Exception:
            continue
        v = float(x.Volume) * 1e9
        if v < 0.05:
            continue
        rows.append((round(v, 1), n1, n2))
    rows.sort(reverse=True)
    return rows


P_('')
P_('=== V26 POSE SWEEP (SolidWorks interference) ===')
bad = []; tot = 0; worst = 0.0
EXT = ('25舵机臂', '舵机 25Kg', '髋座')
for h in range(-40, 41, 10):
    for psi in range(-10, 61, 10):
        if apply(h, psi) is None:
            continue
        asm.EditRebuild3
        tot += 1
        rr = []
        for v, n1, n2 in check():
            e1 = any(k in n1 for k in EXT); e2 = any(k in n2 for k in EXT)
            if e1 and e2:
                continue
            rr.append((v, n1, n2))
        if rr:
            bad.append((h, psi, rr[:4])); worst = max(worst, rr[0][0])
P_('poses checked: %d, poses with leg interference: %d, max interference volume: %.1f mm3' % (tot, len(bad), worst))
for h, psi, rr in bad[:20]:
    P_('  h=%+3d psi=%+3d : %s' % (h, psi, ' '.join('%.1f[%s<>%s]' % x for x in rr)))
apply(0, 0); asm.EditRebuild3
open(r'D:\MyProg\DOGBOT\analysis\v26_verification.txt', 'w', encoding='utf-8').write('\n'.join(out) + '\n')
print('DONE')
