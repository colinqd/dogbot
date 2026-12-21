"""V11 full verification: structure/joints, trajectory, dense pose collision sweep."""
import json, math, sys
import numpy as np
import pythoncom, win32com.client as win32

sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
import leg_model_v9 as LM, opt_final_v9 as F

P = json.load(open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_cfixed.json', encoding='utf-8'))['params']
leg = LM.Leg(*[P[k] for k in F.NAMES])
H = np.array(LM.H); O1 = np.array(LM.O1)
K_O = np.array([1.90, -83.17]); A_O = np.array([45.86, -116.22])
C_D = np.array([-47.21, -12.82]); Q_D = np.array([-17.39, -75.59])
S_D = np.array([7.99, -68.37]); F_D = np.array([48.82, -105.23])

from model import load_step, axis_placement
_s, _rep_pd, _pd_rep, _pair_rel, _children, _nauo, _name, _geom_rep = load_step()
_inst = []
def _walk(pd, T, depth):
    _inst.append((pd, T.copy(), depth, _name(pd)))
    for k in _children.get(pd, []):
        rep = _pd_rep.get(pd); krep = _pd_rep.get(k)
        key = (rep, krep) if _pair_rel.get((rep, krep)) else (krep, rep)
        for t in _pair_rel.get(key, []):
            ap = _s.refs(t)
            _walk(k, T @ (axis_placement(_s, ap[0]) @ np.linalg.inv(axis_placement(_s, ap[1]))), depth + 1)
_root = [pd for pd in _pd_rep if not any(pd == c for p, c in _nauo)][0]
_walk(_root, np.eye(4), 0)
arm_Ts = [T for pd, T, depth, nm in _inst if nm == '25舵机臂' and depth > 0]
DTH = 5.68
st0 = leg.solve(0.0, 0.0); SH0 = st0['shin']; th0 = leg.th0
# design-pose foot tip (world)
TOE_D = st0['TOE']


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


# ---------------- 1. trajectory / workspace (kinematic model) ----------------
out = []
def P_(s):
    print(s, flush=True); out.append(s)

P_('=== 1. MOTION TRAJECTORY / WORKSPACE ===')
# reachable region & stride at several heights
hs = [h for h in range(-40, 41, 10)]
P_('h(mm)  psi-range   stride(mm)  beta(deg)  mu_min(deg)')
for h in hs:
    xs = []; betas = []; mus = []
    for psi in range(-10, 61, 1):
        st = leg.solve(float(h), float(psi))
        if st is None:
            continue
        if st['mu'] < 38 or not (12 <= st['beta'] <= 115):
            continue
        xs.append(st['TOE'][0]); betas.append(st['beta']); mus.append(st['mu'])
    if xs:
        P_('%+4d   %3d..%3d   %7.1f   %5.1f..%5.1f  %5.1f' % (h, -10, 60, max(xs) - min(xs), min(betas), max(betas), min(mus)))
# circular foot path sample (walking)
P_('--- foot-tip path samples (psi sweep at h=0) ---')
pts = []
for psi in range(-10, 61, 10):
    st = leg.solve(0.0, float(psi))
    if st:
        pts.append((psi, st['TOE'][0], st['TOE'][1], st['beta'], st['mu']))
        P_('psi=%+4d  TOE=(%6.1f,%7.1f)  beta=%5.1f  mu=%5.1f' % (psi, st['TOE'][0], st['TOE'][1], st['beta'], st['mu']))
# vertical foot travel at fixed x (h=0)
P_('--- vertical travel at h=0: z range = %.1f mm' % (max(p[2] for p in pts) - min(p[2] for p in pts)))

# ---------------- 2. structure / joints ----------------
P_('')
P_('=== 2. STRUCTURE / CONNECTIONS ===')
P_('bearings: K,A,Q on shin; S,H on thigh; F on foot (684ZZ OD9/ID4/W4), bores D9')
P_('double-shear: thigh main 23.6-30.6 + cheek 4.1-7.1 sandwich shin 7.1-19.1 at K; foot same at A')
P_('layer stack: cheek 4.1-7.1 | shin 7.1-23.6 | cam 11.6-23.6 | thigh/foot 23.6-30.6 | coupler 24.1-28.1 | calf 31.1-35.1 | top cheek 35.6-38.6')
# joint coincidence error at design pose from transforms
J = {}
def joint_err(name, p):
    J[name] = p
for nm, p in [('K', st0['K']), ('A', st0['A']), ('Q', st0['Q']), ('S', S_D), ('F', F_D), ('H', H)]:
    J[nm] = np.asarray(p, float)
# part-side positions (via transforms)
shin_T = rigid(K_O, SH0 - (-36.94), st0['K'])
thigh_T = rigid(H, DTH)
foot_T = rigid(A_O, DTH, st0['A'])
checks = [
    ('K shin vs thigh', shin_T[:2, :2] @ np.array([1.90, -83.20]) + shin_T[:2, 3], thigh_T[:2, :2] @ np.array([1.90, -83.20]) + thigh_T[:2, 3]),
    ('A shin vs foot', shin_T[:2, :2] @ np.array([45.90, -116.20]) + shin_T[:2, 3], foot_T[:2, :2] @ np.array([45.90, -116.20]) + foot_T[:2, 3]),
    ('S thigh vs coupler', thigh_T[:2, :2] @ np.array([3.63, -70.37]) + thigh_T[:2, 3], S_D),
    ('F foot vs calf', foot_T[:2, :2] @ np.array([47.59, -103.41]) + foot_T[:2, 3], F_D),
]
for nm, a, b in checks:
    P_('  %-20s err=%.4f mm' % (nm, float(np.linalg.norm(a - b))))
P_('  bearing clearance: bore D9.0 vs bearing D9.0 (press); pin D4.0 vs bearing ID4.0 / cheek hole D4.8')

# ---------------- 3. dense pose collision sweep (SolidWorks) ----------------
P_('')
P_('=== 3. DENSE POSE COLLISION SWEEP ===')
from model import load_step
from steplib import axis_placement
_s, _rep_pd, _pd_rep, _pair_rel, _children, _nauo, _name, _geom_rep = load_step()
_inst = []
def _walk(pd, T, depth):
    _inst.append((pd, T.copy(), depth, _name(pd)))
    for k in _children.get(pd, []):
        rep = _pd_rep.get(pd); krep = _pd_rep.get(k)
        key = (rep, krep) if _pair_rel.get((rep, krep)) else (krep, rep)
        for t in _pair_rel.get(key, []):
            ap = _s.refs(t)
            _walk(k, T @ (axis_placement(_s, ap[0]) @ np.linalg.inv(axis_placement(_s, ap[1]))), depth + 1)
_root = [pd for pd in _pd_rep if not any(pd == c for p, c in _nauo)][0]
_walk(_root, np.eye(4), 0)
MATS = {}
for pd, T, depth, nm in _inst:
    if depth and nm not in MATS:
        MATS[nm] = T
TD = {'thigh': rigid(H, DTH), 'foot': rigid(A_O, DTH, st0['A']), 'shin': rigid(K_O, SH0 - (-36.94), st0['K']), 'cam': MATS['凸轮']}

pythoncom.CoInitialize()
try:
    sw = win32.GetActiveObject('SldWorks.Application')
except Exception:
    sw = win32.Dispatch('SldWorks.Application')
sw.Visible = True
sw.CloseAllDocuments(True)
sp = sw.GetOpenDocSpec(r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V15.SLDASM'); sp.Silent = True
sw.OpenDoc7(sp)
asm = sw.ActiveDoc
mathutil = sw._oleobj_.InvokeTypes(132, 0, 1, (9, 0), ())


def setxf(c, T):
    R = T[:3, :3].T
    data = [R[0, 0], R[0, 1], R[0, 2], R[1, 0], R[1, 1], R[1, 2], R[2, 0], R[2, 1], R[2, 2],
            T[0, 3] / 1000, T[1, 3] / 1000, T[2, 3] / 1000, 1, 0, 0, 0]
    v = win32.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data)
    c.Transform2 = mathutil.InvokeTypes(1, 0, 1, (9, 0), ((12, 1),), v)


comps = {}
for c in asm.GetComponents(False):
    n = c.Name2
    if any(k in n for k in ('V15', '轴承', '凸轮', '舵机臂')) and '销轴' not in n:
        comps[n] = c
PJ = {'H': H, 'K': st0['K'], 'A': st0['A'], 'Q': Q_D, 'C': C_D, 'S': S_D, 'F': F_D}
PINJ = {}
for n, c in comps.items():
    if '销轴' in n:
        arr = list(c.Transform2.ArrayData)
        cen = np.array(arr[9:11], float) * 1000.0
        PINJ[n] = min(PJ, key=lambda k: float(np.linalg.norm(PJ[k] - cen)))
print('pin joints', PINJ, flush=True)
I4 = np.eye(4)


def tr(x, y, z=0.0):
    T = np.eye(4); T[0, 3] = x; T[1, 3] = y; T[2, 3] = z
    return T


ZD = {'H': 9.6, 'K': 16.1, 'A': 16.1, 'Q': 23.1, 'C': 10.1, 'S': 12.1, 'F': 12.1}
BD = {'轴承-1': (st0['K'], 24.6), '轴承-2': (st0['A'], 24.6), '轴承-3': (Q_D, 24.6), '轴承-4': (S_D, 17.6),
      '轴承-5': (F_D, 17.6), '轴承-6': (H, 17.6)}
SD = {'隔套_H1': (H, 0), '隔套_H2': (H, 0), '隔套_Q': (Q_D, 0), '隔套_C': (C_D, 0),
      '隔套_S': (S_D, 0), '隔套_F': (F_D, 0)}
Td = {}
for n in comps:
    if n.startswith('大腿骨'):
        Td[n] = TD['thigh']
    elif n.startswith('脚'):
        Td[n] = TD['foot']
    elif n.startswith('小腿骨'):
        Td[n] = TD['shin']
    elif n.startswith('凸轮'):
        Td[n] = MATS['凸轮']
    elif n.startswith('大腿肌'):
        Td[n] = I4
    elif n.startswith('小腿肌'):
        Td[n] = I4
    elif n.startswith('25舵机臂-1'):
        Td[n] = arm_Ts[0]
    elif n.startswith('25舵机臂-2'):
        Td[n] = arm_Ts[1]
    elif '轴承' in n:
        for k in BD:
            if n.startswith(k):
                pt, z = BD[k]; Td[n] = tr(pt[0], pt[1], z); break
    elif '隔套' in n:
        for k in SD:
            if n.startswith(k):
                pt, z = SD[k]; Td[n] = tr(pt[0], pt[1], z); break
    elif '销轴' in n:
        jj = PINJ.get(n)
        pt = PJ[jj]; Td[n] = tr(pt[0], pt[1], ZD[jj])


def apply(h, psi):
    st = leg.solve(float(h), float(psi))
    if st is None:
        return None
    K = st['K']; A = st['A']; C = st['C']; Q = st['Q']
    S = H + R2(h) @ (S_D - H)
    Fp = A + R2(h) @ (F_D - A)
    Tc = map2(C_D, Q_D, C, Q); Tk = map2(S_D, F_D, S, Fp)
    dsh = st['shin'] - SH0
    for n, c in comps.items():
        if n not in Td:
            continue
        base = Td[n]
        if n.startswith('25舵机臂-1'):
            T = rigid(O1, psi) @ base
        elif n.startswith('25舵机臂-2'):
            T = rigid(H, h) @ base
        elif n.startswith('大腿骨') or n.startswith('隔套_H') or n.startswith('隔套_S') or n in ('轴承-4', '轴承-6'):
            T = rigid(H, h) @ base
        elif n.startswith('脚') or n.startswith('隔套_F') or n == '轴承-5':
            T = rigid(A, h) @ base
        elif n.startswith('小腿骨') or n.startswith('隔套_Q') or n in ('轴承-1', '轴承-2', '轴承-3'):
            T = rigid(K, dsh) @ base
        elif n.startswith('凸轮') or n.startswith('隔套_C'):
            T = rigid(O1, psi) @ base
        elif n.startswith('大腿肌'):
            T = Tc @ base
        elif n.startswith('小腿肌'):
            T = Tk @ base
        elif '销轴' in n:
            jj = PINJ.get(n)
            D = rigid(H, h) if jj in ('H', 'K', 'S') else rigid(A, h) if jj == 'A' else rigid(K, dsh) if jj == 'Q' else rigid(O1, psi)
            T = D @ base
        else:
            continue
        setxf(c, T)
    return st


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
        if any(k in n1 + n2 for k in ('轴承', '销轴')):
            continue
        EXT = ('25舵机臂', '舵机 25Kg', '髋关节双舵机座')
        e1 = any(k in n1 for k in EXT); e2 = any(k in n2 for k in EXT)
        if not (e1 and e2):
            rows.append((round(x.Volume * 1e9, 1), n1, n2))
    rows.sort(reverse=True)
    return rows


bad = []; tot = 0; worst = 0
for h in range(-40, 41, 10):
    for psi in range(-10, 61, 10):
        if apply(h, psi) is None:
            continue
        asm.EditRebuild3; tot += 1
        rr = check()
        if rr:
            bad.append((h, psi, rr[:3])); worst = max(worst, rr[0][0])
P_('poses checked: %d, poses with leg interference: %d, max interference volume: %.1f mm3' % (tot, len(bad), worst))
for h, psi, rr in bad[:12]:
    P_('  h=%+3d psi=%+3d : %s' % (h, psi, ' '.join('%.1f[%s<>%s]' % x for x in rr)))
apply(0, 0); asm.EditRebuild3
asm.SaveAs3(r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V15.SLDASM', 0, 2)
open(r'D:\MyProg\DOGBOT\analysis\v15_verification.txt', 'w', encoding='utf-8').write('\n'.join(out) + '\n')
print('DONE')
