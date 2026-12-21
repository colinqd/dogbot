"""V10: verify leg interference at design pose and over a pose sweep (SolidWorks COM)."""
import json, math, os, sys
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
DTH = 5.68
st0 = leg.solve(0.0, 0.0)
SH0 = st0['shin']
th0 = leg.th0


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


pythoncom.CoInitialize()
try:
    sw = win32.GetActiveObject('SldWorks.Application')
except Exception:
    sw = win32.Dispatch('SldWorks.Application')
sw.Visible = True
sw.CloseAllDocuments(True)
sp = sw.GetOpenDocSpec(r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V11.SLDASM'); sp.Silent = True
sw.OpenDoc7(sp)
asm = sw.ActiveDoc
print('doc', asm.GetTitle, flush=True)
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
    if 'V10' in n or '轴承' in n or n.startswith('凸轮') or '舵机臂' in n:
        comps[n] = c
# design-pose transforms of the leg parts
TD = {
    '大腿骨': rigid(H, DTH), '脚': rigid(A_O, DTH, st0['A']),
    '小腿骨': rigid(K_O, SH0 - (-36.94), st0['K']),
    '大腿肌': np.eye(4), '小腿肌': np.eye(4), '凸轮': np.eye(4),
}


def apply(h, psi):
    st = leg.solve(float(h), float(psi))
    if st is None:
        return None
    K = st['K']; A = st['A']; C = st['C']; Q = st['Q']
    S = H + R2(h) @ (S_D - H)
    Fp = A + R2(h) @ (F_D - A)
    Tc = map2(C_D, Q_D, C, Q)
    Tk = map2(S_D, F_D, S, Fp)
    for n, c in comps.items():
        if n.startswith('25舵机臂'):
            continue
        if n.startswith('大腿骨') or n in ('轴承-4','轴承-6'):
            T = rigid(H, h) @ TD['大腿骨']
        elif n.startswith('脚') or n == '轴承-5':
            T = rigid(A, h) @ TD['脚']
        elif n.startswith('小腿骨') or n in ('轴承-1', '轴承-2', '轴承-3'):
            T = rigid(K, st['shin'] - SH0) @ TD['小腿骨']
        elif n.startswith('大腿肌'):
            T = Tc
        elif n.startswith('小腿肌'):
            T = Tk
        elif n.startswith('凸轮'):
            T = rigid(O1, psi) @ TD['凸轮']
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
        if '轴承' in n1 or '轴承' in n2:
            continue
        leg1 = any(k in n1 for k in ('V10', '凸轮')) and '舵机' not in n1
        leg2 = any(k in n2 for k in ('V10', '凸轮')) and '舵机' not in n2
        if leg1 and leg2:
            rows.append((x.Volume * 1e9, n1, n2))
    rows.sort(reverse=True)
    return rows


apply(0, 0); asm.EditRebuild3
r = check()
print('DESIGN leg interference: %d %s' % (len(r), r[:5]), flush=True)
asm.ShowNamedView2('*Isometric', 7); asm.ViewZoomtofit2()
bmp = r'D:\MyProg\DOGBOT\cad\asm_v10.bmp'; asm.SaveBMP(bmp, 1600, 1200)
from PIL import Image
Image.open(bmp).save(r'D:\MyProg\DOGBOT\analysis\asm_v11.png')
out = ['DESIGN pose leg interference: %d' % len(r)] + ['%08.1f | %s <> %s' % x for x in r]
bad = 0; tot = 0
for h in (-30, -15, 0, 15, 30):
    for psi in (-10, 10, 30, 50):
        if apply(h, psi) is None:
            continue
        asm.EditRebuild3; tot += 1
        rr = check()
        if rr:
            bad += 1
            out.append('h=%d psi=%d : %s' % (h, psi, ' '.join('%.1f[%s<>%s]' % x for x in rr[:3])))
print('SWEEP: %d/%d poses with leg interference' % (bad, tot), flush=True)
for l in out[1:]:
    print(' ', l, flush=True)
open(r'D:\MyProg\DOGBOT\analysis\v11_interference.txt', 'w', encoding='utf-8').write('\n'.join(out) + '\n')
apply(0, 0); asm.EditRebuild3
asm.SaveAs3(r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V11.SLDASM', 0, 2)
print('DONE')
