"""Build 双舵机髋部_V12.SLDASM: original model + V9 holes/links + new design pose."""
import json, os, sys, math
import numpy as np
import pythoncom
import win32com.client as win32

sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

CAD = r'D:\MyProg\DOGBOT\cad'
V2 = os.path.join(CAD, '狐狸_V2')
NEW = os.path.join(CAD, '优化版')
OUT = os.path.join(V2, '双舵机髋部_V12.SLDASM')
LOG = os.path.join(CAD, 'b_asm_v12.log')
open(LOG, 'w', encoding='utf-8').close()


def log(*a):
    s = ' '.join(str(x) for x in a)
    print(s, flush=True)
    open(LOG, 'a', encoding='utf-8').write(s + '\n')


# ---------------- design pose deltas (from opt_leg_v9_keeplen) ----------------
H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
K_ORIG = np.array([1.90, -83.17]); A_ORIG = np.array([45.86, -116.22])
K_NEW = np.array([7.54, -81.29]); A_NEW = np.array([48.37, -118.14])
S0 = np.array([5.61, -68.64]); F0 = np.array([47.46, -104.33])
S_NEW = np.array([7.99, -68.37]); F_NEW = np.array([48.82, -105.23])
DTH = 5.68      # thigh about H
DPSI = 0.0      # cam unchanged
DSH = -5.14     # shin about K_NEW
DFT = 5.68      # foot about A_NEW


def R2(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def rigid(pivot, deg, dst=None):
    """4x4: rotate about pivot (deg, CCW) then move pivot to dst (default same)."""
    p = np.asarray(pivot, float); d = p if dst is None else np.asarray(dst, float)
    R = R2(deg)
    T = np.eye(4)
    T[:2, :2] = R
    T[:2, 3] = d - R @ p
    return T


def zshift(dz):
    T = np.eye(4); T[2, 3] = dz
    return T


# ---------------- original component matrices from the STEP assembly ----------------
s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []


def walk(pd, T, depth):
    inst.append((pd, T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        rep = pd_rep.get(pd); krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            walk(k, T @ (axis_placement(s, ap[0]) @ np.linalg.inv(axis_placement(s, ap[1]))), depth + 1)


root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
mats = {}
for pd, T, depth, nm in inst:
    if depth and nm not in mats:
        mats[nm] = T
arm_Ts = [T for pd, T, depth, nm in inst if nm == '25舵机臂' and depth > 0]

ARM = os.path.join(CAD, '外部件', '25舵机臂.SLDPRT')
SERVO = os.path.join(CAD, '外部件', '舵机 25Kg 4.8-6.8V.SLDASM')

def H_Z(z):
    T = np.eye(4); T[0, 3] = H[0]; T[1, 3] = H[1]; T[2, 3] = z
    return T


components = [
    ('髋关节双舵机座', os.path.join(V2, '髋关节双舵机座.SLDPRT'), np.eye(4)),
    ('凸轮', os.path.join(V2, '凸轮.SLDPRT'), mats['凸轮']),
    ('大腿骨_V12', os.path.join(NEW, '大腿骨_V12.SLDPRT'), rigid(H, DTH)),
    ('大腿骨颊_V12', os.path.join(NEW, '大腿骨颊_V12.SLDPRT'), rigid(H, DTH)),
    ('大腿骨上颊_V12', os.path.join(NEW, '大腿骨上颊_V12.SLDPRT'), rigid(H, DTH)),
    ('小腿骨_V12', os.path.join(NEW, '小腿骨_V12.SLDPRT'), rigid(K_ORIG, DSH, K_NEW)),
    ('脚_V12', os.path.join(NEW, '脚_V12.SLDPRT'), rigid(A_ORIG, DFT, A_NEW)),
    ('脚颊_V12', os.path.join(NEW, '脚颊_V12.SLDPRT'), rigid(A_ORIG, DFT, A_NEW)),
    ('脚上颊_V12', os.path.join(NEW, '脚上颊_V12.SLDPRT'), rigid(A_ORIG, DFT, A_NEW)),
    ('大腿肌_V12', os.path.join(NEW, '大腿肌_V12.SLDPRT'), np.eye(4)),
    ('小腿肌_V12', os.path.join(NEW, '小腿肌_V12.SLDPRT'), np.eye(4)),
    ('隔套_H1', os.path.join(NEW, '隔套_H1_V12.SLDPRT'), H_Z(0.0)),
    ('25舵机臂-凸轮', ARM, rigid(O1, DPSI) @ arm_Ts[0]),
    ('25舵机臂-大腿', ARM, rigid(H, DTH) @ arm_Ts[1]),
]
BUSH = os.path.join(NEW, '轴承_684ZZ.SLDPRT')
for i, (pt, z) in enumerate([(K_NEW, 7.1), (A_NEW, 7.1), ((-17.39, -75.59), 7.1),
                             (S_NEW, 23.6), (F_NEW, 23.6), (H, 23.6)]):
    T = np.eye(4); T[0, 3] = pt[0]; T[1, 3] = pt[1]; T[2, 3] = z
    components.append(('轴承-%d' % (i + 1), BUSH, T))
SP = [('隔套_S', S_NEW, '隔套_S_V12'), ('隔套_F', F_NEW, '隔套_F_V12')]
for tag, pt, fn in SP:
    T = np.eye(4); T[0, 3] = pt[0]; T[1, 3] = pt[1]
    components.append((tag, os.path.join(NEW, fn + '.SLDPRT'), T))
PINS = [('H', H, 2.6, '销轴_28.0'), ('K', K_NEW, 2.6, '销轴_28.0'), ('A', A_NEW, 2.6, '销轴_28.0'),
        ('Q', (-17.39, -75.59), 5.6, '销轴_29.5'), ('C', (-47.21, -12.82), 10.1, '销轴_25.0'),
        ('S', S_NEW, 22.1, '销轴_20.6'), ('F', F_NEW, 22.1, '销轴_20.6')]
for tag, pt, z0, fn in PINS:
    T = np.eye(4); T[0, 3] = pt[0]; T[1, 3] = pt[1]; T[2, 3] = z0
    components.append(('销轴-' + tag, os.path.join(NEW, fn + '.SLDPRT'), T))
Tservo1 = np.eye(4); Tservo1[:3, 3] = [-6.126771, -11.697534, -10.1]
Tservo2 = np.eye(4); Tservo2[:3, 3] = [-6.126771, -32.097534, -10.1]
components.append(('舵机-上', SERVO, Tservo1))
components.append(('舵机-下', SERVO, Tservo2))

pythoncom.CoInitialize()
try:
    sw = win32.GetActiveObject('SldWorks.Application')
except Exception:
    sw = win32.Dispatch('SldWorks.Application')
sw.Visible = True
try:
    sw.CloseAllDocuments(True)
except Exception as e:
    log('close all err', e)
for p in dict.fromkeys([c[1] for c in components]):
    if not os.path.exists(p):
        raise FileNotFoundError(p)
    spec = sw.GetOpenDocSpec(p)
    spec.Silent = True
    d = sw.OpenDoc7(spec)
    log('preopen', os.path.basename(p), 'ok' if d is not None else 'FAIL')

template = r'C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_assembly.asmdot'
asm = sw.NewDocument(template, 0, 0, 0)
if asm is None:
    raise RuntimeError('no assembly doc')
mathutil = sw._oleobj_.InvokeTypes(132, 0, 1, (9, 0), ())


def set_xf(cmp, T):
    Rsw = T[:3, :3].T
    data = [Rsw[0, 0], Rsw[0, 1], Rsw[0, 2], Rsw[1, 0], Rsw[1, 1], Rsw[1, 2], Rsw[2, 0], Rsw[2, 1], Rsw[2, 2],
            T[0, 3] / 1000.0, T[1, 3] / 1000.0, T[2, 3] / 1000.0, 1.0, 0.0, 0.0, 0.0]
    variant = win32.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data)
    cmp.Transform2 = mathutil.InvokeTypes(1, 0, 1, (9, 0), ((12, 1),), variant)


for key, path, T in components:
    r = asm.AddComponent5(path, 0, '', False, '', 0.0, 0.0, 0.0)
    cmp = r[0] if isinstance(r, tuple) else r
    if cmp is None:
        raise RuntimeError('add failed ' + key)
    set_xf(cmp, T)
    log('added', key)

try:
    asm.EditRebuild3
except Exception as e:
    log('rebuild err', e)

for c in asm.GetComponents(False):
    try:
        box = np.array(c.GetBox(False, False), float).reshape(2, 3) * 1000.0
        log('  %-28s Z %.1f..%.1f' % (c.Name2, box[0, 2], box[1, 2]))
    except Exception:
        pass

asm.ClearSelection2(True)
try:
    asm.ShowNamedView2('*Isometric', 7)
except Exception as e:
    log('view err', e)
asm.ViewZoomtofit2()
try:
    r = asm.SaveAs3(OUT, 0, 2)
    log('save', r, os.path.exists(OUT))
except Exception as e:
    log('save err', e)
bmp = os.path.join(CAD, 'asm_v12.bmp')
log('bmp', asm.SaveBMP(bmp, 1600, 1200), os.path.exists(bmp))
log('END')
