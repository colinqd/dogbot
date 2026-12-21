import json, os, sys
import numpy as np
import pythoncom
import win32com.client as win32

sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

CAD = r'D:\MyProg\DOGBOT\cad'
V2 = os.path.join(CAD, '狐狸_V2')
NEW = os.path.join(CAD, '优化版')
OUT = os.path.join(V2, '双舵机髋部_V3.SLDASM')
LOG = os.path.join(CAD, 'b_asm_v3.log')
open(LOG, 'w', encoding='utf-8').close()


def log(*a):
    s = ' '.join(str(x) for x in a)
    print(s, flush=True)
    open(LOG, 'a', encoding='utf-8').write(s + '\n')


s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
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

ARM = r'D:\文件\设计\dog\重新设计\25舵机臂.SLDPRT'
SERVO = r'D:\文件\设计\dog\舵机 25Kg 4.8-6.8V.SLDASM'

shifted = {
    '凸轮': 0.0,
    '小腿骨': -4.0,
}
new_parts = {
    '大腿骨_V3': os.path.join(NEW, '大腿骨_V3.SLDPRT'),
    '大腿肌_V4': os.path.join(NEW, '大腿肌_V4.SLDPRT'),
    '脚_V2': os.path.join(NEW, '脚_V2.SLDPRT'),
    '小腿肌_V2': os.path.join(NEW, '小腿肌_V2.SLDPRT'),
}
# new parts were modelled in assembly coordinates at these Z bases; shift onto final layers
new_dz = {'大腿骨_V3': -12.5, '脚_V2': -12.5, '小腿肌_V2': -12.5, '大腿肌_V4': -8.0}
old_parts = {
    '髋关节双舵机座': os.path.join(V2, '髋关节双舵机座.SLDPRT'),
    '凸轮': os.path.join(V2, '凸轮.SLDPRT'),
    '小腿骨': os.path.join(V2, '小腿骨.SLDPRT'),
}

pythoncom.CoInitialize()
sw = win32.GetActiveObject('SldWorks.Application')
sw.Visible = True
try:
    sw.CloseAllDocuments(True)
except Exception as e:
    log('close all err', e)
# preopen all component files so AddComponent5 can resolve them
all_paths = list(new_parts.values()) + list(old_parts.values()) + [ARM, SERVO]
for p in dict.fromkeys(all_paths):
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
log('assembly', asm.GetTitle)
mathutil = sw._oleobj_.InvokeTypes(132, 0, 1, (9, 0), ())

def set_xf(cmp, T):
    Rsw = T[:3, :3].T
    data = [Rsw[0, 0], Rsw[0, 1], Rsw[0, 2], Rsw[1, 0], Rsw[1, 1], Rsw[1, 2], Rsw[2, 0], Rsw[2, 1], Rsw[2, 2],
            T[0, 3] / 1000.0, T[1, 3] / 1000.0, T[2, 3] / 1000.0, 1.0, 0.0, 0.0, 0.0]
    variant = win32.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data)
    cmp.Transform2 = mathutil.InvokeTypes(1, 0, 1, (9, 0), ((12, 1),), variant)

created = {}
def add(key, path, T=None):
    r = asm.AddComponent5(path, 0, '', False, '', 0.0, 0.0, 0.0)
    cmp = r[0] if isinstance(r, tuple) else r
    if cmp is None:
        raise RuntimeError('add failed ' + key)
    set_xf(cmp, np.eye(4) if T is None else T)
    created[key] = cmp
    log('added', key, os.path.basename(path), 'identity' if T is None else 'xf')

# fixed parts (original design pose)
for k, p in old_parts.items():
    T = mats[k].copy()
    if k in shifted:
        T[2, 3] += shifted[k]
    add(k, p, T)
# new layered links (built in assembly coordinates -> shift to final layer)
for k, p in new_parts.items():
    T = np.eye(4)
    T[2, 3] = new_dz[k]
    add(k, p, T)
# arms and servos
add('25舵机臂-凸轮', ARM, mats['25舵机臂'] if '25舵机臂' in mats else None)
# need both arm instances; fetch matrices by order from inst
arm_Ts = [T for pd, T, depth, nm in inst if nm == '25舵机臂' and depth > 0]
if len(arm_Ts) >= 2:
    set_xf(created['25舵机臂-凸轮'], arm_Ts[0])
    add('25舵机臂-大腿', ARM, arm_Ts[1])
Tservo1 = np.eye(4); Tservo1[:3, 3] = [-6.126771, -11.697534, -10.1]
Tservo2 = np.eye(4); Tservo2[:3, 3] = [-6.126771, -32.097534, -10.1]
add('舵机-上', SERVO, Tservo1)
add('舵机-下', SERVO, Tservo2)

try:
    r = asm.EditRebuild3
    log('rebuild', r)
except Exception as e:
    log('rebuild err', e)

# verify Z ranges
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
for attempt in ('SaveAs3', 'SaveAs', 'ExtSave'):
    try:
        if attempt == 'SaveAs3':
            r = asm.SaveAs3(OUT, 0, 2)
        elif attempt == 'SaveAs':
            r = asm.SaveAs(OUT)
        else:
            r = asm.Extension.SaveAs(OUT, 0, 1, None, 0, 0)
        log('save', attempt, r, os.path.exists(OUT))
        if os.path.exists(OUT):
            break
    except Exception as e:
        log('save', attempt, 'err', e)
bmp = os.path.join(CAD, 'asm_v3.bmp')
log('bmp', asm.SaveBMP(bmp, 1600, 1200), os.path.exists(bmp))
log('END')
