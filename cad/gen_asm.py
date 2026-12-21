"""Build SLDASM: insert 7 parts, mate them at the joints by selecting hole edges."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, geom_rep.get(rep), T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
seen = set(); parts = {}
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo or 'Servo' in nm:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.setdefault(nm, (geo, T))

ORIG = r'D:\MyProg\DOGBOT\cad\狐狸_原版'
NEW = r'D:\MyProg\DOGBOT\cad\优化版'
OUTDIR = r'D:\MyProg\DOGBOT\cad\装配'

# local coordinates of each joint in each part's own frame
JOINTS = {
    'A': ('髋关节双舵机座', (-14.29, -5.00), '凸轮', (-14.29, -5.00)),
    'B': ('髋关节双舵机座', (-14.29, -25.40), '大腿骨', (-14.29, -25.40)),
    'C': ('凸轮', (-47.21, -12.82), '大腿肌_V3', (-47.21, -12.82)),
    'E': ('小腿骨_V2', (-24.00, -72.00), '大腿肌_V3', (-24.00, -72.00)),
    'F': ('大腿骨', (1.90, -83.17), '小腿骨_V2', (1.90, -83.17)),
    'G': ('小腿骨_V2', (45.86, -116.22), '脚', (45.86, -116.22)),
    'H': ('大腿骨', (5.61, -68.64), '小腿肌', (5.61, -68.64)),
    'J': ('脚', (47.46, -104.33), '小腿肌', (47.46, -104.33)),
}
FILE = {}
for nm in ('髋关节双舵机座', '凸轮', '大腿骨', '脚', '小腿肌'):
    FILE[nm] = ORIG + '\\' + nm + '.SLDPRT'
FILE['小腿骨_V2'] = NEW + '\\小腿骨_V2.SLDPRT'
FILE['大腿肌_V3'] = NEW + '\\大腿肌_V3.SLDPRT'

ALIAS = {'小腿骨_V2': '小腿骨', '大腿肌_V3': '大腿肌'}
def local_of(part, world_xy):
    T = parts[ALIAS.get(part, part)][1]
    R = T[:3, :3]; t = T[:3, 3]
    p = R.T @ (np.array([world_xy[0], world_xy[1], 0.0]) - t)
    return float(p[0]), float(p[1])

fmt = lambda v: '%.5f' % v
L = ['Option Explicit', 'On Error Resume Next',
     'Dim fso, logf', 'Set fso = CreateObject("Scripting.FileSystemObject")',
     'Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_asm.log", 2, True)',
     'Sub L(s)', '  logf.WriteLine s : logf.Close',
     '  Set logf = fso.OpenTextFile("D:\\MyProg\\DOGBOT\\cad\\b_asm.log", 8, True)', 'End Sub',
     'Dim sw, asm, md, ext, cmp, mate, errs, i',
     'Set sw = CreateObject("SldWorks.Application")', 'sw.Visible = True', 'Err.Clear',
     'Dim at : at = "C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_assembly.asmdot"',
     'Set asm = sw.NewDocument(at, 0, 0, 0)',
     'L "asm doc=" & (Not (asm Is Nothing))',
     'If asm Is Nothing Then WScript.Quit 1',
     'Dim aerr : aerr = 0',
     'sw.ActivateDoc3 asm.GetTitle(), False, 0, aerr',
     'L "activated err=" & aerr',
     'Set md = asm',
     'Set ext = md.Extension',
     '']
order = ['髋关节双舵机座', '凸轮', '大腿骨', '小腿骨_V2', '脚', '大腿肌_V3', '小腿肌']
for nm in order:
    L.append('Set cmp = asm.AddComponent5("%s", CLng(0), "", False, "")' % FILE[nm])
    L.append('L "  raw err=" & Err.Number & " " & Err.Description')
    L.append('Err.Clear')
    L.append('L "add %s -> " & (Not (cmp Is Nothing)) & " err=" & Err.Number' % nm)
    L.append('Err.Clear')
L.append('')
L.append('asm.ClearSelection2 True')
L.append('asm.EditRebuild3')
for jn, (pa, wa, pb, wb) in JOINTS.items():
    la = local_of(pa, wa); lb = local_of(pb, wb)
    L.append('asm.ClearSelection2 True')
    L.append('L "joint %s"' % jn)
    L.append('ok1 = ext.SelectByID2("", "EDGE", %s, %s, %s, False, 1, Nothing, 0)'
             % (fmt(la[0] / 1000), fmt(la[1] / 1000), fmt(0.0)))
    L.append('ok2 = ext.SelectByID2("", "EDGE", %s, %s, %s, True, 1, Nothing, 0)'
             % (fmt(lb[0] / 1000), fmt(lb[1] / 1000), fmt(0.0)))
    L.append('L "  sel=" & ok1 & "/" & ok2 & " n=" & asm.SelectionManager.GetSelectedObjectCount2(-1)')
    L.append('Set mate = asm.AddMate5(1, 0, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0, errs, errs, errs, errs, errs, False, False, 0)')
    L.append('L "  mate=" & (Not (mate Is Nothing)) & " err=" & Err.Number')
    L.append('Err.Clear')
L += ['asm.EditRebuild3',
      'L "comps=" & asm.GetComponentCount',
      'ok = asm.SaveAs3("D:\\MyProg\\DOGBOT\\cad\\装配\\双舵机髋部_V2.SLDASM", 0, 2)',
      'L "saved=" & fso.FileExists("D:\\MyProg\\DOGBOT\\cad\\装配\\双舵机髋部_V2.SLDASM")',
      'L "END"']
open(r'D:\MyProg\DOGBOT\cad\build_asm.vbs', 'w', encoding='utf-16').write('\r\n'.join(L))
print('wrote build_asm.vbs')
for jn, (pa, wa, pb, wb) in JOINTS.items():
    print(' ', jn, pa, np.round(local_of(pa, wa), 1), '|', pb, np.round(local_of(pb, wb), 1))
