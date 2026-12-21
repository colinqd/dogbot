"""V12 step1/2: hole alignment (concentric) + plane alignment (Z faces) verification at design pose."""
import math, sys
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')

H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
K_O = np.array([1.90, -83.17]); A_O = np.array([45.86, -116.22])
K_N = np.array([7.54, -81.29]); A_N = np.array([48.37, -118.14])
S0 = np.array([5.61, -68.64]); F0 = np.array([47.46, -104.33])
S_N = np.array([7.99, -68.37]); F_N = np.array([48.82, -105.23])
Q_PART = np.array([-23.44, -79.73]); S_PART = np.array([3.63, -70.37]); F_PART = np.array([47.59, -103.41])
Q_N = np.array([-17.39, -75.59]); C_N = np.array([-47.21, -12.82])
DTH, DSH, DFT = 5.68, -5.14, 5.68


def R2(d):
    a = math.radians(d); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def rigid(p, d, dst=None):
    p = np.asarray(p, float); q = p if dst is None else np.asarray(dst, float)
    T = np.eye(4); T[:2, :2] = R2(d); T[:2, 3] = q - R2(d) @ p
    return T


def ap(T, p):
    return T[:2, :2] @ np.asarray(p, float) + T[:2, 3]


T_thigh = rigid(H, DTH); T_foot = rigid(A_O, DFT, A_N); T_shin = rigid(K_O, DSH, K_N)
T_cam = np.eye(4); T_coup = np.eye(4); T_calf = np.eye(4)

out = []
def P(s):
    print(s); out.append(s)

P('=== STEP 1: HOLE ALIGNMENT (concentric, design pose) ===')
joints = {
    'H': [('大腿骨_V12', ap(T_thigh, (-14.29, -25.40))), ('大腿骨颊_V12', ap(T_thigh, (-14.29, -25.40))),
          ('大腿骨上颊_V12', ap(T_thigh, (-14.29, -25.40))), ('轴承-H', H), ('舵机臂-大腿', H)],
    'K': [('小腿骨_V12', ap(T_shin, (1.90, -83.17))), ('大腿骨_V12', ap(T_thigh, (1.90, -83.17))),
          ('大腿骨颊_V12', ap(T_thigh, (1.90, -83.17))), ('轴承-K', K_N)],
    'A': [('小腿骨_V12', ap(T_shin, (45.90, -116.20))), ('脚_V12', ap(T_foot, (45.90, -116.20))),
          ('脚颊_V12', ap(T_foot, (45.90, -116.20))), ('轴承-A', A_N)],
    'Q': [('小腿骨_V12', ap(T_shin, Q_PART)), ('大腿肌_V12', Q_N), ('轴承-Q', Q_N)],
    'C': [('凸轮', C_N), ('大腿肌_V12', C_N)],
    'S': [('大腿骨_V12', ap(T_thigh, S_PART)), ('大腿骨上颊_V12', ap(T_thigh, S_PART)),
          ('小腿肌_V12', S_N), ('轴承-S', S_N)],
    'F': [('脚_V12', ap(T_foot, F_PART)), ('脚上颊_V12', ap(T_foot, F_PART)),
          ('小腿肌_V12', F_N), ('轴承-F', F_N)],
}
for j, items in joints.items():
    c = np.mean([p for _, p in items], axis=0)
    errs = [float(np.linalg.norm(p - c)) for _, p in items]
    P('  %s center=(%.2f,%.2f)  parts=%d  max_dev=%.4f mm  ok=%s' % (j, c[0], c[1], len(items), max(errs), max(errs) < 0.05))

P('')
P('=== STEP 2: PLANE ALIGNMENT (Z stack, faces flush / gaps) ===')
stacks = {
    'H': [('大腿骨颊 4.1-7.1', 4.1, 7.1), ('隔套_H1 7.1-11.1', 7.1, 11.1), ('舵机臂 11.1-17.1', 11.1, 17.1),
          ('隔套_H2 17.1-23.6', 17.1, 23.6), ('大腿骨 23.6-30.6', 23.6, 30.6)],
    'K': [('大腿骨颊 4.1-7.1', 4.1, 7.1), ('小腿骨 7.1-23.6', 7.1, 23.6), ('大腿骨 23.6-30.6', 23.6, 30.6)],
    'A': [('脚颊 4.1-7.1', 4.1, 7.1), ('小腿骨 7.1-23.6', 7.1, 23.6), ('脚 23.6-30.6', 23.6, 30.6)],
    'Q': [('小腿骨 7.1-23.6', 7.1, 23.6), ('大腿肌 24.1-28.1', 24.1, 28.1)],
    'C': [('凸轮 11.6-23.6', 11.6, 23.6), ('大腿肌 24.1-28.1', 24.1, 28.1)],
    'S': [('大腿骨 23.6-30.6', 23.6, 30.6), ('小腿肌 31.1-35.1', 31.1, 35.1), ('大腿骨上颊 35.6-38.6', 35.6, 38.6)],
    'F': [('脚 23.6-30.6', 23.6, 30.6), ('小腿肌 31.1-35.1', 31.1, 35.1), ('脚上颊 35.6-38.6', 35.6, 38.6)],
}
allok = True
for j, st in stacks.items():
    gaps = []
    for i in range(len(st) - 1):
        gaps.append(round(st[i + 1][1] - st[i][2], 2))
    ok = all(0.0 <= g <= 0.6 for g in gaps)
    allok &= ok
    P('  %s  gaps=%s  flush=%s' % (j, gaps, ok))
P('  plane alignment all ok: %s' % allok)
open(r'D:\MyProg\DOGBOT\analysis\v12_alignment.txt', 'w', encoding='utf-8').write('\n'.join(out) + '\n')
