"""Draw the ORIGINAL vs OPTIMISED leg structure and workspace for visual confirmation."""
from __future__ import annotations
import json, math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
from scipy.spatial import ConvexHull
import leg_model_v9 as LM
import opt_final_v9 as F

plt.rcParams['font.sans-serif'] = ['Microsoft YaHei']
plt.rcParams['axes.unicode_minus'] = False

D = json.load(open(r'D:\MyProg\DOGBOT\analysis\opt_leg_v9_final2.json', encoding='utf-8'))
OPT = LM.Leg(*[D['params'][k] for k in F.NAMES])
BASE = LM.from_orig()
H = LM.H
O1 = LM.O1


def draw_leg(ax, leg, st, color='#1f77b4', lw=3.0, alpha=1.0, label=None):
    K, A, Q, C = st['K'], st['A'], st['Q'], st['C']
    S = leg.S0
    Fp = leg.F0
    # thigh (H-K-S), shin (K-A), foot (A-TOE)
    ax.plot([H[0], K[0]], [H[1], K[1]], color=color, lw=lw, alpha=alpha, solid_capstyle='round')
    ax.plot([K[0], S[0]], [K[1], S[1]], color=color, lw=lw * 0.75, alpha=alpha, ls='-')
    ax.plot([K[0], A[0]], [K[1], A[1]], color='#2ca02c', lw=lw, alpha=alpha, solid_capstyle='round')
    ax.plot([A[0], st['TOE'][0]], [A[1], st['TOE'][1]], color='#d62728', lw=lw, alpha=alpha, solid_capstyle='round')
    # knee 4-bar: O1-C crank, C-Q coupler
    ax.plot([O1[0], C[0]], [O1[1], C[1]], color='#ff7f0e', lw=lw, alpha=alpha, solid_capstyle='round')
    ax.plot([C[0], Q[0]], [C[1], Q[1]], color='#9467bd', lw=lw * 0.9, alpha=alpha, solid_capstyle='round')
    # ankle parallelogram: S-F calf link
    ax.plot([S[0], Fp[0]], [S[1], Fp[1]], color='#8c564b', lw=lw * 0.9, alpha=alpha, solid_capstyle='round')
    # pins
    pins = [('H', H, '#000000'), ('O1', O1, '#000000'), ('K', K, '#000000'),
            ('A', A, '#000000'), ('Q', Q, '#9467bd'), ('C', C, '#ff7f0e'),
            ('S', S, '#8c564b'), ('F', Fp, '#8c564b'), ('TOE', st['TOE'], '#d62728')]
    for nm, p, col in pins:
        ax.plot(p[0], p[1], 'o', ms=6, color=col, alpha=alpha, zorder=5)
    # base bracket H-O1
    ax.plot([H[0], O1[0]], [H[1], O1[1]], color='#555555', lw=2, ls=':', alpha=alpha)
    return pins


def workspace(leg):
    pts = []
    for h in np.arange(-40, 40.01, 3.0):
        for p in np.arange(-70, 70.01, 4.0):
            st = leg.solve(float(h), float(p))
            if st is None or st['mu'] < 38 or not (12 <= st['beta'] <= 115):
                continue
            pts.append(st['TOE'])
    return np.array(pts)


fig = plt.figure(figsize=(16, 11), dpi=150)
gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1.0], hspace=0.22, wspace=0.16)

# ---------------- panel A: original ----------------
ax = fig.add_subplot(gs[0, 0])
st0 = BASE.solve(0, 0)
pts = workspace(BASE)
ax.add_patch(MPoly(pts[ConvexHull(pts).vertices], closed=True, fc='#1f77b4', alpha=0.08, ec='#1f77b4', ls='--', lw=1))
draw_leg(ax, BASE, st0, color='#1f77b4')
ax.set_title('原始结构（设计位姿）\nμ0 = 25.3°  |  Q 相对小腿 180.0°  |  C 相对 O1 193.4°', fontsize=12)
ax.annotate('Q', st0['Q'], xytext=(st0['Q'][0] - 6, st0['Q'][1] - 8), fontsize=10, color='#9467bd', fontweight='bold')
ax.annotate('C', st0['C'], xytext=(st0['C'][0] - 6, st0['C'][1] + 3), fontsize=10, color='#ff7f0e', fontweight='bold')
ax.annotate('K', st0['K'], xytext=(st0['K'][0] + 3, st0['K'][1] + 2), fontsize=10, fontweight='bold')
ax.annotate('A', st0['A'], xytext=(st0['A'][0] + 3, st0['A'][1] + 2), fontsize=10, fontweight='bold')
ax.annotate('S', BASE.S0, xytext=(BASE.S0[0] + 3, BASE.S0[1] + 2), fontsize=10, color='#8c564b')
ax.annotate('F', BASE.F0, xytext=(BASE.F0[0] + 3, BASE.F0[1] - 2), fontsize=10, color='#8c564b')
ax.annotate('TOE', st0['TOE'], xytext=(st0['TOE'][0] + 3, st0['TOE'][1] - 3), fontsize=10, color='#d62728')
ax.annotate('H', H, xytext=(H[0] - 10, H[1] - 4), fontsize=10)
ax.annotate('O1', O1, xytext=(O1[0] - 12, O1[1] + 3), fontsize=10)
ax.set_xlim(-70, 80); ax.set_ylim(-210, 10); ax.set_aspect('equal'); ax.grid(alpha=0.25)
ax.set_xlabel('X / mm'); ax.set_ylabel('Y / mm')

# ---------------- panel B: optimised ----------------
ax = fig.add_subplot(gs[0, 1])
st1 = OPT.solve(0, 0)
pts1 = workspace(OPT)
ax.add_patch(MPoly(pts1[ConvexHull(pts1).vertices], closed=True, fc='#2ca02c', alpha=0.10, ec='#2ca02c', ls='--', lw=1))
draw_leg(ax, OPT, st1, color='#2ca02c')
ax.set_title('最优结构（设计位姿）\nμ0 = 58.5°  |  Q 相对小腿 212.9°  |  C 相对 O1 190.0°', fontsize=12)
ax.annotate('Q', st1['Q'], xytext=(st1['Q'][0] - 2, st1['Q'][1] - 9), fontsize=10, color='#9467bd', fontweight='bold')
ax.annotate('C', st1['C'], xytext=(st1['C'][0] - 7, st1['C'][1] + 3), fontsize=10, color='#ff7f0e', fontweight='bold')
ax.annotate('K', st1['K'], xytext=(st1['K'][0] + 3, st1['K'][1] + 2), fontsize=10, fontweight='bold')
ax.annotate('A', st1['A'], xytext=(st1['A'][0] + 3, st1['A'][1] + 2), fontsize=10, fontweight='bold')
ax.annotate('S', OPT.S0, xytext=(OPT.S0[0] + 3, OPT.S0[1] + 2), fontsize=10, color='#8c564b')
ax.annotate('F', OPT.F0, xytext=(OPT.F0[0] + 3, OPT.F0[1] - 2), fontsize=10, color='#8c564b')
ax.annotate('TOE', st1['TOE'], xytext=(st1['TOE'][0] + 3, st1['TOE'][1] - 3), fontsize=10, color='#d62728')
ax.annotate('H', H, xytext=(H[0] - 10, H[1] - 4), fontsize=10)
ax.annotate('O1', O1, xytext=(O1[0] - 12, O1[1] + 3), fontsize=10)
ax.set_xlim(-70, 80); ax.set_ylim(-210, 10); ax.set_aspect('equal'); ax.grid(alpha=0.25)
ax.set_xlabel('X / mm'); ax.set_ylabel('Y / mm')

# ---------------- panel C: workspace overlay + optimised poses ----------------
ax = fig.add_subplot(gs[1, 0])
ax.add_patch(MPoly(pts[ConvexHull(pts).vertices], closed=True, fc='#1f77b4', alpha=0.12, ec='#1f77b4', ls='--', lw=1.2, label='原始可达包络'))
ax.add_patch(MPoly(pts1[ConvexHull(pts1).vertices], closed=True, fc='#2ca02c', alpha=0.12, ec='#2ca02c', ls='--', lw=1.2, label='最优可达包络'))
for p, a in ((-10, 0.45), (20, 0.7), (50, 0.45)):
    st = OPT.solve(0, p)
    if st:
        draw_leg(ax, OPT, st, color='#2ca02c', lw=2.0, alpha=a)
ax.plot(pts[:, 0], pts[:, 1], '.', ms=2, color='#1f77b4', alpha=0.5)
ax.plot(pts1[:, 0], pts1[:, 1], '.', ms=2, color='#2ca02c', alpha=0.5)
ax.set_title('可达包络对比 + 最优结构三个曲柄姿态（ψ = −10° / +20° / +50°）', fontsize=12)
ax.set_xlim(-60, 110); ax.set_ylim(-215, 5); ax.set_aspect('equal'); ax.grid(alpha=0.25)
ax.legend(loc='upper left', fontsize=9)
ax.set_xlabel('X / mm'); ax.set_ylabel('Y / mm')

# ---------------- panel D: knee angle & transmission vs crank ----------------
ax = fig.add_subplot(gs[1, 1])
ps = np.arange(-70, 70.1, 1.0)
for tag, leg, col in (('原始', BASE, '#1f77b4'), ('最优', OPT, '#2ca02c')):
    bs, ms = [], []
    for p in ps:
        st = leg.solve(0, float(p))
        bs.append(st['beta'] if st else np.nan)
        ms.append(st['mu'] if st else np.nan)
    ax.plot(ps, bs, color=col, lw=2.2, label='%s 膝弯 β' % tag)
    ax2 = ax.twinx() if tag == '原始' else ax2
    ax2.plot(ps, ms, color=col, lw=1.4, ls='--', label='%s 传动角 μ' % tag)
ax.axhline(38, color='gray', lw=1, ls=':')
ax.set_xlabel('膝曲柄转角 ψ / °（相对设计位）')
ax.set_ylabel('膝弯 β / °')
ax2.set_ylabel('传动角 μ / °')
ax.set_title('膝行程与传动角对比（h = 0）', fontsize=12)
h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1 + l2, loc='upper left', fontsize=8)
ax.grid(alpha=0.25)

fig.suptitle('DOGBOT 腿部：原始 vs 最优（基于原始模型的核算结果，未改 CAD）', fontsize=15, y=0.995)
fig.savefig(r'D:\MyProg\DOGBOT\analysis\leg_v9_structure.png', bbox_inches='tight')
print('saved')
