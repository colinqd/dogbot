"""Draw the six candidate optima side by side (design pose + workspace envelope)."""
from __future__ import annotations
import json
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

D = json.load(open(r'D:\MyProg\DOGBOT\analysis\alt_summary_v9.json', encoding='utf-8'))
NAMES = F.NAMES
H, O1 = LM.H, LM.O1
COL = {'原始': '#1f77b4', '均衡最优': '#2ca02c', '体态保持': '#9467bd',
       '受力最优': '#d62728', '行程最优': '#ff7f0e', '结构紧凑': '#8c564b'}


def workspace(leg):
    pts = []
    for h in np.arange(-40, 40.01, 4.0):
        for p in np.arange(-70, 70.01, 5.0):
            st = leg.solve(float(h), float(p))
            if st is None or st['mu'] < 38 or not (12 <= st['beta'] <= 115):
                continue
            pts.append(st['TOE'])
    return np.array(pts)


def draw(ax, leg, col):
    st = leg.solve(0, 0)
    pts = workspace(leg)
    ax.add_patch(MPoly(pts[ConvexHull(pts).vertices], closed=True, fc=col, alpha=0.10, ec=col, ls='--', lw=1))
    K, A, Q, C, TOE = st['K'], st['A'], st['Q'], st['C'], st['TOE']
    S, Fp = leg.S0, leg.F0
    ax.plot([H[0], K[0]], [H[1], K[1]], color=col, lw=3)
    ax.plot([K[0], S[0]], [K[1], S[1]], color=col, lw=2)
    ax.plot([K[0], A[0]], [K[1], A[1]], color='#2ca02c', lw=3)
    ax.plot([A[0], TOE[0]], [A[1], TOE[1]], color='#d62728', lw=3)
    ax.plot([O1[0], C[0]], [O1[1], C[1]], color='#ff7f0e', lw=3)
    ax.plot([C[0], Q[0]], [C[1], Q[1]], color='#9467bd', lw=2.6)
    ax.plot([S[0], Fp[0]], [S[1], Fp[1]], color='#8c564b', lw=2.6)
    ax.plot([H[0], O1[0]], [H[1], O1[1]], color='#555', lw=1.5, ls=':')
    for p in (H, O1, K, A, Q, C, S, Fp, TOE):
        ax.plot(p[0], p[1], 'o', ms=4, color='k', zorder=5)
    ax.set_xlim(-70, 90); ax.set_ylim(-210, 10); ax.set_aspect('equal'); ax.grid(alpha=0.25)


fig, axes = plt.subplots(2, 3, figsize=(15, 10.5), dpi=140)
for ax, (tag, d) in zip(axes.ravel(), D.items()):
    leg = LM.Leg(*[d['params'][k] for k in NAMES])
    draw(ax, leg, COL.get(tag, '#333'))
    m = d['metrics']
    ax.set_title('%s\n面积 %d 步幅 %.0f  μ0 %.1f  τ膝 %.0f' % (tag, m['area'], m['stride'], m['mu0'], m['tau_psi']), fontsize=11)
    ax.set_xlabel('X / mm'); ax.set_ylabel('Y / mm')
fig.suptitle('DOGBOT 腿部：六个候选最优解对比（设计位姿 + 足端可达包络）', fontsize=14, y=0.995)
fig.tight_layout()
fig.savefig(r'D:\MyProg\DOGBOT\analysis\leg_v9_alternatives.png', bbox_inches='tight')
print('saved')
