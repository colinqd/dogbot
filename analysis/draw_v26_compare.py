"""Static comparison figure: 均衡方案(V25 params) vs V26 (anti-reverse-bend params)."""
import math, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, FancyArrowPatch

plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

H = np.array([-14.29, -25.40]); O1 = np.array([-14.29, -5.00])
PA = dict(Lt=60, Ls=55, Ltoe=68, th0=-68.661, beta0=26.588, alpha_KS=156.665, rKS=12.924,
          rq=25.573, alpha_Q=209.204, rc=33.84, psi_C=193.36)
PB = dict(Lt=60, Ls=55, Ltoe=68, th0=-70.11, beta0=34.0, alpha_KS=156.665, rKS=12.924,
          rq=33.64, alpha_Q=208.33, rc=22.02, psi_C=182.09)


def u(d):
    return np.array([math.cos(math.radians(d)), math.sin(math.radians(d))])


def wrap(d):
    return (d + 180) % 360 - 180


def circle_int(c1, r1, c2, r2):
    dv = c2 - c1; d = np.linalg.norm(dv)
    if d < 1e-9 or d > r1 + r2 + 1e-9 or d < abs(r1 - r2) - 1e-9:
        return None
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d); h2 = r1 * r1 - a * a
    if h2 < -1e-6:
        return None
    h = math.sqrt(max(0, h2)); p = c1 + a * dv / d; n = np.array([-dv[1], dv[0]]) / d
    return p + h * n, p - h * n


class Leg:
    def __init__(self, P):
        self.P = P
        K0 = H + P['Lt'] * u(P['th0'])
        Q0 = K0 + P['rq'] * u(P['th0'] + P['beta0'] + P['alpha_Q'])
        C0 = O1 + P['rc'] * u(P['psi_C'])
        self.Lcq = np.linalg.norm(C0 - Q0)
        self.sign = np.sign(np.cross(C0 - K0, Q0 - K0))

    def solve(self, h, psi):
        P = self.P; th = P['th0'] + h
        K = H + P['Lt'] * u(th); C = O1 + P['rc'] * u(P['psi_C'] + psi)
        sols = circle_int(K, P['rq'], C, self.Lcq)
        if sols is None:
            return None
        Q = None
        for c in sols:
            if abs(np.sign(np.cross(C - K, c - K)) - self.sign) < 0.5:
                Q = c; break
        if Q is None:
            return None
        shin = math.degrees(math.atan2(Q[1] - K[1], Q[0] - K[0])) - P['alpha_Q']
        beta = wrap(shin - th)
        v1 = C - Q; v2 = K - Q
        mu = math.degrees(math.acos(np.clip(np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
        mu = min(mu, 180 - mu)
        A = K + P['Ls'] * u(shin)
        S = K + P['rKS'] * u(th + P['alpha_KS'])
        F = A + P['rKS'] * u(th + P['alpha_KS'])
        TOE = A + P['Ltoe'] * u(th + P['alpha_KS'] - 180)
        return dict(K=K, C=C, Q=Q, A=A, S=S, F=F, TOE=TOE, th=th, shin=shin, beta=beta, mu=mu)


LA = Leg(PA); LB = Leg(PB)
poses = [(0, 0, '设计位 h=0°, ψ=0°'), (40, 0, 'h=+40°, ψ=0°'), (20, -5, 'h=+20°, ψ=−5°'), (-40, 60, 'h=−40°, ψ=+60°')]


def bar(ax, p1, p2, w1, w2, fc, ec, z=1):
    d = p2 - p1; L = np.linalg.norm(d); uu = d / L; n = np.array([-uu[1], uu[0]])
    pts = []
    for k in range(9):
        a = math.pi * k / 8; pts.append(p1 + w1 * (uu * math.cos(a) + n * math.sin(a)))
    for k in range(9):
        a = math.pi + math.pi * k / 8; pts.append(p2 + w2 * (uu * math.cos(a) + n * math.sin(a)))
    ax.add_patch(Polygon(pts, closed=True, fc=fc, ec=ec, lw=1.3, zorder=z))


def curved(ax, C, Q, e, color, lw=5, z=3):
    d = Q - C; L = np.linalg.norm(d); uu = d / L; n1 = np.array([-uu[1], uu[0]]); M = (C + Q) / 2
    R = (L * L / 4 + e * e) / (2 * e); O = M + (R - e) * n1
    aC = math.atan2(C[1] - O[1], C[0] - O[0]); aQ = math.atan2(Q[1] - O[1], Q[0] - O[0])
    da = aQ - aC
    while da > math.pi: da -= 2 * math.pi
    while da < -math.pi: da += 2 * math.pi
    ang = np.linspace(aC, aC + da, 40)
    pts = np.stack([O[0] + R * np.cos(ang), O[1] + R * np.sin(ang)], 1)
    ax.plot(pts[:, 0], pts[:, 1], color=color, lw=lw, solid_capstyle='round', zorder=z)


fig, axes = plt.subplots(2, 4, figsize=(17.5, 8.6))
for row, (leg, name, col) in enumerate([(LA, '均衡方案（V25 参数）', '#2f855a'), (LB, 'V26 方案（消死点）', '#2b6cb0')]):
    for col_i, (h, psi, title) in enumerate(poses):
        ax = axes[row][col_i]
        s = leg.solve(h, psi)
        ax.set_xlim(-75, 75); ax.set_ylim(-200, 30); ax.set_aspect('equal')
        ax.axhline(-190, color='#9aa3ad', ls='--', lw=1)
        ax.grid(alpha=0.15)
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color('#cbd5e1')
        if row == 0:
            ax.set_title(title, fontsize=12, pad=8)
        if col_i == 0:
            ax.text(0.03, 0.93, name, transform=ax.transAxes, fontsize=11, color=col, fontweight='bold')
        if s is None:
            ax.text(0, -90, '无解', ha='center', color='red'); continue
        # cam + hub
        bar(ax, O1, s['C'], 8.5, 5.5, '#8a929c', '#5d6570', 2)
        ax.add_patch(Circle(O1, 10, fc='#7a828c', ec='#525a64', lw=1.2, zorder=2))
        # bones
        bar(ax, H, s['K'], 9, 9, '#c9d0d8', '#5d6570')
        bar(ax, s['K'], s['A'], 9, 9, '#c9d0d8', '#5d6570')
        bar(ax, s['A'], s['TOE'], 9, 7.5, '#c9d0d8', '#5d6570')
        # calf
        bar(ax, s['S'], s['F'], 4.5, 4.5, '#a9c3dd', '#4d6f92', 2)
        # coupler (curved outward)
        d = s['Q'] - s['C']; L = np.linalg.norm(d); uu = d / L
        mid = (s['K'] + s['A']) / 2
        side = np.sign(np.cross(uu, mid - s['C'])) or 1
        curved(ax, s['C'], s['Q'], -side * 3.5, '#5b93c7', 4.5)
        for p, nm, dx, dy in [(H, 'H', -8, 5), (s['K'], 'K', 6, 4), (s['A'], 'A', 6, 5),
                              (s['Q'], 'Q', -12, -6), (s['C'], 'C', -11, -7), (s['TOE'], '', 0, 0)]:
            ax.plot(p[0], p[1], 'o', ms=5, mfc='#f3f4f6', mec='#374151', mew=1.4, zorder=5)
            if nm:
                ax.text(p[0] + dx, p[1] + dy, nm, fontsize=9, color='#374151')
        bad = s['beta'] < 12
        ax.text(0.97, 0.06, 'β=%.1f°  μ=%.1f°' % (s['beta'], s['mu']), transform=ax.transAxes,
                ha='right', fontsize=10.5, color='#b91c1c' if bad else '#166534', fontweight='bold')
        if s['beta'] < 0:
            ax.text(0.5, 0.86, '反向折弯！', transform=ax.transAxes, ha='center', fontsize=12,
                    color='#b91c1c', fontweight='bold')

fig.suptitle('DOGBOT 腿部机构对比：均衡方案 vs V26（消死点方案）  —— 足端力 10N 下的膝角 β / 传动角 μ', fontsize=14)
plt.tight_layout(rect=[0, 0, 1, 0.95])
plt.savefig(r'D:\MyProg\DOGBOT\analysis\leg_v26_vs_v9.png', dpi=130)
print('saved')
