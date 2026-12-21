"""Consistent comparison of all candidate optima."""
from __future__ import annotations
import json, math
import numpy as np
import leg_model_v9 as LM
import opt_final_v9 as F
import compare_v9 as C

CAD = r'D:\MyProg\DOGBOT\analysis'
NAMES = F.NAMES


def load_params(path):
    d = json.load(open(path, encoding='utf-8'))
    return {k: float(d['params'][k]) for k in NAMES}


DESIGNS = {
    '原始': {k: float(LM.ORIG[k]) for k in NAMES},
    '均衡最优': load_params(CAD + r'\opt_leg_v9_final2.json'),
    '体态保持': load_params(CAD + r'\opt_leg_v9_minimal.json'),
    '受力最优': dict(Lt=58.41, Ls=50.59, Ltoe=67.78, th0=-67.90, beta0=25.98, alpha_KS=158.47,
                   rKS=11.12, rq=25.65, rc=30.48, alpha_Q=213.26, psi_C=193.62),
    '行程最优': dict(Lt=55.01, Ls=60.42, Ltoe=70.56, th0=-70.41, beta0=30.44, alpha_KS=156.05,
                   rKS=11.07, rq=20.70, rc=30.26, alpha_Q=213.63, psi_C=191.20),
    '结构紧凑': load_params(CAD + r'\opt_leg_v9_compact.json'),
}

out = {}
for tag, p in DESIGNS.items():
    leg = LM.Leg(*[p[k] for k in NAMES])
    m = C.metrics(leg, mu_min=38.0, beta_lim=(12.0, 115.0))
    m['Lcq'] = leg.Lcq
    m['Q'] = leg.Q0.tolist(); m['C'] = leg.C0.tolist()
    m['S'] = leg.S0.tolist(); m['F'] = leg.F0.tolist()
    m['K'] = leg.K0.tolist(); m['A'] = leg.A0.tolist(); m['TOE'] = leg.TOE0.tolist()
    out[tag] = dict(params=p, metrics=m)

hdr = '%-8s %6s %6s %6s %7s %6s %5s %5s %6s %6s %6s %6s' % (
    '方案', 'Lt', 'Ls', 'Ltoe', '面积', '步幅', 'μ0', 'μmin', 'τ膝', 'τ髋', '连杆力', '奇异值')
print(hdr)
for tag, d in out.items():
    m = d['metrics']; p = d['params']
    print('%-8s %6.1f %6.1f %6.1f %7.0f %6.1f %5.1f %5.1f %6.0f %6.0f %6.1f %6.1f' % (
        tag, p['Lt'], p['Ls'], p['Ltoe'], m['area'], m['stride'], m['mu0'], m['mu_min'],
        m['tau_psi'], m['tau_h'], m['Fc'], m['sv_min']))

print('\n--- 四连杆与孔位 ---')
for tag, d in out.items():
    p = d['params']; m = d['metrics']
    print('%-8s rq=%.2f rc=%.2f Lcq=%.2f αQ=%.1f ψC=%.1f | αKS=%.1f rKS=%.2f | Q(%.1f,%.1f) C(%.1f,%.1f) S(%.1f,%.1f) F(%.1f,%.1f)'
          % (tag, p['rq'], p['rc'], m['Lcq'], p['alpha_Q'], p['psi_C'], p['alpha_KS'], p['rKS'],
             m['Q'][0], m['Q'][1], m['C'][0], m['C'][1], m['S'][0], m['S'][1], m['F'][0], m['F'][1]))

json.dump(out, open(CAD + r'\alt_summary_v9.json', 'w'), ensure_ascii=False, indent=1)
