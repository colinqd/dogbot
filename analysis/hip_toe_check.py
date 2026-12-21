import math, warnings
import numpy as np
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')

m = K.Knee(rq=34, rc=28, lcq=72, delta=-158.4)
print('recommended hip feasibility (any crank -90..90, muQ>=35):')
for h in range(-50, 51, 5):
    cs = []
    for c in range(-90, 91, 2):
        st = m.solve(h, c)
        if st is not None:
            cs.append(c)
    if cs:
        print(' h%+3d c %4d..%3d n%d' % (h, min(cs), max(cs), len(cs)))
    else:
        print(' h%+3d none' % h)

print('\ntoe length scan, Lt57.5 Ls57.5, 10N:')
for rtoe in (58, 62, 68, 72):
    tauh=[]; tauk=[]; area_pts=[]
    lt=ls=57.5
    for thd in range(-40,21,10):
        th=math.radians(thd)
        for bd in range(0,111,10):
            b=math.radians(bd)
            k=B.H0+lt*B.u(B.THIGH0+th)
            a=k+ls*B.u(B.THIGH0+th+B.SHIN_REL0+b)
            toe=a+rtoe*B.u(B.THIGH0+B.TOE_REL)
            area_pts.append(toe)
            jh=lt*np.array([-math.sin(th),math.cos(th)])+ls*np.array([-math.sin(th+B.SHIN_REL0+b),math.cos(th+B.SHIN_REL0+b)])+rtoe*np.array([-math.sin(th+B.TOE_REL),math.cos(th+B.TOE_REL)])
            jk=ls*np.array([-math.sin(th+B.SHIN_REL0+b),math.cos(th+B.SHIN_REL0+b)])
            J=np.column_stack([jh,jk]); sv=np.linalg.svd(J,compute_uv=False)
            if sv[1]>15:
                tau=J.T@np.array([0.,-10.]);tauh.append(abs(tau[0]));tauk.append(abs(tau[1]))
    print(' toe%.0f tauHmax%.0f tauKmax%.0f reachMax%.0f'
          %(rtoe,max(tauh),max(tauk),max(np.linalg.norm(p-B.H0) for p in area_pts)))
