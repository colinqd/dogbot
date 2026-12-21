import math, warnings
import numpy as np
from scipy.spatial import ConvexHull
import knee_core_v8 as K
import leg_opt_v8 as B
warnings.filterwarnings('ignore')
D0 = math.degrees(B.wrap(B.ang(B.Q0-B.K0)-B.THIGH0-B.SHIN_REL0))


def metrics(m):
    rows = []
    for h in (-30,-20,-10,0,10,20,30):
        prev=None
        for c in np.arange(-70,71,5):
            st=m.solve(h,float(c),prev['q'] if prev is not None else None)
            if st is None: st=m.solve(h,float(c))
            if st is None: continue
            prev=st; rows.append(st)
    muq=np.array([r['mu_q'] for r in rows]); muc=np.array([r['mu_c'] for r in rows])
    stats=[]
    for h,c in ((-20,0),(-10,0),(0,0),(10,0),(20,0),(-20,20),(0,20),(20,-20),(-10,-20),(10,20)):
        s=m.static(h,c)
        if s: stats.append(s)
    return dict(n=len(rows), muq05=np.percentile(muq,5), mucmin=muc.min(),
                tauc=max(abs(s['tau_c']) for s in stats) if stats else 9999,
                tauh=max(abs(s['tau_h']) for s in stats) if stats else 9999,
                sv=min(s['sv_min'] for s in stats) if stats else 0)


print('=== practical knee candidates ===')
for rq,rc,lcq,d in ((32,28,68,-161.4),(34,28,72,-158.4),(34,28,74,-158.4),
                    (35,27,74,-158.4),(36,28,76,-156.4),(34,30,72,-158.4)):
    m=K.Knee(rq=rq,rc=rc,lcq=lcq,delta=d)
    r=metrics(m)
    print('rq%.0f rc%.0f L%.0f d%.1f Q(%.1f,%.1f) C(%.1f,%.1f) | n%d muQ%.0f muC%.0f '
          'tauC%.0f tauH%.0f sv%.0f'
          %(rq,rc,lcq,d,m.q0[0],m.q0[1],m.c0[0],m.c0[1],r['n'],r['muq05'],r['mucmin'],
            r['tauc'],r['tauh'],r['sv']))

print('\n=== fixed Lt+Ls=115, 2R workspace/statics ===')
for lt in np.arange(50,65.1,2.5):
    ls=115-lt
    pts=[]; th_list=[]; tauh=[]; tauk=[]; svs=[]
    for thd in range(-40,21,10):
        th=math.radians(thd)
        for bd in range(0,111,10):
            b=math.radians(bd)
            k=B.H0+lt*B.u(B.THIGH0+th)
            a=k+ls*B.u(B.THIGH0+th+B.SHIN_REL0+b)
            toe=a+B.R_TOE*B.u(B.THIGH0+B.TOE_REL)
            pts.append(toe)
            jh=lt*np.array([-math.sin(th),math.cos(th)]) \
               +ls*np.array([-math.sin(th+B.SHIN_REL0+b),math.cos(th+B.SHIN_REL0+b)]) \
               +B.R_TOE*np.array([-math.sin(th+B.TOE_REL),math.cos(th+B.TOE_REL)])
            jk=ls*np.array([-math.sin(th+B.SHIN_REL0+b),math.cos(th+B.SHIN_REL0+b)])
            J=np.column_stack([jh,jk]); sv=np.linalg.svd(J,compute_uv=False)
            if sv[1]>15:
                tau=J.T@np.array([0.,-10.]); tauh.append(abs(tau[0])); tauk.append(abs(tau[1])); svs.append(sv[1])
    hull=ConvexHull(np.array(pts)).volume
    print('Lt%.1f Ls%.1f area%.0f reach%.0f..%.0f tauHmax%.0f tauKmax%.0f svMed%.0f'
          %(lt,ls,hull,min(np.linalg.norm(p-B.H0) for p in pts),
            max(np.linalg.norm(p-B.H0) for p in pts),max(tauh),max(tauk),np.median(svs)))
