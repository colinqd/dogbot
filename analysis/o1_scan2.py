import numpy as np, math, sys
sys.path.insert(0,r'D:\MyProg\DOGBOT\analysis')
from opt_o1moved import O1, K, Q, TOE
r_q = float(np.linalg.norm(Q-K))
def assess(C):
    r_c=float(np.linalg.norm(C-O1)); L=float(np.linalg.norm(C-Q))
    v1=C-Q; v2=K-Q
    mu=math.degrees(math.acos(np.clip(v1@v2/(np.linalg.norm(v1)*np.linalg.norm(v2)),-1,1))); mu=min(mu,180-mu)
    psi0=math.atan2(C[1]-O1[1], C[0]-O1[0])
    def solve(psi):
        Cd = O1 + r_c*np.array([math.cos(psi), math.sin(psi)])
        d = np.linalg.norm(K-Cd)
        if d>L+r_q or d<abs(L-r_q): return None
        a=(L**2-r_q**2+d**2)/(2*d); h=math.sqrt(max(0.0,L**2-a**2))
        p=Cd+a*(K-Cd)/d; off=np.array([-(K-Cd)[1],(K-Cd)[0]])/d*h
        q1,q2=p+off,p-off
        Qd=q1 if np.linalg.norm(q1-Q)<np.linalg.norm(q2-Q) else q2
        dth=math.atan2(*(Qd-K)[::-1])-math.atan2(*(Q-K)[::-1])
        c,s=math.cos(dth),math.sin(dth); v=TOE-K
        return dth, K+np.array([c*v[0]-s*v[1], s*v[0]+c*v[1]])
    a0=solve(psi0); a1=solve(psi0+1e-6)
    if a0 is None or a1 is None: return None
    ratio=abs((a1[0]-a0[0])/1e-6); tau=abs((a1[1][1]-a0[1][1])/1e-6*5)
    dts=[]
    for s in (1,-1):
        last=None
        for t in np.arange(0,90.1,1.0):
            r=solve(psi0+s*math.radians(t))
            if r is None: break
            d=math.degrees(r[0])
            if last is not None and abs(d-last)>0.6: break
            last=d; dts.append(d)
            if s<0: psi0b=psi0
    return dict(mu=mu,L=L,r_c=r_c,ratio=ratio,tau=tau,travel=max(dts)-min(dts),lo=min(dts),hi=max(dts))
cands=[]
for rc in np.arange(20,32.1,1.0):
  for ang in np.arange(-180,180,2.0):
    C=O1+rc*np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    if not (-46 < C[0] < 40 and -30 < C[1] < 9): continue   # keep the pin inside the bracket envelope
    a=assess(C)
    if not a: continue
    if a['mu']<50 or a['travel']<80 or a['ratio']>1.6: continue
    a['C']=C; a['ang']=ang; a['env']=max(C[1]-9.0, 0)+max(-46-C[0],0)
    cands.append(a)
print('candidates', len(cands))
cands.sort(key=lambda d: (abs(d['ratio']-0.9)*2 + abs(d['mu']-70)/80 - d['travel']/300))
for c in cands[:10]:
    print('C=(%6.2f,%6.2f) r_c=%5.2f L=%5.2f mu=%4.1f ratio=%.2f tau=%.0fNmm(%.2fkgcm) travel=%5.1f knee[%5.1f..%5.1f]'
          % (c['C'][0],c['C'][1],c['r_c'],c['L'],c['mu'],c['ratio'],c['tau'],c['tau']/98.07,c['travel'],c['lo'],c['hi']))
