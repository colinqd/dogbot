import numpy as np, math, sys
sys.path.insert(0,r'D:\MyProg\DOGBOT\analysis')
from opt_o1moved import O1, K, Q, TOE, R_CRANK
def trav(C, psi0, r_c, L, r_q):
    def solve(psi):
        Cd = O1 + r_c*np.array([math.cos(psi), math.sin(psi)])
        d = np.linalg.norm(K-Cd)
        if d > L+r_q or d < abs(L-r_q): return None
        a = (L**2-r_q**2+d**2)/(2*d); h = math.sqrt(max(0.0,L**2-a**2))
        p = Cd + a*(K-Cd)/d
        off = np.array([-(K-Cd)[1], (K-Cd)[0]])/d*h
        q1,q2 = p+off, p-off
        Qd = q1 if np.linalg.norm(q1-Q) < np.linalg.norm(q2-Q) else q2
        dth = math.atan2(*(Qd-K)[::-1]) - math.atan2(*(Q-K)[::-1])
        return (dth+math.pi)%(2*math.pi)-math.pi
    lo=hi=0.0
    for s in (1,-1):
        last=None
        for t in np.arange(0,90.1,1.0):
            d = solve(psi0 + s*math.radians(t))
            if d is None: break
            if last is not None and abs(d-last) > 0.6: break
            last=d
            v=math.degrees(d)
            if s>0: hi=max(hi,v)
            else: lo=min(lo,v)
    return lo,hi
r_q = float(np.linalg.norm(Q-K))
rows=[]
for ang in range(-180,181,5):
    C = O1 + R_CRANK*np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    r_c=float(np.linalg.norm(C-O1)); L=float(np.linalg.norm(C-Q))
    v1=C-Q; v2=K-Q
    mu=math.degrees(math.acos(np.clip(v1@v2/(np.linalg.norm(v1)*np.linalg.norm(v2)),-1,1))); mu=min(mu,180-mu)
    psi0=math.atan2(C[1]-O1[1], C[0]-O1[0])
    lo,hi=trav(C,psi0,r_c,L,r_q)
    rows.append((ang,mu,lo,hi,hi-lo,L,C))
rows=[r for r in rows if r[4]>=70]
rows.sort(key=lambda r: (abs(r[1]-75) + abs(r[4]-90)/10))
for r in rows[:10]:
    print('ang=%6.1f mu=%4.1f knee[%5.1f..%5.1f] travel=%5.1f L=%5.1f C=(%6.2f,%6.2f)'%(r[0],r[1],r[2],r[3],r[4],r[5],r[6][0],r[6][1]))
if not rows: print('no candidate with travel>=70')
