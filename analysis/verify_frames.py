import struct, numpy as np, sys, json, math
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst=[]
def walk(pd,T,d):
    rep=pd_rep.get(pd); inst.append((pd,geom_rep.get(rep),T.copy(),d,name(pd)))
    for k in children.get(pd,[]):
        kr=pd_rep.get(k); key=(rep,kr) if pair_rel.get((rep,kr)) else (kr,rep)
        for t in pair_rel.get(key,[]):
            ap=s.refs(t); A1=axis_placement(s,ap[0]); A2=axis_placement(s,ap[1])
            walk(k,T@(A1@np.linalg.inv(A2)),d+1)
root=[pd for pd in pd_rep if not any(pd==c for p,c in nauo)][0]
walk(root,np.eye(4),0)
seen=set(); parts={}
for pd,geo,T,d,nm in inst:
    if d==0 or not geo or 'Servo' in nm: continue
    key=(pd,tuple(np.round(T,2).ravel()))
    if key in seen: continue
    seen.add(key); parts.setdefault(nm,(geo,T))

def read(p):
    d=open(p,'rb').read(); n=struct.unpack('<I',d[80:84])[0]
    a=np.frombuffer(d[84:84+n*50],dtype=np.uint8).reshape(n,50)
    return a[:,12:48].copy().view('<f4').astype(np.float64).reshape(n,3,3)

for nm, stl in (('小腿骨','D:/MyProg/DOGBOT/cad/优化版/小腿骨_V2.STL'),
                ('大腿肌','D:/MyProg/DOGBOT/cad/优化版/大腿肌_V3.STL')):
    T = parts[nm][1]; R=T[:3,:3]; t=T[:3,3]
    tri = read(stl); P = tri.reshape(-1,3)
    print('===', nm)
    print('  STL bbox (part frame)', np.round(P.min(0),2), np.round(P.max(0),2))
    # expected: world bbox of the part mapped into part frame
    W = (P - t) @ R          # part frame -> world? no: world = R@P + t  =>  world = P@R.T + t
    W = P @ R.T + t
    print('  STL bbox mapped to WORLD', np.round(W.min(0),2), np.round(W.max(0),2))
    geo, _ = parts[nm]
    print('  STEP solid bbox needs brep...')
