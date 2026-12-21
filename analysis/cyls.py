import sys, re, math, numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement
s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
E = s.ent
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
geo,T=parts['小腿骨']; R,t=T[:3,:3],T[:3,3]
seen=set(); stack=list(s.refs(geo)); faces=[]
while stack:
    u=stack.pop()
    if u in seen: continue
    seen.add(u)
    if E.get(u,'').startswith('ADVANCED_FACE'): faces.append(u)
    stack.extend(v for v in s.refs(u) if v not in seen)
out=[]
for f in faces:
    for r in s.refs(f):
        if E.get(r,'').startswith('CYLINDRICAL_SURFACE'):
            refs=s.refs(r)
            A=axis_placement(s,refs[0]); rad=float(re.search(r',\s*([-+0-9.eE]+)\s*\)',E.get(r,'')).group(1))
            c=(A[:3,3]@R)+t; ax=(A[:3,2]@R)
            out.append((rad,c,ax))
out.sort(key=lambda q:-q[0])
print('cylindrical faces:',len(out))
for rad,c,ax in out:
    print('  r=%6.2f  center=(%7.2f,%8.2f,%6.2f)  axis=(%5.2f,%5.2f,%5.2f)'%(rad,c[0],c[1],c[2],ax[0],ax[1],ax[2]))
