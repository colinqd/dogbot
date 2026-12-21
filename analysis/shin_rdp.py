import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, solid_points
from steplib import axis_placement
from layout import part_loops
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
for pd,geo,T,d,nm in inst:
    if nm=='小腿骨': break
def area(l):
    x,y=l[:,0],l[:,1]; return 0.5*abs(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1)))
R,t=T[:3,:3],T[:3,3]
lps=[lp@R.T+t for lp in part_loops(s,geo)]
outer=max(lps,key=area)[:,:2]
def rdp(pts,eps):
    keep=np.zeros(len(pts),bool); keep[0]=keep[-1]=True
    st=[(0,len(pts)-1)]
    while st:
        i,j=st.pop(); a,b=pts[i],pts[j]; ab=b-a; L=np.linalg.norm(ab)
        best,bi=-1,-1
        for k in range(i+1,j):
            d=abs(np.cross(ab,pts[k]-a))/L if L>1e-12 else np.linalg.norm(pts[k]-a)
            if d>best: best,bi=d,k
        if best>eps: keep[bi]=True; st+=[(i,bi),(bi,j)]
    return pts[keep]
for eps in (0.05,0.1,0.2,0.4):
    p=rdp(outer,eps)
    print('eps',eps,'pts',len(p),'area',round(area(p),1),'bbox',np.round(p.min(0),1),np.round(p.max(0),1))
    json.dump([[float(x),float(y)] for x,y in p], open(r'D:\MyProg\DOGBOT\cad\shin_eps%s.json'%str(eps).replace('.','_'),'w'))
