import json, numpy as np, sys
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
for pd,geo,T,d,nm in inst:
    if nm=='小腿骨': break
poly_w = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly.json')), float)
R=T[:3,:3]; t=T[:3,3]
P=np.column_stack([poly_w[:,0],poly_w[:,1],np.zeros(len(poly_w))])
loc=(P-t)@R
poly=loc[:,:2]
print('local outline bbox', np.round(poly.min(0),1), np.round(poly.max(0),1))
def inside(pt, poly):
    x,y=pt; c=False
    for i in range(len(poly)):
        x1,y1=poly[i]; x2,y2=poly[(i+1)%len(poly)]
        if ((y1>y)!=(y2>y)) and (x < (x2-x1)*(y-y1)/(y2-y1+1e-15)+x1): c=not c
    return c
def dist(pt, poly):
    best=1e9
    for i in range(len(poly)):
        a,b=poly[i],poly[(i+1)%len(poly)]
        ab=b-a; L2=ab@ab
        tt=0.0 if L2<1e-12 else max(0.0,min(1.0,(pt-a)@ab/L2))
        best=min(best,np.linalg.norm(pt-(a+tt*ab)))
    return best
spec={p['name']:p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json',encoding='utf-8'))}
for h in spec['小腿骨']['holes']:
    q=R.T@(np.array([h['x'],h['y'],0.0])-t)
    print('hole world(%7.2f,%8.2f) r=%.2f -> local(%7.2f,%7.2f) inside=%s edge=%.2f'%(h['x'],h['y'],h['r'],q[0],q[1],inside(q[:2],poly),dist(q[:2],poly)))
