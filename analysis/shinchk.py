import json, math, numpy as np
p = np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly.json')), float)
print('n', len(p))
d = np.linalg.norm(np.diff(np.vstack([p, p[:1]]), axis=0), axis=1)
print('min seg %.4f  max seg %.2f  n<0.01: %d'%(d.min(), d.max(), (d<0.01).sum()))
def seg_int(p1,p2,p3,p4):
    d1=p2-p1; d2=p4-p3; den=d1[0]*d2[1]-d1[1]*d2[0]
    if abs(den)<1e-14: return False
    t=((p3[0]-p1[0])*d2[1]-(p3[1]-p1[1])*d2[0])/den
    u=((p3[0]-p1[0])*d1[1]-(p3[1]-p1[1])*d1[0])/den
    return 1e-9<t<1-1e-9 and 1e-9<u<1-1e-9
n=len(p); bad=[]
for i in range(n):
    for j in range(i+2,n):
        if i==0 and j==n-1: continue
        if seg_int(p[i],p[(i+1)%n],p[j],p[(j+1)%n]): bad.append((i,j))
print('self-intersections', len(bad), bad[:10])
x,y=p[:,0],p[:,1]
print('area', 0.5*abs(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1))))
