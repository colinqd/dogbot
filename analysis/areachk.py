import json, math
import numpy as np
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
def area(p):
    x,y=p[:,0],p[:,1]
    return 0.5*abs(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1)))
def stadium(p1,p2,r,n=28):
    p1=np.array(p1,float);p2=np.array(p2,float)
    d=p2-p1;L=np.linalg.norm(d);u=d/L
    nrm=np.array([-u[1],u[0]]);a0=math.atan2(nrm[1],nrm[0])
    pts=[p2+r*np.array([math.cos(a0-math.pi*i/n),math.sin(a0-math.pi*i/n)]) for i in range(n+1)]
    pts+=[p1+r*np.array([math.cos(a0+math.pi-math.pi*i/n),math.sin(a0+math.pi-math.pi*i/n)]) for i in range(n+1)]
    return np.array(pts)
C=np.array([-47.21,-12.82]);Q=np.array([-24.0,-76.0])
st=stadium(C,Q,8.0)
print('coupler stadium poly area', round(area(st),1), 'x5.5=', round(area(st)*5.5,1))
holes=math.pi*(3.6**2+5.0**2)
print('holes area', round(holes,1), ' -> with holes', round((area(st)-holes)*5.5,1))
sh=np.array(spec['小腿骨']['outline'],float)
print('shin outline area', round(area(sh),1))
# self intersection check
def seg_int(p1,p2,p3,p4):
    d1=p2-p1;d2=p4-p3
    den=d1[0]*d2[1]-d1[1]*d2[0]
    if abs(den)<1e-14: return False
    t=((p3[0]-p1[0])*d2[1]-(p3[1]-p1[1])*d2[0])/den
    u=((p3[0]-p1[0])*d1[1]-(p3[1]-p1[1])*d1[0])/den
    return 0<t<1 and 0<u<1
bad=0
n=len(sh)
for i in range(n):
    for j in range(i+2,n):
        if i==0 and j==n-1: continue
        if seg_int(sh[i],sh[(i+1)%n],sh[j],sh[(j+1)%n]): bad+=1
print('shin self-intersections', bad)
bad=0;n=len(st)
for i in range(n):
    for j in range(i+2,n):
        if i==0 and j==n-1: continue
        if seg_int(st[i],st[(i+1)%n],st[j],st[(j+1)%n]): bad+=1
print('stadium self-intersections', bad)
