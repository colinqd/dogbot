import json, numpy as np, math
J = json.load(open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json'))
shin = np.array(J['小腿骨'], float)
K = np.array([1.90,-83.17]); Q0 = np.array([-18.09,-68.15]); Qn = np.array([-24.0,-72.0]); C = np.array([-47.21,-12.82])
def inside(pt, poly):
    x,y=pt; c=False
    for i in range(len(poly)):
        x1,y1=poly[i]; x2,y2=poly[(i+1)%len(poly)]
        if ((y1>y) != (y2>y)) and (x < (x2-x1)*(y-y1)/(y2-y1+1e-15)+x1): c = not c
    return c
def dist(pt, poly):
    best=1e9
    for i in range(len(poly)):
        a,b=poly[i],poly[(i+1)%len(poly)]
        ab=b-a; L2=ab@ab
        t=0.0 if L2<1e-12 else max(0.0,min(1.0,(pt-a)@ab/L2))
        best=min(best,np.linalg.norm(pt-(a+t*ab)))
    return best
for name,q in (('old Q',Q0),('new Q',Qn)):
    r=np.linalg.norm(q-K); ang=math.degrees(math.atan2(q[1]-K[1], q[0]-K[0]))
    print('%s (%.2f,%.2f): arm=%.2f  angle=%.1f deg  inside=%s  edge_dist=%.2f mm'%(name,q[0],q[1],r,ang,inside(q,shin),dist(q,shin)))
print('coupler old %.2f  new %.2f'%(np.linalg.norm(C-Q0), np.linalg.norm(C-Qn)))
print('shin bbox x[%.1f,%.1f] y[%.1f,%.1f]'%(shin[:,0].min(),shin[:,0].max(),shin[:,1].min(),shin[:,1].max()))
