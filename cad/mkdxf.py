import math, numpy as np
C = np.array([-47.21, -12.82]); Q = np.array([-24.0, -72.0])
def stadium(p1, p2, r, n=64):
    p1=np.array(p1,float); p2=np.array(p2,float)
    d=p2-p1; L=np.linalg.norm(d); u=d/L
    nrm=np.array([-u[1],u[0]]); a0=math.atan2(nrm[1],nrm[0])
    pts=[p2+r*np.array([math.cos(a0-math.pi*i/n),math.sin(a0-math.pi*i/n)]) for i in range(n+1)]
    pts+=[p1+r*np.array([math.cos(a0+math.pi-math.pi*i/n),math.sin(a0+math.pi-math.pi*i/n)]) for i in range(n+1)]
    return np.array(pts)
def circ(c,r,n=72):
    t=np.linspace(0,2*math.pi,n,endpoint=False)
    return np.column_stack([c[0]+r*np.cos(t), c[1]+r*np.sin(t)])
def inside(p, poly):
    x,y=p; c=False
    for i in range(len(poly)):
        x1,y1=poly[i]; x2,y2=poly[(i+1)%len(poly)]
        if ((y1>y)!=(y2>y)) and (x < (x2-x1)*(y-y1)/(y2-y1+1e-15)+x1): c = not c
    return c
waist = stadium(C,Q,4.5); b1 = circ(C,8.5); b2 = circ(Q,8.5)
# union boundary: sample all, keep points not strictly inside another
pts=[]
for poly,others in ((waist,[b1,b2]),(b1,[waist,b2]),(b2,[waist,b1])):
    for p in poly:
        if not any(inside(p,o) for o in others):
            pts.append(p)
pts=np.array(pts)
# order by nearest neighbour
used=np.zeros(len(pts),bool); order=[0]; used[0]=True
for _ in range(len(pts)-1):
    d=np.linalg.norm(pts-pts[order[-1]],axis=1); d[used]=1e9
    j=int(np.argmin(d)); order.append(j); used[j]=True
poly=pts[order]
# simplify by dropping points closer than 0.15
out=[poly[0]]
for p in poly[1:]:
    if np.linalg.norm(p-out[-1])>0.15: out.append(p)
if np.linalg.norm(out[0]-out[-1])<0.2: out.pop()
out=np.array(out)
def area(l):
    x,y=l[:,0],l[:,1]; return 0.5*abs(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1)))
print('union pts',len(out),'area',round(area(out),1),'volume x5.5',round(area(out)*5.5,0))
lines=['0','SECTION','2','ENTITIES']
for lp in [out, circ(C,3.6,72), circ(Q,5.0,72)]:
    lines+=['0','POLYLINE','8','0','66','1','70','1']
    for p in lp: lines+=['0','VERTEX','8','0','10','%.4f'%p[0],'20','%.4f'%p[1]]
    lines+=['0','SEQEND']
lines+=['0','ENDSEC','0','EOF']
open(r'D:\MyProg\DOGBOT\cad\优化版\大腿肌_V3.dxf','w').write('\n'.join(lines))
print('wrote dxf')
