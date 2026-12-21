import sys, math, numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
import gait as G
pts=[]
for d1 in np.arange(-30,30.1,2):
    for d2 in np.arange(-20,20.1,2):
        r=G.fk(G.T1_0+math.radians(d1), G.T2_0+math.radians(d2))
        if r: pts.append(r['toe'])
P=np.array(pts)
print('toe cloud', len(P), 'x %.1f..%.1f  y %.1f..%.1f'%(P[:,0].min(),P[:,0].max(),P[:,1].min(),P[:,1].max()))
print('design toe', np.round(G.TOE0,1))
