import numpy as np, math
F = np.array([1.90,-83.17]); G = np.array([45.86,-116.22]); C = np.array([-47.21,-12.82])
E0 = np.array([-18.09,-68.15]); E1 = np.array([-24.0,-72.0])
def ang(v): return math.degrees(math.atan2(v[1],v[0]))
def show(tag,E):
    vFG = G-F; vFE = E-F; vEC = C-E
    le = np.linalg.norm(vFE)
    a = ang(vFE)-ang(vFG)
    a = (a+180)%360-180
    mu = math.degrees(math.acos(np.clip(vEC@(-vFE)/(np.linalg.norm(vEC)*le),-1,1)))
    print('%-22s r=%.2f  dir(F->E)=%7.2f  dir(F->G)=%7.2f  bend=%6.2f  mu=%5.1f'%(tag,le,ang(vFE),ang(vFG),a,mu))
show('原设计 E0',E0)
show('新方案 E1',E1)
# 只加长不转弯
u=(E0-F)/np.linalg.norm(E0-F)
E2 = F + 28.2*u
show('只加长到28.2不转',E2)
print('E2 =',np.round(E2,2))
# 不同弯角下的 mu（保持 r=28.2）
print('\nbend vs mu (r=28.2):')
base = ang((E0-F)/np.linalg.norm(E0-F))
for db in (0,5,10,13.6,18,25,35):
    a = math.radians(base - db)   # 往哪边转
    E = F + 28.2*np.array([math.cos(a),math.sin(a)])
    vEC = C-E; vFE=E-F
    mu = math.degrees(math.acos(np.clip(vEC@(-vFE)/(np.linalg.norm(vEC)*28.2),-1,1)))
    print('  bend %5.1f deg -> mu %5.1f  E=(%7.2f,%7.2f)'%(db,mu,E[0],E[1]))
