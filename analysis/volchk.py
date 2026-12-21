import json, math
import numpy as np
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
def area(p):
    x,y = p[:,0], p[:,1]
    return 0.5*abs(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1)))
sh = np.array(spec['小腿骨']['outline'],float)
print('shin outline area', round(area(sh),1), 'x12 =', round(area(sh)*12,0))
for h in spec['小腿骨']['holes']:
    print('  hole', h['x'], h['y'], h['r'], 'rmax', h['rmax'])
co = np.array(spec['大腿肌']['outline'],float)
print('coupler orig outline area', round(area(co),1))
# stadium
C=np.array([-47.21,-12.82]); Q=np.array([-24.0,-76.0]); r=8.0
print('new coupler stadium area', round(math.pi*r*r + 2*r*np.linalg.norm(Q-C),1), 'x5.5 =', round((math.pi*r*r+2*r*np.linalg.norm(Q-C))*5.5,0))
