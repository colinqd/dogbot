import json, numpy as np, math
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
sh = np.array(spec['小腿骨']['outline'], float)
print('n', len(sh), 'first', sh[0], 'last', sh[-1], 'closure gap', np.linalg.norm(sh[0]-sh[-1]))
d = np.linalg.norm(np.diff(np.vstack([sh, sh[:1]]), axis=0), axis=1)
print('min seg', d.min(), 'max seg', d.max(), 'n<0.001', (d<0.001).sum())
# duplicate points
import collections
seen=set(); dup=0
for p in sh:
    k=(round(p[0],4),round(p[1],4))
    if k in seen: dup+=1
    seen.add(k)
print('duplicate vertices', dup)
# cross sign changes (self-intersection quick)
def area(p):
    x,y=p[:,0],p[:,1]
    return 0.5*(np.dot(x,np.roll(y,-1))-np.dot(y,np.roll(x,-1)))
print('signed area', area(sh))
big = np.where(d>25)[0]
print('long segments idx', big[:10], d[big][:10])
