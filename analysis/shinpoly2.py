import json, numpy as np, math
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
sh = np.array(spec['小腿骨']['outline'], float)
# check convexity violations / collinear
def cross(a,b,c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
n=len(sh); sgn=0; flips=0
for i in range(n):
    c = cross(sh[i], sh[(i+1)%n], sh[(i+2)%n])
    if abs(c) < 1e-9: continue
    s = 1 if c>0 else -1
    if sgn==0: sgn=s
    elif s!=sgn: flips+=1
print('concave/convex flips', flips, 'of', n)
print('bbox', sh.min(0), sh.max(0))
# print first 8 points
for i in range(6): print(i, np.round(sh[i],2))
