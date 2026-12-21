import numpy as np, math, json
spec = {p['name']: p for p in json.load(open(r'D:\MyProg\DOGBOT\cad\spec_raw.json', encoding='utf-8'))}
SHIN = np.array(spec['小腿骨']['outline'], float)
def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % len(poly)]
        if ((y1 > y) != (y2 > y)) and (x < (x2-x1)*(y-y1)/(y2-y1+1e-15)+x1): c = not c
    return c
def dist_poly(pt, poly):
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i+1) % len(poly)]
        ab = b-a; L2 = ab@ab
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt-a)@ab/L2))
        best = min(best, np.linalg.norm(pt-(a+t*ab)))
    return best
for q in [(-20,-74),(-20,-78),(-21,-76),(-20,-76),(-19,-78),(-21,-74),(-20,-72)]:
    p = np.array(q, float)
    print(q, 'inside', inside(p, SHIN), 'clearance', round(dist_poly(p, SHIN), 2))
