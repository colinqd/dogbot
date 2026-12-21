p = r'D:\MyProg\DOGBOT\cad\build_all.py'
t = open(p, encoding='utf-8').read()
t = t.replace("holes = [(x, y, r) for (x, y, r) in holes if _dist(np.array([x, y]), big) > r + 1.2]",
              "holes = [(x, y, r) for (x, y, r) in holes if _dist(np.array([x, y]), big[:, :2]) > r + 1.2]")
t = t.replace("    pts = trace(G, gx, gy)\n    p = rdp(pts, 0.12)\n    return p, holes",
              "    pts = trace(G, gx, gy)\n    p = rdp(pts, 0.12)\n    return p, holes")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
