import re
p = r'D:\MyProg\DOGBOT\cad\build_all.py'
t = open(p, encoding='utf-8').read()
# use only the largest loop instead of the union of all faces
t = t.replace("""    loops = [lp @ R.T + t for lp in part_loops2(geo)]
    holes = [(h['x'], h['y'], max(h['r'], 1.2)) for h in spec[nm]['holes'] if h['r'] > 0.3]
    holes += list(extra_holes)""",
"""    all_loops = [lp @ R.T + t for lp in part_loops2(geo)]
    big = max(all_loops, key=area)
    loops = [big]
    holes = [(h['x'], h['y'], max(h['r'], 1.2)) for h in spec[nm]['holes'] if h['r'] > 0.3]
    holes += list(extra_holes)
    def _dist(pt, poly):
        b = 1e9
        for i in range(len(poly)):
            a, c = poly[i], poly[(i + 1) % len(poly)]
            ab = c - a; L2 = ab @ ab
            tt = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, (pt - a) @ ab / L2))
            b = min(b, np.linalg.norm(pt - (a + tt * ab)))
        return b
    holes = [(x, y, r) for (x, y, r) in holes if _dist(np.array([x, y]), big) > r + 1.2]""")
open(p, 'w', encoding='utf-8').write(t)
print('patched')
