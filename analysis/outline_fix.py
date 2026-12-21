"""Fix arc sampling (minor arc) and re-extract outlines; verify against part bbox."""
import sys, json, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement, parse_point

def area(l):
    x, y = l[:, 0], l[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
E = s.ent

def edge_points(ec, n=24):
    refs = s.refs(ec)
    if len(refs) < 3:
        return []
    v1, v2, cur = refs[0], refs[1], refs[2]
    p1 = parse_point(E[s.refs(v1)[0]])
    p2 = parse_point(E[s.refs(v2)[0]])
    cb = E.get(cur, '')
    if cb.startswith('CIRCLE'):
        cref = s.refs(cur)
        A = axis_placement(s, cref[0])
        r = float(__import__('re').search(r',\s*([-+0-9.eE]+)\s*\)', cb).group(1))
        c, ax = A[:3, 3], A[:3, 2]
        u = p1 - c
        u = u / (np.linalg.norm(u) + 1e-12)
        v = np.cross(ax, u)
        a1 = 0.0
        a2 = math.atan2((p2 - c) @ v, (p2 - c) @ u)
        if a2 < 0:
            a2 += 2 * math.pi
        if a2 > math.pi:          # take the minor arc
            a2 -= 2 * math.pi
        return [c + r * (math.cos(a) * u + math.sin(a) * v) for a in np.linspace(a1, a2, n)]
    if cb.startswith('B_SPLINE'):
        cps = [parse_point(E[r]) for r in s.refs(cur) if E.get(r, '').startswith('CARTESIAN_POINT')]
        if len(cps) >= 2:
            t = np.linspace(0, 1, n)
            out = []
            for tt in t:
                q = cps
                while len(q) > 1:
                    q = [(1 - tt) * np.array(q[i]) + tt * np.array(q[i + 1]) for i in range(len(q) - 1)]
                out.append(np.array(q[0]))
            return out
    return [p1, p2]

import re
def face_loops(face):
    loops = []
    for b in s.refs(face):
        if not E.get(b, '').startswith(('FACE_OUTER_BOUND', 'FACE_BOUND')):
            continue
        lp = s.refs(b)
        if not lp:
            continue
        oe = s.refs(lp[0])
        pts = []
        for o in oe:
            m = re.search(r"ORIENTED_EDGE\s*\(\s*'[^']*'\s*,\s*\*\s*,\s*\*\s*,\s*#(\d+)\s*,\s*\.(T|F)\.", E.get(o, ''))
            if not m:
                continue
            seg = edge_points(int(m.group(1)))
            if not seg:
                continue
            if m.group(2) == 'F':
                seg = seg[::-1]
            if pts and np.linalg.norm(pts[-1] - seg[0]) > 1e-6:
                pts.append(seg[0])
            pts.extend(seg)
        if len(pts) > 2:
            loops.append(np.array(pts))
    return loops

def part_loops2(geo):
    out = []
    seen, stack = set(), list(s.refs(geo))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        if E.get(u, '').startswith('ADVANCED_FACE'):
            out.extend(face_loops(u))
        stack.extend(v for v in s.refs(u) if v not in seen)
    return out

inst = []
def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append((pd, geom_rep.get(rep), T.copy(), depth, name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)
seen = set(); parts = {}
for pd, geo, T, depth, nm in inst:
    if depth == 0 or not geo or 'Servo' in nm:
        continue
    key = (pd, tuple(np.round(T, 2).ravel()))
    if key in seen:
        continue
    seen.add(key); parts.setdefault(nm, (geo, T))

out = {}
for nm in ('小腿骨', '大腿肌', '大腿骨', '脚'):
    geo, T = parts[nm]
    R, t = T[:3, :3], T[:3, 3]
    lps = [lp @ R.T + t for lp in part_loops2(geo)]
    big = max(lps, key=area)
    out[nm] = [[float(x), float(y)] for x, y in big[:, :2]]
    print('%-6s loops=%2d  outer area=%8.1f  bbox x[%7.2f,%7.2f] y[%8.2f,%7.2f]'
          % (nm, len(lps), area(big), big[:, 0].min(), big[:, 0].max(), big[:, 1].min(), big[:, 1].max()))
json.dump(out, open(r'D:\MyProg\DOGBOT\cad\outlines_fixed.json', 'w'), ensure_ascii=False)
print('saved outlines_fixed.json')
