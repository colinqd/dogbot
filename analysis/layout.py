"""Extract face boundary loops from STEP BREP and render even-odd filled 2D views."""
import sys, os, math, json
import numpy as np
from PIL import Image, ImageDraw, ImageChops
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step
from steplib import axis_placement, parse_point
import re


def srf(s, i):
    return s.ent.get(i, '')


def edge_points(s, ec, n=24):
    """Sample an EDGE_CURVE into a polyline from v1 to v2."""
    E = s.ent
    refs = s.refs(ec)
    if len(refs) < 3:
        return []
    v1, v2, cur = refs[0], refs[1], refs[2]
    p1 = parse_point(E[s.refs(v1)[0]])
    p2 = parse_point(E[s.refs(v2)[0]])
    cb = srf(s, cur)
    if cb.startswith('CIRCLE'):
        cref = s.refs(cur)
        A = axis_placement(s, cref[0])
        r = float(re.search(r',\s*([-+0-9.eE]+)\s*\)', cb).group(1))
        c, ax, refd = A[:3, 3], A[:3, 2], A[:3, 0]
        u = (p1 - c)
        u = u / (np.linalg.norm(u) + 1e-12)
        v = np.cross(ax, u)
        a1 = math.atan2((p1 - c) @ v, (p1 - c) @ u)
        a2 = math.atan2((p2 - c) @ v, (p2 - c) @ u)
        while a2 <= a1:
            a2 += 2 * math.pi
        return [c + r * (math.cos(a) * u + math.sin(a) * v) for a in np.linspace(a1, a2, n)]
    if cb.startswith('B_SPLINE_CURVE_WITH_KNOTS'):
        cps = [parse_point(E[r]) for r in s.refs(cur)[:6] if E[r].startswith('CARTESIAN_POINT')]
        # uniform sampling of a bezier-ish polyline through control points (approx)
        t = np.linspace(0, 1, n)
        out = []
        P = cps if len(cps) >= 4 else cps
        for tt in t:
            q = P
            while len(q) > 1:
                q = [(1 - tt) * np.array(q[i]) + tt * np.array(q[i + 1]) for i in range(len(q) - 1)]
            out.append(np.array(q[0]))
        return out
    return [p1, p2]


def face_loops(s, face):
    E = s.ent
    refs = s.refs(face)
    loops = []
    for b in refs:
        if not E.get(b, '').startswith(('FACE_OUTER_BOUND', 'FACE_BOUND')):
            continue
        lp = s.refs(b)
        if not lp:
            continue
        oe = s.refs(lp[0])
        if not oe:
            continue
        pts = []
        for o in oe:
            ob = E.get(o, '')
            m = re.search(r"ORIENTED_EDGE\s*\(\s*'[^']*'\s*,\s*\*\s*,\s*\*\s*,\s*#(\d+)\s*,\s*\.(T|F)\.", ob)
            if not m:
                continue
            ec = int(m.group(1))
            seg = edge_points(s, ec)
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


def part_loops(s, rep, cache={}):
    if rep in cache:
        return cache[rep]
    E = s.ent
    loops = []
    seen = set()
    stack = list(s.refs(rep))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        b = E.get(u, '')
        if b.startswith('ADVANCED_FACE'):
            loops.extend(face_loops(s, u))
        stack.extend(v for v in s.refs(u) if v not in seen)
    cache[rep] = loops
    return loops


def main():
    s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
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
    seen = set(); parts = []
    for pd, geo, T, depth, nm in inst:
        if depth == 0 or not geo:
            continue
        key = (pd, tuple(np.round(T, 2).ravel()))
        if key in seen:
            continue
        seen.add(key)
        parts.append((nm, geo, T))
    print('parts', len(parts))

    W, H = 1400, 1400
    cols = [(235, 90, 90), (90, 160, 235), (100, 200, 120), (240, 190, 70), (175, 120, 225),
            (245, 140, 60), (70, 210, 210), (210, 90, 165), (150, 200, 70), (130, 130, 230),
            (225, 185, 145), (110, 220, 185), (205, 205, 95), (160, 160, 160), (250, 130, 165)]
    img = Image.new('RGB', (W, H), (16, 16, 20))
    # global bounds
    allp = []
    for nm, geo, T in parts:
        for lp in part_loops(s, geo):
            allp.append(lp @ T[:3, :3].T + T[:3, 3])
    allp = np.vstack(allp)
    lo, hi = allp.min(0), allp.max(0)
    sc = min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1])) * 0.92
    ox = (W - sc * (hi[0] - lo[0])) / 2
    oy = (H - sc * (hi[1] - lo[1])) / 2

    def S(p):
        return (ox + (p[0] - lo[0]) * sc, oy + (hi[1] - p[1]) * sc)

    for k, (nm, geo, T) in enumerate(parts):
        mask = Image.new('1', (W, H), 0)
        for lp in part_loops(s, geo):
            P = lp @ T[:3, :3].T + T[:3, 3]
            poly = [S(p) for p in P[:, :2]]
            tmp = Image.new('1', (W, H), 0)
            ImageDraw.Draw(tmp).polygon(poly, fill=1)
            mask = ImageChops.logical_xor(mask, tmp)
        col = Image.new('RGB', (W, H), cols[k % len(cols)])
        img = Image.composite(Image.blend(img, col, 0.75), img, mask)
    img.save(r'D:\MyProg\DOGBOT\analysis\layout_xy.png')
    print('saved layout_xy.png')


if __name__ == '__main__':
    main()
