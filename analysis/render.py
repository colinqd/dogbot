"""Render assembly (both transform conventions) to PNG for visual verification."""
import re, sys, json, math
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, solid_points
from steplib import axis_placement, parse_point

COLORS = [
    (230, 80, 80), (80, 160, 230), (90, 200, 120), (240, 190, 70), (170, 110, 220),
    (240, 130, 60), (60, 210, 210), (200, 80, 160), (140, 200, 60), (120, 120, 220),
    (220, 180, 140), (100, 220, 180), (200, 200, 90), (150, 150, 150), (255, 120, 160),
]

def tri_faces(s, rep):
    """Return (N,3,3) triangle array for the solid of a geometry representation."""
    E = s.ent
    verts = {}
    faces = []
    seen = set()
    stack = list(s.refs(rep))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        b = E.get(u, '')
        if b.startswith('CARTESIAN_POINT'):
            verts[u] = parse_point(b)
        if b.startswith('ADVANCED_FACE'):
            # ADVANCED_FACE('', (#bounds), #surface, .T.)
            refs = s.refs(u)
            loops = [r for r in refs if E.get(r, '').startswith('FACE_BOUND') or E.get(r, '').startswith('FACE_OUTER_BOUND')]
            for lb in loops:
                # only triangulated faces
                pass
        stack.extend(v for v in s.refs(u) if v not in seen)
    return verts

def mesh_from_advanced_brep(s, rep):
    """Extract triangles from TESSELLATED / or triangulated faces; fallback: convex hull points."""
    E = s.ent
    pts = {}
    seen, stack = set(), list(s.refs(rep))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        b = E.get(u, '')
        if b.startswith('CARTESIAN_POINT'):
            pts[u] = parse_point(b)
        stack.extend(v for v in s.refs(u) if v not in seen)
    return np.array(list(pts.values()))

def load_stl_ascii_or_bin(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:5].lower() == b'solid' and b'facet' in data[:3000]:
        txt = data.decode('utf-8', 'replace')
        v = np.array([[float(x) for x in m] for m in re.findall(r'vertex\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)', txt)])
        return v.reshape(-1, 3, 3)
    n = int.from_bytes(data[80:84], 'little')
    arr = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    return arr[:, 12:48].copy().view('<f4').astype(np.float64)


def render(tris, out, W=1100, H=900):
    """tris: list of (name, (N,3,3) array) in world coords. Painter's algorithm, 3 views."""
    views = [('XY', 0, 1, 2), ('XZ', 0, 2, 1), ('YZ', 1, 2, 0)]
    imgs = []
    for vname, ax, ay, az in views:
        allv = np.vstack([t[1].reshape(-1, 3) for t in tris])
        lo, hi = allv.min(0), allv.max(0)
        pad = 0.05 * max(hi - lo)
        lo -= pad; hi += pad
        scale = min(W / (hi[ax] - lo[ax]), H / (hi[ay] - lo[ay]))
        ox = (W - scale * (hi[ax] - lo[ax])) / 2
        oy = (H - scale * (hi[ay] - lo[ay])) / 2
        img = Image.new('RGB', (W, H), (18, 18, 24))
        dr = ImageDraw.Draw(img)
        items = []
        for name, T in tris:
            c = COLORS[abs(hash(name)) % len(COLORS)]
            sx = ox + (T[:, :, ax] - lo[ax]) * scale
            sy = oy + (hi[ay] - T[:, :, ay]) * scale
            dz = T[:, :, az].mean(1)
            # simple shading by normal
            n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1) + 1e-12
            n = n / nn[:, None]
            light = np.array([0.4, 0.5, 0.75])
            sh = 0.45 + 0.55 * np.abs(n @ light)
            for i in range(len(T)):
                items.append((dz[i], (sx[i, 0], sy[i, 0], sx[i, 1], sy[i, 1], sx[i, 2], sy[i, 2]),
                              tuple(int(min(255, c[k] * sh[i])) for k in range(3))))
        items.sort(key=lambda x: -x[0])
        for _, poly, col in items:
            dr.polygon([(poly[0], poly[1]), (poly[2], poly[3]), (poly[4], poly[5])], fill=col)
        dr.text((10, 10), vname, fill=(255, 255, 255))
        imgs.append(img)
    combo = Image.new('RGB', (W * 3, H), (0, 0, 0))
    for i, im in enumerate(imgs):
        combo.paste(im, (W * i, 0))
    combo.save(out)
    print('saved', out)


if __name__ == '__main__':
    s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
    # instance transforms from root
    inst = []

    def walk(pd, T, depth):
        rep = pd_rep.get(pd)
        inst.append((pd, rep, T.copy(), depth))
        for k in children.get(pd, []):
            krep = pd_rep.get(k)
            ts = pair_rel.get((rep, krep), [])
            if not ts:
                ts = pair_rel.get((krep, rep), [])
            for t in ts:
                ap = s.refs(t)
                A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
                # placement of child in parent frame = A1 * inv(A2)
                walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)
    root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
    walk(root, np.eye(4), 0)
    # dedupe by (pd, T)
    seen = set()
    tris = []
    stl_dir = r'D:\文件\设计\dog\狐狸'
    import os
    for pd, rep, T, depth in inst:
        if depth == 0:
            continue
        key = (pd, tuple(np.round(T, 3).ravel()))
        if key in seen:
            continue
        seen.add(key)
        nm = name(pd)
        # use STL if present
        cand = os.path.join(stl_dir, nm + '.STL')
        mesh = None
        if os.path.exists(cand):
            try:
                mesh = load_stl_ascii_or_bin(cand)
            except Exception as e:
                print('stl fail', nm, e)
        if mesh is None:
            geo = geom_rep.get(rep)
            if geo:
                P = solid_points(s, geo)
                if len(P):
                    lo, hi = P.min(0), P.max(0)
                    c = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
                    c = np.array(c)
                    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
                         (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
                    mesh = c[np.array(F)]
                    print('no stl for', nm, '-> bbox proxy', np.round(hi - lo, 1))
        if mesh is None:
            continue
        W3 = mesh.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
        tris.append((nm, W3.reshape(-1, 3, 3)))
        print(f'{nm:<20} tris={len(mesh)}')
    render(tris, r'D:\MyProg\DOGBOT\analysis\assembly.png')
