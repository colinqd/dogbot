"""Build a usable model of the SW assembly: instances, placements, BREP bboxes, cylinders."""
import re, sys, json, os, struct
import numpy as np
from collections import defaultdict
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import Step, axis_placement, parse_point

STEP_PATH = r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP'
OUT = r'D:\MyProg\DOGBOT\analysis\model.json'


def decode(s):
    s = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', lambda m: bytes.fromhex(m.group(1)).decode('utf-16-be'), s)
    return re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), s)


def load_step():
    s = Step(STEP_PATH)
    E = s.ent
    rep_pd, pd_rep = {}, {}
    for i, b in E.items():
        if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
            r0, r1 = s.refs(i)[:2]
            for pd in s.refs(r0):
                if E.get(pd, '').startswith('PRODUCT_DEFINITION '):
                    rep_pd[r1] = pd
                    pd_rep[pd] = r1
    geom_rep = {}
    for i, b in E.items():
        if b.startswith('SHAPE_REPRESENTATION_RELATIONSHIP') and 'WITH_TRANSFORMATION' not in b:
            r = s.refs(i)
            geom_rep[r[0]] = r[1]
            geom_rep[r[1]] = r[0]
    def name(pd):
        for r in s.refs(pd):
            if E.get(r, '').startswith('PRODUCT_DEFINITION_FORMATION'):
                for r2 in s.refs(r):
                    if E.get(r2, '').startswith('PRODUCT '):
                        m = re.search(r"PRODUCT\s*\(\s*'([^']*)'", E[r2])
                        return decode(m.group(1)) if m else '?'
        return '?'
    pair_rel = defaultdict(list)
    for i, b in E.items():
        if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b:
            refs = s.refs(i)
            if len(refs) >= 3:
                pair_rel[(refs[0], refs[1])].append(refs[2])
    children = defaultdict(list)
    nauo = []
    for i, b in E.items():
        if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
            refs = s.refs(i)
            nauo.append((refs[0], refs[1]))
            children[refs[0]].append(refs[1])
    return s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep


def solid_points(s, rep, cache={}):
    if rep in cache:
        return cache[rep]
    E = s.ent
    seen, pts = set(), []
    stack = list(s.refs(rep))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        b = E.get(u, '')
        if b.startswith('CARTESIAN_POINT'):
            pts.append(parse_point(b))
        stack.extend(v for v in s.refs(u) if v not in seen)
    arr = np.array(pts) if pts else np.zeros((0, 3))
    cache[rep] = arr
    return arr


def cylinders(s, rep, cache={}):
    """Return list of (radius, point, axis) for CYLINDRICAL_SURFACEs in the geom rep."""
    if rep in cache:
        return cache[rep]
    E = s.ent
    out = []
    for i, b in E.items():
        pass
    # walk only the solid's subgraph
    seen, stack = set(), list(s.refs(rep))
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        b = E.get(u, '')
        if b.startswith('CYLINDRICAL_SURFACE'):
            refs = s.refs(u)
            m = re.search(r'CYLINDRICAL_SURFACE\s*\(\s*\'[^\']*\'\s*,\s*#\d+\s*,\s*([-+0-9.eE]+)', b)
            if m and refs:
                A = axis_placement(s, refs[0])
                out.append((float(m.group(1)), A[:3, 3].tolist(), A[:3, 2].tolist()))
        stack.extend(v for v in s.refs(u) if v not in seen)
    cache[rep] = out
    return out


def traverse(s, pd_rep, pair_rel, children, pd, T, depth, out, consumed=defaultdict(int)):
    rep = pd_rep.get(pd)
    out.append(dict(pd=pd, rep=rep, depth=depth, T=T.tolist()))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep)
        ts = pair_rel.get(key, [])
        if not ts:
            key = (krep, rep)
            ts = pair_rel.get(key, [])
        if not ts:
            continue
        idx = consumed[key] % len(ts)
        consumed[key] += 1
        t = ts[idx]
        refs = s.refs(t)
        Tl = axis_placement(s, refs[1]) @ np.linalg.inv(axis_placement(s, refs[0]))
        traverse(s, pd_rep, pair_rel, children, k, T @ Tl, depth + 1, out, consumed)
    return out


def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:5] == b'solid' and b'facet' in data[:2000]:
        # ascii
        import re as _re
        vs = np.array([[float(x) for x in m] for m in _re.findall(r'vertex\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)', data.decode('utf-8', 'replace'))])
        return vs.reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    arr = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    tri = arr[:, 12:48].copy().view('<f4').reshape(n, 3, 3)
    return tri.astype(np.float64)


def stl_props(path):
    tri = read_stl(path)
    v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
    vol = np.einsum('ij,ij->i', v0, np.cross(v1, v2)).sum() / 6.0
    pts = tri.reshape(-1, 3)
    return dict(n=len(tri), vol=abs(vol), bbox=[pts.min(0).tolist(), pts.max(0).tolist()])


if __name__ == '__main__':
    s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
    roots = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)]
    root = roots[0]
    rows = traverse(s, pd_rep, pair_rel, children, root, np.eye(4), 0, [])
    print('rows', len(rows))
    inst = []
    for r in rows:
        nm = name(r['pd'])
        r['name'] = nm
        geo = geom_rep.get(r['rep'])
        info = dict(name=nm, depth=r['depth'], pd=r['pd'], rep=r['rep'], T=r['T'])
        if geo and r['depth'] > 0:
            P = solid_points(s, geo)
            if len(P):
                T = np.array(r['T'])
                W = P @ T[:3, :3].T + T[:3, 3]
                info['loc_bbox'] = [P.min(0).tolist(), P.max(0).tolist()]
                info['bbox'] = [W.min(0).tolist(), W.max(0).tolist()]
            info['cyl'] = cylinders(s, geo)
        inst.append(info)
    for i in inst:
        if 'bbox' in i:
            lo, hi = i['bbox']
            print(f"{'  '*i['depth']}{i['name']:<34} n_pts  bbox ({lo[0]:7.2f},{lo[1]:7.2f},{lo[2]:7.2f}) - ({hi[0]:7.2f},{hi[1]:7.2f},{hi[2]:7.2f})  size ({hi[0]-lo[0]:6.2f},{hi[1]-lo[1]:6.2f},{hi[2]-lo[2]:6.2f}) cyl={len(i['cyl'])}")
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(inst, f, ensure_ascii=False, indent=1)
    print('written', OUT)
