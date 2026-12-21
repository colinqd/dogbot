import re, sys, json
import numpy as np
from collections import defaultdict
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import Step, axis_placement, parse_point

STEP_PATH = r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP'

def decode(s):
    s = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', lambda m: bytes.fromhex(m.group(1)).decode('utf-16-be'), s)
    return re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), s)

def load():
    s = Step(STEP_PATH)
    E = s.ent
    # ---- rep <-> PD ----
    rep_pd, pd_rep = {}, {}
    for i, b in E.items():
        if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
            r0, r1 = s.refs(i)[:2]
            for pd in s.refs(r0):
                if E.get(pd, '').startswith('PRODUCT_DEFINITION '):
                    rep_pd[r1] = pd
                    pd_rep[pd] = r1
    # ---- names ----
    def name(pd):
        for r in s.refs(pd):
            if E.get(r, '').startswith('PRODUCT_DEFINITION_FORMATION'):
                for r2 in s.refs(r):
                    if E.get(r2, '').startswith('PRODUCT '):
                        m = re.search(r"PRODUCT\s*\(\s*'([^']*)'", E[r2])
                        return decode(m.group(1)) if m else '?'
        return '?'
    # ---- relationships ----
    pair_rel = defaultdict(list)
    for i, b in E.items():
        if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b:
            refs = s.refs(i)
            if len(refs) >= 3:
                pair_rel[(refs[0], refs[1])].append(refs[2])
    # ---- NAUO ----
    children = defaultdict(list)
    nauo = []
    for i, b in E.items():
        if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
            refs = s.refs(i)
            nauo.append((refs[0], refs[1]))
            children[refs[0]].append(refs[1])
    return s, rep_pd, pd_rep, pair_rel, children, nauo, name

def rel_T(s, t):
    refs = s.refs(t)
    return axis_placement(s, refs[1]) @ np.linalg.inv(axis_placement(s, refs[0]))

def solid_points(s, rep, cache={}):
    if rep in cache:
        return cache[rep]
    E = s.ent
    roots = [r for r in s.refs(rep) if ('BREP' in E.get(r, '')[:40] or 'SHELL' in E.get(r, '')[:40] or 'SURFACE_MODEL' in E.get(r, '')[:40])]
    seen, pts = set(), []
    stack = list(roots)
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

def walk(s, rep_pd, pd_rep, pair_rel, children, pd, T, depth, out):
    rep = pd_rep.get(pd)
    out.append(dict(depth=depth, pd=pd, rep=rep, T=T.copy(), name=name_cache[pd]))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        ts = pair_rel.get((rep, krep), [])
        if not ts:
            ts = pair_rel.get((krep, rep), [])
        for t in ts:
            walk(s, rep_pd, pd_rep, pair_rel, children, k, T @ rel_T(s, t), depth + 1, out)
    return out

s, rep_pd, pd_rep, pair_rel, children, nauo, name = load()
name_cache = {pd: name(pd) for pd in pd_rep}
root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
rows = walk(s, rep_pd, pd_rep, pair_rel, children, root, np.eye(4), 0, [])
print('rows:', len(rows))
for r in rows:
    print('  ' * r['depth'], r['pd'], r['name'], 'rep', r['rep'])
    if r['rep'] is not None and r['depth'] > 0:
        P = solid_points(s, r['rep'])
        if len(P):
            W = P @ r['T'][:3, :3].T + r['T'][:3, 3]
            print('  ' * r['depth'], '   npts', len(P), 'bbox', np.round(W.min(0), 2), np.round(W.max(0), 2))
