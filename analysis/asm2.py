"""Resolve SW STEP assembly -> per-occurrence world transforms + BREP bboxes."""
import re, sys
import numpy as np
from collections import deque, defaultdict

sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import Step, axis_placement, parse_point, parse_dir

def decode_step_name(s):
    def x2(m):
        try:
            return bytes.fromhex(m.group(1)).decode('utf-16-be')
        except Exception:
            return m.group(0)
    s = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', x2, s)
    s = re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), s)
    return s

class Asm:
    def __init__(self, path):
        self.s = Step(path)
        s = self.s
        # rep -> pd
        self.rep_pd = {}
        for i, b in s.ent.items():
            if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
                refs = s.refs(i)
                if len(refs) == 2:
                    for pd in s.refs(refs[0]):
                        if s.ent.get(pd, '').startswith('PRODUCT_DEFINITION '):
                            self.rep_pd[refs[1]] = pd
        # relationships (multiple per pair possible)
        self.rel = []
        for i, b in s.ent.items():
            if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b:
                refs = s.refs(i)
                if len(refs) >= 3:
                    self.rel.append((refs[0], refs[1], refs[2]))
        self.pair_rel = defaultdict(list)
        for r1, r2, t in self.rel:
            self.pair_rel[(r1, r2)].append(t)
        # nauo
        self.pds = {}
        for i, b in s.ent.items():
            if b.startswith('PRODUCT_DEFINITION '):
                self.pds[i] = True
        self.children = defaultdict(list)
        self.nauo = []
        for i, b in s.ent.items():
            if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
                refs = s.refs(i)
                self.nauo.append((refs[0], refs[1]))
                self.children[refs[0]].append(refs[1])
        self.pd_rep = {v: k for k, v in self.rep_pd.items()}
        self.brep_cache = {}
        self._brep_index()

    def _brep_index(self):
        """Map every entity -> set of solid roots it belongs to, by walking shells of each solid."""
        s = self.s
        # reverse adjacency
        self.all_points = {}
        for i, b in s.ent.items():
            if b.startswith('CARTESIAN_POINT'):
                self.all_points[i] = parse_point(b)

    def name(self, pd):
        s = self.s
        for r in s.refs(pd):
            if s.ent.get(r, '').startswith('PRODUCT_DEFINITION_FORMATION'):
                for r2 in s.refs(r):
                    if s.ent.get(r2, '').startswith('PRODUCT '):
                        m = re.search(r"PRODUCT\s*\(\s*'([^']*)'", s.ent[r2])
                        return decode_step_name(m.group(1)) if m else '?'
        return '?'

    def solid_points(self, rep):
        """Collect cartesian points belonging to the solid(s) of representation rep."""
        if rep in self.brep_cache:
            return self.brep_cache[rep]
        s = self.s
        # find solids in rep items
        bodies = []
        for r in s.refs(rep):
            b = s.ent.get(r, '')
            if 'BREP' in b[:40] or 'SHELL' in b[:40] or 'SURFACE_MODEL' in b[:40]:
                bodies.append(r)
        # fallback: any refs that lead to faces
        seen = set()
        pts = []
        stack = list(bodies)
        while stack:
            u = stack.pop()
            if u in seen:
                continue
            seen.add(u)
            if u in self.all_points:
                pts.append(self.all_points[u])
            for v in s.refs(u):
                if v not in seen:
                    stack.append(v)
        arr = np.array(pts) if pts else np.zeros((0, 3))
        self.brep_cache[rep] = arr
        return arr

    def place(self, T, pts):
        return pts @ T[:3, :3].T + T[:3, 3]


def rel_transform(s, t, mode='A2A1'):
    refs = s.refs(t)
    A1 = axis_placement(s, refs[0])
    A2 = axis_placement(s, refs[1])
    if mode == 'A2A1':
        return A2 @ np.linalg.inv(A1)
    return np.linalg.inv(A2) @ A1


def walk(a, pd, T, depth=0, out=None, occ_path=''):
    """Return list of (depth, name, T_world, rep)."""
    out = [] if out is None else out
    rep = a.pd_rep.get(pd)
    out.append((depth, a.name(pd), T.copy(), rep, occ_path))
    kids = a.children.get(pd, [])
    for k in kids:
        krep = a.pd_rep.get(k)
        ts = a.pair_rel.get((rep, krep), [])
        if not ts:
            ts = a.pair_rel.get((krep, rep), [])
        if not ts:
            continue
        for t in ts:
            Tl = rel_transform(a.s, t)
            walk(a, k, T @ Tl, depth + 1, out, occ_path)
    return out


if __name__ == '__main__':
    a = Asm(r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP')
    root = None
    for pd in a.pds:
        if not any(pd == c for p, c in a.nauo):
            root = pd
    print('root', root, a.name(root))
    for mode in ['A2A1', 'invA2A1']:
        print('=' * 20, mode)
        globals()['rel_transform'] = (lambda s, t, mode=mode: (lambda: None)()) if False else None
        # rebind
        def rt(s, t, mode=mode):
            refs = s.refs(t)
            A1 = axis_placement(s, refs[0]); A2 = axis_placement(s, refs[1])
            return A2 @ np.linalg.inv(A1) if mode == 'A2A1' else np.linalg.inv(A2) @ A1
        globals()['rel_transform'] = rt
        rows = walk(a, root, np.eye(4))
        allpts = []
        for depth, nm, T, rep, op in rows:
            if rep is None or depth == 0:
                continue
            pts = a.solid_points(rep)
            if len(pts) == 0:
                continue
            wp = a.place(T, pts)
            allpts.append(wp)
            lo, hi = wp.min(0), wp.max(0)
            print(f'{depth} {nm:<32} n={len(pts):6d} bbox=({lo[0]:8.2f},{lo[1]:8.2f},{lo[2]:8.2f}) - ({hi[0]:8.2f},{hi[1]:8.2f},{hi[2]:8.2f})  size=({hi[0]-lo[0]:.1f},{hi[1]-lo[1]:.1f},{hi[2]-lo[2]:.1f})')
        if allpts:
            P = np.vstack(allpts)
            print('TOTAL bbox', np.round(P.min(0), 2), np.round(P.max(0), 2), 'size', np.round(P.max(0) - P.min(0), 2))
