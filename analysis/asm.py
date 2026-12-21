"""Resolve SolidWorks STEP assembly tree with placements and per-part bboxes."""
import re, sys
import numpy as np
from collections import deque

sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import Step, axis_placement, parse_point, parse_dir


def decode_step_name(s):
    """Decode STEP \\X2\\....\\X0\\ (UTF-16BE) and \\X\\hh escapes."""
    def x2(m):
        h = m.group(1)
        try:
            return bytes.fromhex(h).decode('utf-16-be')
        except Exception:
            return m.group(0)
    s = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', x2, s)
    def x1(m):
        try:
            return chr(int(m.group(1), 16))
        except Exception:
            return m.group(0)
    s = re.sub(r'\\X\\([0-9A-Fa-f]{2})', x1, s)
    return s


class Assembly:
    def __init__(self, path):
        self.s = Step(path)
        s = self.s
        # --- adjacency for connected components ---
        adj = {i: set() for i in s.ent}
        for i, b in s.ent.items():
            for r in s.refs(i):
                if r in s.ent:
                    adj[i].add(r)
                    adj[r].add(i)
        self.comp = {}
        cid = 0
        for start in s.ent:
            if start in self.comp:
                continue
            q = deque([start])
            self.comp[start] = cid
            while q:
                u = q.popleft()
                for v in adj[u]:
                    if v not in self.comp:
                        self.comp[v] = cid
                        q.append(v)
            cid += 1

    # ---------- PD / rep / product ----------
    def pd_name(self, pd):
        s = self.s
        for r in s.refs(pd):
            b = s.ent.get(r, '')
            if b.startswith('PRODUCT_DEFINITION_FORMATION'):
                for r2 in s.refs(r):
                    if s.ent.get(r2, '').startswith('PRODUCT '):
                        m = re.search(r"PRODUCT\s*\(\s*'((?:[^'\\]|\\.)*)'", s.ent[r2])
                        return decode_step_name(m.group(1)) if m else '?'
        return '?'

    def rep_of_pd(self, pd):
        s = self.s
        out = []
        for i, b in s.ent.items():
            if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
                refs = s.refs(i)
                if len(refs) == 2 and refs[0] in s.ent:
                    pds = s.refs(refs[0])
                    if pd in pds:
                        out.append(refs[1])
        return out

    def build(self):
        s = self.s
        self.nauos = []
        for i, b in s.ent.items():
            if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
                refs = s.refs(i)
                self.nauos.append((i, refs[0], refs[1]))
        self.children = {}
        for _, p, c in self.nauos:
            self.children.setdefault(p, []).append(c)
        self.rep_pd = {}
        for pd in set([p for _, p, _ in self.nauos] + [c for _, _, c in self.nauos]):
            for r in self.rep_of_pd(pd):
                self.rep_pd[r] = pd
        # relationships
        self.rel = []
        for i, b in s.ent.items():
            if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b:
                refs = s.refs(i)
                if len(refs) >= 3:
                    self.rel.append((refs[0], refs[1], refs[2]))
        self.rel_by_pair = {}
        for r1, r2, t in self.rel:
            self.rel_by_pair[(r1, r2)] = t
            self.rel_by_pair[(r2, r1)] = t

    def rep_bbox(self, rep):
        pts = []
        c = self.comp.get(rep)
        for i, b in self.s.ent.items():
            pass
        return None

    def transform_between(self, rep_parent, rep_child):
        t = self.rel_by_pair.get((rep_parent, rep_child)) or self.rel_by_pair.get((rep_child, rep_parent))
        if t is None:
            return None
        s = self.s
        refs = s.refs(t)
        A1 = axis_placement(s, refs[0])
        A2 = axis_placement(s, refs[1])
        return A2 @ np.linalg.inv(A1)


if __name__ == '__main__':
    a = Assembly(r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP')
    a.build()
    print('components:', len(set(a.comp.values())), 'entities:', len(a.comp))
    print('\nNAUO tree:')
    for i, p, c in a.nauos:
        rp = a.rep_of_pd(p)
        rc = a.rep_of_pd(c)
        T = a.transform_between(rp[0], rc[0]) if rp and rc else None
        print(f'  {p:6d} {a.pd_name(p):<28} -> {c:6d} {a.pd_name(c):<28} reps={rp}{rc}')
        if T is not None:
            print('      t=', np.round(T[:3, 3], 3), ' R=', np.round(T[:3, :3], 3).tolist())
