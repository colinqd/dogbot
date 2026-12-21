"""Minimal STEP AP214 (SolidWorks) reader: assembly tree, placements, cylinders."""
import re, math
import numpy as np

ENT_RE = re.compile(r'#(\d+)\s*=\s*(.*?)\s*;', re.S)

class Step:
    def __init__(self, path):
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            self.text = f.read()
        self.ent = {}
        for m in ENT_RE.finditer(self.text):
            self.ent[int(m.group(1))] = m.group(2)

    def body(self, i):
        return self.ent.get(i, '')

    def refs(self, i):
        """All entity refs appearing inside entity i's argument list (excluding the id itself)."""
        b = self.ent.get(i, '')
        return [int(x) for x in re.findall(r'#(\d+)', b)]

def parse_point(s):
    m = re.search(r'\(\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*\)', s)
    return np.array([float(m.group(1)), float(m.group(2)), float(m.group(3))])

def parse_dir(s):
    return parse_point(s)

def axis_placement(step, i):
    """Return 4x4 homogeneous placement of AXIS2_PLACEMENT_3D entity i."""
    b = step.body(i)
    refs = step.refs(i)
    # AXIS2_PLACEMENT_3D ( 'name', #loc, #axis, #refdir )
    loc = parse_point(step.body(refs[0]))
    z = np.array([0., 0., 1.])
    x = np.array([1., 0., 0.])
    if len(refs) > 1:
        z = parse_dir(step.body(refs[1]))
    if len(refs) > 2:
        x = parse_dir(step.body(refs[2]))
    z = z / np.linalg.norm(z)
    x = x - np.dot(x, z) * z
    n = np.linalg.norm(x)
    if n < 1e-12:
        x = np.array([1., 0., 0.]) if abs(z[0]) < 0.9 else np.array([0., 1., 0.])
        x = x - np.dot(x, z) * z
        n = np.linalg.norm(x)
    x = x / n
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0] = x
    T[:3, 1] = y
    T[:3, 2] = z
    T[:3, 3] = loc
    return T

def transform_of_relationship(step, item_id):
    """ITEM_DEFINED_TRANSFORMATION('n','n', #ap1, #ap2) -> M mapping ap1-frame to ap2-frame."""
    refs = step.refs(item_id)
    A1 = axis_placement(step, refs[0])
    A2 = axis_placement(step, refs[1])
    return A2 @ np.linalg.inv(A1)

def entity_type(step, i):
    b = step.body(i)
    b = b.lstrip()
    if b.startswith('('):
        b = b[1:]
    m = re.match(r'([A-Z_0-9]+)', b)
    return m.group(1) if m else ''

def product_name(step, pd):
    """PD -> PDF -> PRODUCT name."""
    for r in step.refs(pd):
        if entity_type(step, r) == 'PRODUCT_DEFINITION_FORMATION':
            for r2 in step.refs(r):
                if entity_type(step, r2) == 'PRODUCT':
                    refs = step.refs(r2)
                    # first arg is name string
                    m = re.search(r"PRODUCT\s*\(\s*'([^']*)'", step.body(r2))
                    return m.group(1) if m else '?'
    return '?'

def representation_of_pd(step, pd):
    """Find the geometric representation linked to product definition pd."""
    reps = []
    for i, b in step.ent.items():
        if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
            refs = step.refs(i)
            if pd in refs:
                for r in refs:
                    if r != pd:
                        reps.append(r)
    return reps
