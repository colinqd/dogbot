import sys, os, json, struct
import numpy as np
from collections import defaultdict
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from model import load_step, cylinders, solid_points
from steplib import axis_placement

np.set_printoptions(suppress=True, precision=2)
STL = r'D:\文件\设计\dog\狐狸'


def stl_volume(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:5].lower() == b'solid' and b'facet' in data[:3000]:
        import re as _re
        v = np.array([[float(x) for x in m] for m in _re.findall(
            r'vertex\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)\s+([-0-9.eE+]+)', data.decode('utf-8', 'replace'))])
        tri = v.reshape(-1, 3, 3)
    else:
        n = int.from_bytes(data[80:84], 'little')
        arr = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
        tri = arr[:, 12:48].copy().view('<f4').astype(np.float64).reshape(n, 3, 3)
    v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
    return abs(np.einsum('ij,ij->i', v0, np.cross(v1, v2)).sum() / 6.0), tri


s, rep_pd, pd_rep, pair_rel, children, nauo, name, geom_rep = load_step()
inst = []


def walk(pd, T, depth):
    rep = pd_rep.get(pd)
    inst.append(dict(pd=pd, rep=rep, geo=geom_rep.get(rep), T=T.copy(), depth=depth, name=name(pd)))
    for k in children.get(pd, []):
        krep = pd_rep.get(k)
        key = (rep, krep) if pair_rel.get((rep, krep)) else (krep, rep)
        for t in pair_rel.get(key, []):
            ap = s.refs(t)
            A1 = axis_placement(s, ap[0]); A2 = axis_placement(s, ap[1])
            walk(k, T @ (A1 @ np.linalg.inv(A2)), depth + 1)


root = [pd for pd in pd_rep if not any(pd == c for p, c in nauo)][0]
walk(root, np.eye(4), 0)

seen = set()
parts = []
for r in inst:
    if r['depth'] == 0 or not r['geo']:
        continue
    key = (r['pd'], tuple(np.round(r['T'], 2).ravel()))
    if key in seen:
        continue
    seen.add(key)
    parts.append(r)

print('Instances:', len(parts))
report = []
for k, r in enumerate(parts):
    T = r['T']
    cz = cylinders(s, r['geo'])
    W = []
    for rad, p, a in cz:
        W.append((rad, T[:3, :3] @ np.array(p) + T[:3, 3], T[:3, :3] @ np.array(a)))
    P = solid_points(s, r['geo'])
    PW = P @ T[:3, :3].T + T[:3, 3]
    vol, tri = (0, None)
    f = os.path.join(STL, r['name'] + '.STL')
    if os.path.exists(f):
        vol, tri = stl_volume(f)
    report.append(dict(name=r['name'], idx=k, T=T.tolist(), bbox=[PW.min(0).tolist(), PW.max(0).tolist()],
                       vol_stl=vol, cyl=[(rad, p.tolist(), a.tolist()) for rad, p, a in W]))
    print(f"[{k}] {r['name']:<22} bbox={np.round(PW.min(0),1)}..{np.round(PW.max(0),1)}  vol={vol/1000:.2f}cm3  ncyl={len(cz)}")

# --- cluster hole axes in 3D (world) ---
holes = []
for p in report:
    for rad, c, a in p['cyl']:
        if rad < 1.0:
            continue
        holes.append((rad, np.array(c), np.array(a), p['name']))
print('\nHoles (r>=1.0) cluster:')
used = [False] * len(holes)
clusters = []
for i in range(len(holes)):
    if used[i]:
        continue
    ri, ci, ai, ni = holes[i]
    grp = [i]
    used[i] = True
    for j in range(i + 1, len(holes)):
        if used[j]:
            continue
        rj, cj, aj, nj = holes[j]
        if abs(abs(ai @ aj) - 1) > 0.02:
            continue
        d = cj - ci
        perp = np.linalg.norm(d - (d @ ai) * ai)
        if perp < 0.8 and abs(abs(ri - rj)) < 0.6:
            grp.append(j)
            used[j] = True
    clusters.append(grp)
for g in clusters:
    rads = [holes[i][0] for i in g]
    names = sorted(set(holes[i][3] for i in g))
    c = np.mean([holes[i][1] for i in g], axis=0)
    if len(names) >= 2 or max(rads) >= 4:
        print(f"  r={np.round(rads,1)} at ({c[0]:7.1f},{c[1]:7.1f},{c[2]:6.1f})  parts={names}")
with open(r'D:\MyProg\DOGBOT\analysis\parts.json', 'w', encoding='utf-8') as f:
    json.dump(report, f, ensure_ascii=False, indent=1)
print('\nsaved parts.json')
