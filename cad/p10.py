p = r'D:\MyProg\DOGBOT\analysis\shin_v4.py'
t = open(p, encoding='utf-8').read()
t = t.replace("allp = np.vstack([l[:, :2] for l in loops] + [[h[0], h[1]] for h in holes])",
              "allp = np.vstack([l[:, :2] for l in loops] + [[h[0], h[1]] for h in holes]\n                 + [Q[None, :] + RLOBE + 2, Q[None, :] - RLOBE - 2, HORN[None, :]])")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
