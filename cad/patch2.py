import re
p = r'D:\MyProg\DOGBOT\cad\gen_v3c.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""JOBS.append(dict(file='大腿肌_V3', z0=14.6, z1=20.1, T=T,
                 bodies=[to_local(stadium(C, Q, 4.5), T)],
                 holes=hloc([(C[0], C[1], 3.6), (Q[0], Q[1], 5.0)], T)))""",
"""def circle(c, r, n=36):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([c[0] + r * np.cos(t), c[1] + r * np.sin(t)])
JOBS.append(dict(file='大腿肌_V3', z0=14.6, z1=20.1, T=T,
                 bodies=[to_local(stadium(C, Q, 4.5), T), to_local(circle(C, 8.5), T), to_local(circle(Q, 8.5), T)],
                 holes=hloc([(C[0], C[1], 3.6), (Q[0], Q[1], 5.0)], T)))""")
open(p, 'w', encoding='utf-8').write(t)
print('patched')
