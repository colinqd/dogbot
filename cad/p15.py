p = r'D:\MyProg\DOGBOT\analysis\shin_v5.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""G |= (proj >= 0) & (proj <= Lb) & (np.abs(per) <= RLOBE)""",
"""R2 = 4.0
G |= ((X - A[0]) ** 2 + (Y - A[1]) ** 2) <= R2 ** 2
rad = RLOBE + (R2 - RLOBE) * np.clip(proj / Lb, 0, 1)
G |= (proj >= 0) & (proj <= Lb) & (np.abs(per) <= rad)""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
