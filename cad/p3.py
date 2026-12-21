import re
p = r'D:\MyProg\DOGBOT\analysis\outline_fix2.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""    if cb.startswith('B_SPLINE'):""", """    if cb.startswith('B_SPLINE'):
        return [p1, p2]  # chord approximation for fillets
    if cb.startswith('B_SPLINE'):""")
open(p, 'w', encoding='utf-8').write(t)
print('patched')
