p = r'D:\MyProg\DOGBOT\cad\gen_asm.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""    L.append('Set cmp = asm.AddComponent5("%s", 0, "", False, "", 0, 0, 0)' % FILE[nm])""",
"""    L.append('Set cmp = asm.AddComponent5("%s", 0, "", False, "")' % FILE[nm])""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
