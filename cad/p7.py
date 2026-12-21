p = r'D:\MyProg\DOGBOT\cad\gen_asm.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""def local_of(part, world_xy):
    T = parts[part][1]""",
"""ALIAS = {'小腿骨_V2': '小腿骨', '大腿肌_V3': '大腿肌'}
def local_of(part, world_xy):
    T = parts[ALIAS.get(part, part)][1]""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
