p = r'D:\MyProg\DOGBOT\cad\gen_shin4.py'
t = open(p, encoding='utf-8').read()
t = t.replace("for loop in (loc_out, loc_slot):", "for loop in (loc_out,):")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
