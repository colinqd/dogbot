p = r'D:\MyProg\DOGBOT\cad\gen_shin5.py'
t = open(p, encoding='utf-8').read()
t = t.replace("shin_poly4.json", "shin_poly5.json")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
