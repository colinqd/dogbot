p = r'D:\MyProg\DOGBOT\cad\gen_shin6.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z0, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z0))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('False', th * 1.5, th * 1.5),
      'L "slotcut=" & (Not (fc Is Nothing))', 'Err.Clear']""",
"""    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z1, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z1))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('True', th * 1.5, th * 1.5),
      'L "slotcut=" & (Not (fc Is Nothing))', 'Err.Clear']""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
