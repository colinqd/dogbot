p = r'D:\MyProg\DOGBOT\cad\gen_shin4.py'
t = open(p, encoding='utf-8').read()
# after the extrusion block, add: slot sketch + cut
t = t.replace("""      'Err.Clear', 'doc.EditRebuild3',
      'Set mp = doc.Extension.CreateMassProperty',""",
"""      'Err.Clear']
for i in range(len(loc_slot)):
    p1 = loc_slot[i]; p2 = loc_slot[(i + 1) % len(loc_slot)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z))
L += ['skm.Insert3DSketch True',
      'Set fc = fm.FeatureCut4(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, False, True, True, False, False, False, 0, 0, False)' % (th * 1.4, th * 1.4),
      'L "cut=" & (Not (fc Is Nothing)) & " err=" & Err.Number & " " & Err.Description',
      'Err.Clear', 'doc.EditRebuild3',
      'Set mp = doc.Extension.CreateMassProperty',""")
# insert slot sketch opening before the lines
t = t.replace("""for i in range(len(loc_slot)):""", """L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
for i in range(len(loc_slot)):""")
t = t.replace("""      'skm.Insert3DSketch True',
      'Set fc =""", """      'skm.AddToDB = False',
      'skm.Insert3DSketch True',
      'Set fc =""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
