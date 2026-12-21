p = r'D:\MyProg\DOGBOT\cad\gen_shin6.py'
t = open(p, encoding='utf-8').read()
slot_block = """# slot cut (from the bottom face, through)
L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
for i in range(len(slot_l)):
    p1 = slot_l[i]; p2 = slot_l[(i + 1) % len(slot_l)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z0, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z0))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('False', th * 1.5, th * 1.5),
      'L "slotcut=" & (Not (fc Is Nothing))', 'Err.Clear']
"""
assert slot_block in t
t = t.replace(slot_block, "")
anchor = """L += ['doc.EditRebuild3',"""
new_slot = """# slot cut last (from the bottom face, through)
L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
for i in range(len(slot_l)):
    p1 = slot_l[i]; p2 = slot_l[(i + 1) % len(slot_l)]
    if abs(p1[0] - p2[0]) < 1e-7 and abs(p1[1] - p2[1]) < 1e-7:
        continue
    L.append('skm.CreateLine %s,%s,%s,%s,%s,%s' % (fmt(p1[0] / 1000), fmt(p1[1] / 1000), Z0, fmt(p2[0] / 1000), fmt(p2[1] / 1000), Z0))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('False', th * 1.5, th * 1.5),
      'L "slotcut=" & (Not (fc Is Nothing))', 'Err.Clear']
"""
t = t.replace(anchor, new_slot + anchor, 1)
open(p, 'w', encoding='utf-8').write(t)
print('reordered')
