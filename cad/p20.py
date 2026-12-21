p = r'D:\MyProg\DOGBOT\cad\gen_shin6.py'
t = open(p, encoding='utf-8').read()
i0 = t.find("# slot cut last")
i1 = t.find("L += ['doc.EditRebuild3',")
new = """# lightening holes (circles cut cleanly, unlike polyline profiles)
lw = [(float((R.T @ (np.array([q[0], q[1], 0.0]) - t))[0]), float((R.T @ (np.array([q[0], q[1], 0.0]) - t))[1])) for q in (sa, sb)]
L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']
for (hx, hy) in lw:
    L.append('skm.CreateCircle %s,%s,%s,%s,%s,%s' % (fmt(hx / 1000), fmt(hy / 1000), Z1, fmt((hx + sr) / 1000), fmt(hy / 1000), Z1))
L += ['skm.AddToDB = False', 'skm.Insert3DSketch True',
      CUT % ('True', th * 1.5, th * 1.5),
      'L "lighten=" & (Not (fc Is Nothing))', 'Err.Clear']
"""
t = t[:i0] + new + t[i1:]
open(p, 'w', encoding='utf-8').write(t)
print('ok')
