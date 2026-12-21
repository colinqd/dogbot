p = r'D:\MyProg\DOGBOT\analysis\slot_guide.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""        dr.polygon([p, np.array(p) + v * 13 + n * 5, np.array(p) + v * 13 - n * 5], fill=col)""",
"""        tip = (float(p[0] + v[0] * 13), float(p[1] + v[1] * 13))
        l = (float(tip[0] + n[0] * 5), float(tip[1] + n[1] * 5))
        r = (float(tip[0] - n[0] * 5), float(tip[1] - n[1] * 5))
        dr.polygon([(float(p[0]), float(p[1])), l, r], fill=col)""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
