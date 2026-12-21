p = r'D:\MyProg\DOGBOT\cad\gen_shin4.py'
t = open(p, encoding='utf-8').read()
t = t.replace("'Set fc = fm.FeatureCut4(True, False, False, 0, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, False, True, True, False, False, False, 0, 0, False)' % (th * 1.4, th * 1.4)",
"'Set fc = fm.FeatureCut(False, False, False, 1, 0, %.5f, %.5f, False, False, False, False, 0, 0, False, False, False, False, False, True, True)' % (th * 1.4, th * 1.4)")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
