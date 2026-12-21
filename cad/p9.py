p = r'D:\MyProg\DOGBOT\cad\gen_asm.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""     'If asm Is Nothing Then WScript.Quit 1',
     'Set md = asm',""",
"""     'If asm Is Nothing Then WScript.Quit 1',
     'Dim aerr : aerr = 0',
     'sw.ActivateDoc3 asm.GetTitle(), False, 0, aerr',
     'L "activated err=" & aerr',
     'Set md = asm',""")
t = t.replace("""    L.append('Set cmp = asm.AddComponent5("%s", 0, "", False, "")' % FILE[nm])""",
"""    L.append('Set cmp = asm.AddComponent5("%s", CLng(0), "", False, "")' % FILE[nm])
    L.append('L "  raw err=" & Err.Number & " " & Err.Description')
    L.append('Err.Clear')""")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
