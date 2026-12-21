p = r'D:\MyProg\DOGBOT\cad\gen_shin4.py'
t = open(p, encoding='utf-8').read()
import re
# remove the slot cut block
start = t.find("L += ['skm.Insert3DSketch True', 'skm.AddToDB = True']")
end = t.find("'Err.Clear', 'doc.EditRebuild3',")
if start > 0 and end > start:
    t = t[:start] + t[end:]
open(p, 'w', encoding='utf-8').write(t)
print('removed cut block')
