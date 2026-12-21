import re
p = r'D:\MyProg\DOGBOT\cad\build_v2.vbs'
txt = open(p, encoding='utf-16').read()
txt = txt.replace('L "sketch segs=" & doc.SketchManager.ActiveSketch.GetSketchSegments().Count\r\n', '')
# move segment-count logging before closing the sketch
txt = txt.replace("skm.InsertSketch True\r\nSet fe", "L \"segs=\" & skm.ActiveSketch.GetSketchSegments().Count\r\nskm.InsertSketch True\r\nSet fe")
open(p, 'w', encoding='utf-16', newline='').write(txt)
print('patched')
