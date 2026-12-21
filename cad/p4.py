import re
p = r'D:\MyProg\DOGBOT\analysis\labeled.py'
t = open(p, encoding='utf-8').read()
if 'FONT =' not in t:
    t = t.replace("from PIL import Image, ImageDraw, ImageFont",
                  "from PIL import Image, ImageDraw, ImageFont\nimport os\n_fp = r'C:\\Windows\\Fonts\\msyh.ttc'\nFONT = ImageFont.truetype(_fp, 15) if os.path.exists(_fp) else ImageFont.load_default()\nFS = ImageFont.truetype(_fp, 13) if os.path.exists(_fp) else ImageFont.load_default()")
    t = re.sub(r"dr\.text\((\([^\)]*\), [^,]+), fill=(\([0-9]+, [0-9]+, [0-9]+\)|\([a-z_]+, [a-z_]+, [a-z_]+\))\)",
               r"dr.text(\1, fill=\2, font=FS)", t)
open(p, 'w', encoding='utf-8').write(t)
print('patched')
