import re
p = r'D:\MyProg\DOGBOT\cad\狐狸_V2\双舵机髋部_V2.SLDASM'
d = open(p,'rb').read()
# UTF-16LE strings
s16 = d.decode('utf-16-le', errors='ignore')
names = sorted(set(re.findall(r'[\u4e00-\u9fffA-Za-z0-9_\-\.]{3,60}\.SLDPRT', s16)))
print('utf16 refs:', names)
s8 = d.decode('latin-1', errors='ignore')
names8 = sorted(set(re.findall(r'[A-Za-z0-9_\-]{3,40}\.SLDPRT', s8)))
print('ascii refs:', names8[:30])
print('asm size', len(d))
