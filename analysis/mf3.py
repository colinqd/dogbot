import zipfile, re
p = r'D:\MyProg\DOGBOT\cad\狐狸_V2\狗腿.3mf'
z = zipfile.ZipFile(p)
print(z.namelist()[:20])
for n in z.namelist():
    if n.endswith('.model'):
        d = z.read(n).decode('utf-8', errors='ignore')
        print('---', n, len(d))
        objs = re.findall(r'<object[^>]*name="([^"]*)"', d)
        print('objects:', objs)
        print('meshes:', len(re.findall(r'<mesh>', d)))
