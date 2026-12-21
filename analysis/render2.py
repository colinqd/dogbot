import struct, numpy as np
from PIL import Image, ImageDraw, ImageFont
import os
FP=r'C:\Windows\Fonts\msyh.ttc'
F=ImageFont.truetype(FP,15) if os.path.exists(FP) else ImageFont.load_default()
def read_stl(p):
    d=open(p,'rb').read(); n=struct.unpack('<I',d[80:84])[0]
    a=np.frombuffer(d[84:84+n*50],dtype=np.uint8).reshape(n,50)
    return a[:,12:48].copy().view('<f4').astype(np.float64).reshape(n,3,3)
files=[('小腿骨_V2',r'D:\MyProg\DOGBOT\cad\优化版\小腿骨_V2.STL'),
       ('大腿肌_V3',r'D:\MyProg\DOGBOT\cad\优化版\大腿肌_V3.STL')]
W=820; H=820
imgs=[]
for nm,f in files:
    tri=read_stl(f)
    v0,v1,v2=tri[:,0],tri[:,1],tri[:,2]
    vol=abs(np.einsum('ij,ij->i',v0,np.cross(v1,v2)).sum()/6)
    print('%-8s tris=%5d vol=%8.1f mm3 (%.2f cm3, %.1f g)'%(nm,len(tri),vol,vol/1000,vol/1000*1.24))
    pts=tri.reshape(-1,3); lo,hi=pts.min(0),pts.max(0)
    sc=min(W/(hi[0]-lo[0]),H/(hi[1]-lo[1]))*0.82
    ox=(W-sc*(hi[0]-lo[0]))/2-lo[0]*sc; oy=(H+sc*(hi[1]-lo[1]))/2+lo[1]*sc
    img=Image.new('RGB',(W,H),(13,13,17)); dr=ImageDraw.Draw(img)
    light=np.array([0.3,0.45,0.84]); light/=np.linalg.norm(light)
    for i in np.argsort(-tri[:,:,2].mean(1)):
        t=tri[i]; nn=np.cross(t[1]-t[0],t[2]-t[0]); L=np.linalg.norm(nn)
        if L<1e-12: continue
        nn/=L; sh=0.30+0.70*max(0.0,abs(nn@light))
        c=tuple(int(min(255,v*sh)) for v in (110,205,240))
        dr.polygon([(ox+p[0]*sc,oy-p[1]*sc) for p in t],fill=c)
    dr.text((14,14),'%s   %.2f cm3  %.1f g'%(nm,vol/1000,vol/1000*1.24),fill=(240,240,240),font=F)
    imgs.append(img)
combo=Image.new('RGB',(W*2,H)); combo.paste(imgs[0],(0,0)); combo.paste(imgs[1],(W,0))
combo.save(r'D:\MyProg\DOGBOT\analysis\v2_parts_final.png')
print('saved')
