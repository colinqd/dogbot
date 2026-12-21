import json, numpy as np, sys
from PIL import Image, ImageDraw, ImageFont
import os
FP=r'C:\Windows\Fonts\msyh.ttc'
F=ImageFont.truetype(FP,14) if os.path.exists(FP) else ImageFont.load_default()
poly=np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly2.json')),float)
holes=[(11.8,-94.7,7.5),(40.1,-105.7,7.5),(45.9,-116.2,2.4),(1.9,-83.2,2.4),(-24.0,-72.0,2.4)]
W=H=900
lo=poly.min(0)-3; hi=poly.max(0)+3
sc=min(W/(hi[0]-lo[0]),H/(hi[1]-lo[1]))*0.9
ox=W/2-sc*(lo[0]+hi[0])/2; oy=H/2+sc*(lo[1]+hi[1])/2
def M(p): return (ox+p[0]*sc, oy-p[1]*sc)
img=Image.new('RGB',(W,H),(12,12,16)); dr=ImageDraw.Draw(img)
dr.line([M(p) for p in poly]+[M(poly[0])],fill=(120,200,255),width=2)
for i,(x,y,r) in enumerate(holes):
    c=M((x,y)); rr=r*sc
    dr.ellipse([c[0]-rr,c[1]-rr,c[0]+rr,c[1]+rr],outline=(255,180,80),width=2)
    dr.text((c[0]+rr+3,c[1]-6),'%d'%(i+1),fill=(255,220,140),font=F)
dr.text((10,10),'shin silhouette + holes (world coords)',fill=(230,230,230),font=F)
img.save(r'D:\MyProg\DOGBOT\analysis\shin_holes.png')
print('ok')
