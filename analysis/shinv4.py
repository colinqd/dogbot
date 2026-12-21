import json, numpy as np, os
from PIL import Image, ImageDraw, ImageFont
FP=r'C:\Windows\Fonts\msyh.ttc'
F=ImageFont.truetype(FP,14) if os.path.exists(FP) else ImageFont.load_default()
p=np.array(json.load(open(r'D:\MyProg\DOGBOT\cad\shin_poly4.json')),float)
print('bbox', np.round(p.min(0),2), np.round(p.max(0),2), 'pts', len(p))
W=H=800
lo=p.min(0)-4; hi=p.max(0)+4
sc=min(W/(hi[0]-lo[0]),H/(hi[1]-lo[1]))*0.9
ox=W/2-sc*(lo[0]+hi[0])/2; oy=H/2+sc*(lo[1]+hi[1])/2
M=lambda q:(ox+q[0]*sc, oy-q[1]*sc)
img=Image.new('RGB',(W,H),(12,12,16)); dr=ImageDraw.Draw(img)
dr.line([M(q) for q in p]+[M(p[0])],fill=(120,200,255),width=2)
for c,r,col in (((11.8,-94.7),7.5,(255,180,80)),((40.1,-105.7),7.5,(255,180,80)),
                ((45.9,-116.2),2.4,(120,255,160)),((1.9,-83.2),2.4,(120,255,160)),((-24,-72),2.4,(120,255,160))):
    x,y=M(c); rr=r*sc
    dr.ellipse([x-rr,y-rr,x+rr,y+rr],outline=col,width=2)
dr.text((10,10),'shin outline v4 (outer bounds only)',fill=(230,230,230),font=F)
img.save(r'D:\MyProg\DOGBOT\analysis\shin_v4.png')
print('saved')
