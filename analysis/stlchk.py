import struct, numpy as np
def read(p):
    d=open(p,'rb').read(); n=struct.unpack('<I',d[80:84])[0]
    a=np.frombuffer(d[84:84+n*50],dtype=np.uint8).reshape(n,50)
    return a[:,12:48].copy().view('<f4').astype(np.float64).reshape(n,3,3)
for p in (r'D:\MyProg\DOGBOT\cad\狐狸_原版\小腿骨.STL', r'D:\MyProg\DOGBOT\cad\狐狸_原版\大腿肌.STL'):
    tri=read(p); p3=tri.reshape(-1,3)
    v0,v1,v2=tri[:,0],tri[:,1],tri[:,2]
    vol=abs(np.einsum('ij,ij->i',v0,np.cross(v1,v2)).sum()/6)
    print(p.split('\\')[-1], 'tris',len(tri),'vol %.0f mm3'%vol)
    print('   bbox', np.round(p3.min(0),2), np.round(p3.max(0),2))
