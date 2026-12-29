"""离线预览：不进引擎，几秒钟出一张带基本明暗与材质底色的图。preview.py 数据目录 输出.png 相机x,y,z 看向x,y,z 视角 [宽x高]（UE 朝向，米）"""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, seal_audit as sa
from PIL import Image
COL=dict(Asphalt=(70,70,72),Concrete=(135,136,128),Tile=(205,196,182),Plaster=(214,211,203),Ground=(82,108,62),Paver=(160,152,140),Paint=(170,170,168),Metal=(150,154,158),Glow=(255,205,130),Window=(62,82,102),Shop=(190,150,90),Sign=(190,60,50),Leaf1=(76,116,48),Leaf2=(90,130,60),Water=(120,118,92),Glass=(84,114,142),Bark=(90,70,50))
D,out,c,f,fov=sys.argv[1:6]; w,h=[int(x) for x in(sys.argv[6] if len(sys.argv)>6 else "1500x640").split("x")]; c,f=[np.array([float(x) for x in y.split(",")]) for y in(c,f)]; f=f-c; f/=np.linalg.norm(f); r=np.cross([0,0,1],f); r/=np.linalg.norm(r); u=np.cross(f,r); k=w/2/np.tan(np.radians(float(fov)/2))
s=sa.Scene(D.rstrip("/")+"/",skip=("C_","Z_","H_")); X,Y=np.meshgrid(np.arange(w)+.5,np.arange(h)+.5); d=(f+r*((X.ravel()-w/2)/k)[:,None]-u*((Y.ravel()-h/2)/k)[:,None]).astype(float); d/=np.linalg.norm(d,axis=1)[:,None]
H=s.cast(2,np.c_[np.tile(c,(len(d),1)),d]); nm,mt,lc=s.who(H,True)[:3]; t=np.minimum(H["tb"],H["tf"]); P=(c+d*t[:,None]).reshape(h,w,3); n=np.cross(np.gradient(P,axis=1),np.gradient(P,axis=0)); n/=np.maximum(np.linalg.norm(n,axis=2),1e-9)[...,None]; n*=np.where((n*d.reshape(h,w,3)).sum(2)>0,-1,1)[...,None]
L=.5+.5*np.clip((n*np.array([.45,-.35,.82])).sum(2),0,1); C=np.array([COL.get(m,(176,200,220) if q=="天空" else (180,60,180)) for q,m in zip(nm,mt)],float); vc=np.ones((len(C),3))
for q in set(zip(nm,mt)):
    if q[0]=="天空": continue
    S=next(x for x in s.M[q[0]].S if x[0]==q[1]); j=np.flatnonzero((nm==q[0])&(mt==q[1])); v=S[4][S[5][lc[j].astype(int),0]].astype(float)/255; vc[j]=v[:,:3]
    if q[0] in s.I:                                                      # 实例染色：顶点 a=1 的面乘实例颜色
        a=v[:,3]>.99; vc[j[a]]*=np.vstack([A for _,_,A in s.inst])[H["inst"][j[a]],8:11]
C=(C*np.where(np.isin(mt,("Paint","Metal","Glow"))[:,None],vc**.6,vc)).reshape(h,w,3)*np.where((nm=="天空").reshape(h,w),1,L)[...,None]; Image.fromarray(C.clip(0,255).astype("u1")).save(out)
