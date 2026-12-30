"""公交车 T_car4 细分到 14 cm 以内 → stage3/export/_bus_d.bin，供撞击凹陷；外形与顶点色不变，之后跑 ue.sh bus"""
import os, struct, numpy as np
RT=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
b=open(RT+"/SpeedAwakening/Content/Data/city_mesh.bin","rb").read(); cnt=struct.unpack_from("<i",b,4)[0]; o=8; out=None
for _ in range(cnt):
    s=o; nm=b[o:o+48].split(b"\0")[0].decode(); c,na,ns=struct.unpack_from("<iii",b,o+48); o+=60; R=[]
    for _ in range(ns):
        mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; g=lambda t,k,f:np.frombuffer(b,t,nv*k,o+f).reshape(-1,k); R.append((mt,g("<f4",3,0),g("<f4",3,12*nv),g("<f4",2,24*nv),g("u1",4,32*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3))); o+=36*nv+12*nt
    if nm=="T_car4": out=(c,na,R); break
def split(V,F,lim=14.):
    """按边二分：同一条边两侧同时分，不会裂缝"""
    while 1:
        d=lambda a,b: np.linalg.norm(V[F[:,a],:3]-V[F[:,b],:3],axis=1); L=np.c_[d(0,1),d(1,2),d(2,0)]; k=L.argmax(1); go=L.max(1)>lim
        if not go.any(): return V,F
        G=F[go]; k=k[go]; r=np.arange(len(G)); a,e,c=G[r,k],G[r,(k+1)%3],G[r,(k+2)%3]; m=len(V)+r; V=np.vstack([V,(V[a]+V[e])/2]); F=np.vstack([F[~go],np.c_[a,m,c],np.c_[m,e,c]])
c,na,R=out; w=struct.pack("<48siii",b"T_car4_d",c,na,len(R)); nt=0
for mt,P,Nn,UV,C,F in R:
    V,F=split(np.c_[P,Nn,UV,C.astype(float)].astype(float),F.copy()); q=V[:,3:6]; q/=np.maximum(np.linalg.norm(q,axis=1,keepdims=True),1e-9); nt+=len(F)
    w+=struct.pack("<48sii",(mt+"_d").encode(),len(V),len(F))+V[:,:3].astype("<f4").tobytes()+q.astype("<f4").tobytes()+V[:,6:8].astype("<f4").tobytes()+np.clip(V[:,8:].round(),0,255).astype("u1").tobytes()+F.astype("<i4").tobytes()
open(RT+"/stage3/export/_bus_d.bin","wb").write(b[:4]+struct.pack("<i",1)+w); print("三角",nt)
