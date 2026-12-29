import struct,numpy as np,collections
b=open("SpeedAwakening/Content/Data/city_mesh.bin","rb").read(); o=8; R=[]
for _ in range(struct.unpack_from("<i",b,4)[0]):
    n=b[o:o+48].split(b"\0")[0].decode(); c,nn,ns=struct.unpack_from("<iii",b,o+48); o+=60; tr=nv_=deg=dup=0
    for _ in range(ns):
        nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; V=np.frombuffer(b,"<f4",nv*3,o).reshape(-1,3); F=np.frombuffer(b,"<i4",nt*3,o+nv*36).reshape(-1,3); o+=nv*36+nt*12
        t=V[F]; a=np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1); deg+=int((a<1e-2).sum())
        q=np.round(t,1); k=np.lexsort(q.transpose(2,0,1).reshape(3,-1)) if 0 else None
        idx=np.sort(np.unique(q.reshape(-1,3),axis=0,return_inverse=True)[1].reshape(-1,3),1); dup+=nt-len(np.unique(idx,axis=0)); tr+=nt; nv_+=nv
    R.append((n,c,nn,tr,nv_,deg,dup))
g=collections.defaultdict(lambda:[0,0,0,0,0,0])
import re
for n,c,nn,t,v,d,u in R:
    k=re.sub(r"[\d_]+$","",n); x=g[k]; x[0]+=1; x[1]+=t; x[2]+=v; x[3]+=d; x[4]+=u; x[5]=max(x[5],nn)
for k,x in sorted(g.items(),key=lambda q:-q[1][1])[:60]: print(k,"件%d 三角%d 顶点%d 退化%d 重复%d nan%d"%tuple(x))
print("合计",sum(r[3] for r in R),sum(r[5] for r in R),sum(r[6] for r in R))
