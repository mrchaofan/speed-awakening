"""静态检查：各环线行车空间（路面上 0.25～1.9 m、中线两侧 1.25 m（车身宽）内）是否有碰撞体侵入；路面是否缺失或有台阶。"""
import numpy as np,struct,sys; from scipy.spatial import cKDTree
D="SpeedAwakening/Content/Data/"; b=open(D+"city_mesh.bin","rb").read(); o=8; T=[]; nm=[]
for _ in range(struct.unpack_from("<i",b,4)[0]):
    n=b[o:o+48].split(b"\0")[0].decode(); col,_n,ns=struct.unpack_from("<iii",b,o+48); o+=60
    for _ in range(ns):
        nv,nt=struct.unpack_from("<ii",b,o+48); o+=56
        if col: V=np.frombuffer(b,"<f4",nv*3,o).reshape(-1,3)/100; F=np.frombuffer(b,"<i4",nt*3,o+nv*36).reshape(-1,3); T.append(V[F]); nm+=[n]*nt
        o+=nv*36+nt*12
T=np.vstack(T).astype(float); nm=np.array(nm); cen=T.mean(1); rad=np.linalg.norm(T-cen[:,None],axis=2).max(1)
for r in map(int,sys.argv[1:] or(1,3,7,9,10)):
    R=np.frombuffer(open(D+f"route{r}.bin","rb").read(),"<f4",-1,8).reshape(-1,5).astype(float); P=R[:,:3]/100; W=R[:,3]/100; n=len(P); q=np.linspace(0,1,3)[:-1]; P2=np.vstack([P*(1-t)+np.roll(P,-1,0)*t for t in q]); S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; id2=np.tile(np.arange(n),2); tn=np.roll(P,-1,0)-P; tn/=np.linalg.norm(tn[:,:2],axis=1)[:,None]; kt=cKDTree(P2)
    d,_=kt.query(cen,distance_upper_bound=60); m=(d<rad+9); t=T[m]; na=nm[m]; hit={}; surf=np.full(n,-1e9)
    for tri,a in zip(t,na):
        L=max(np.linalg.norm(tri[1]-tri[0]),np.linalg.norm(tri[2]-tri[0]),np.linalg.norm(tri[2]-tri[1])); k=min(int(L/.6)+2,60); u,v=np.meshgrid(np.linspace(0,1,k),np.linspace(0,1,k)); ok=u+v<=1.0001; p=tri[0]+u[ok][:,None]*(tri[1]-tri[0])+v[ok][:,None]*(tri[2]-tri[0]); dd,ii=kt.query(p,distance_upper_bound=9); g=np.isfinite(dd)
        if not g.any(): continue
        p=p[g]; i=id2[ii[g]]; e=p-P[i]; lat=abs(e[:,0]*-tn[i,1]+e[:,1]*tn[i,0]); al=e[:,0]*tn[i,0]+e[:,1]*tn[i,1]; h=e[:,2]-al*tn[i,2]
        for j,hh in zip(i[(lat<1.25)&(h>.25)&(h<1.9)],h[(lat<1.25)&(h>.25)&(h<1.9)]): hit.setdefault((int(S[j]//12*12),a),[]).append(round(float(hh),2))
        g2=(lat<1.2)&(h<.25); np.maximum.at(surf,i[g2],h[g2])
    bad=[(int(S[i]),round(float(surf[i]),2)) for i in range(n) if surf[i]<-.25]; print("路线",r,"侵入",len(hit)); [print("  里程",k[0],k[1],"高",min(v),"~",max(v),"点",len(v),"位置",P[np.searchsorted(S,k[0])%n].round(0)*[1,-1,1]) for k,v in sorted(hit.items())[:25]]; print("  路面缺失/下陷",bad[:20])
