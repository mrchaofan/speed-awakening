"""护栏拆段：从 city_mesh.bin 的 W_guard*/W_jguard 反推骨架（路缘线、朝外方向、高程），
重写成约 60 m 一块的网格 {原名}_c{k}，并写 Content/Data/guards.bin 供运行时逐段（约 2.5 m）断开。外形由同一截面生成，与原网格逐点核对。
格式 SAGD, 块数; 每块 名[32], 段数; 每段 行数, 每行 E.x E.y D.x D.y Ze（厘米）。已拆过则直接退出。"""
import sys,struct
import numpy as np
from scipy.spatial import cKDTree
D_="SpeedAwakening/Content/Data/"; b=open(D_+"city_mesh.bin","rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; R=[]
PR=np.array([(0,-.1),(0,.5),(.06,.58),(.29,.58),(.35,.5),(.35,-1.2)])*100; SEG,CH=250.,6000.
for _ in range(n):
    s=o; nm=b[o:o+48].split(b"\0")[0].decode(); fl=b[o+48:o+56]; ns=struct.unpack_from("<i",b,o+56)[0]; o+=60; S={}
    for _ in range(ns):
        mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; g=lambda t,k,off:np.frombuffer(b,t,nv*k,o+off).reshape(-1,k); S[mt]=(g("<f4",3,0),g("<f4",3,12*nv),g("<f4",2,24*nv),g("u1",4,32*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3)); o+=36*nv+12*nt
    R.append((nm,b[s:o],S,fl))
if any("_c" in r[0] and "guard" in r[0] for r in R): sys.exit("护栏已拆过")
def runs(P,F):
    L=[]; f=o=0
    while o<len(P): m=sorted(F[f]-o)[2]-1; L.append((o,m,f)); f+=2*(m-1); o+=2*m
    for i in range(0,len(L),12):
        assert len({m for _,m,_ in L[i:i+12]})==1; o,m,f=L[i]; o3=L[i+3][0]; r0,r3=P[o:o+m].astype(float),P[o3:o3+m].astype(float); c=(r0+r3)/2; d=(r0-r3)/10
        yield np.c_[c[:,:2]-d[:,:2]*17,d[:,:2],c[:,2]-80],bool(F[f][0]!=o)
def strip(A,B,flip):
    n=len(A); i=np.arange(n-1); F=np.vstack([np.c_[i,i+1,n+i+1],np.c_[i,n+i+1,n+i]]); F=F[:,::-1] if flip else F; V=np.vstack([A,B]); t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); N=np.zeros_like(V); [np.add.at(N,F[:,k],fn) for k in range(3)]; return V,N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]
pt=lambda r,a,h:np.c_[r[:,:2]+r[:,2:4]*a,r[:,4]+h]
class Out:
    def __init__(s): s.d={"Concrete":[],"Metal":[]}; s.k={"Concrete":0,"Metal":0}
    def add(s,m,V,N,F,c): s.d[m].append((V,N,F+s.k[m],np.tile(c,(len(V),1)))); s.k[m]+=len(V)
    def raw(s,nm,fl):
        q=struct.pack("<48s",nm.encode())+fl+struct.pack("<i",2)
        for m,L in s.d.items(): V,N,F,C=[np.vstack([l[i] for l in L]) for i in range(4)]; q+=struct.pack("<48sii",m.encode(),len(V),len(F))+V.astype("<f4").tobytes()+N.astype("<f4").tobytes()+np.zeros((len(V),2),"<f4").tobytes()+C.astype("u1").tobytes()+F.astype("<i4").tobytes()
        return q
new=[]; G=[]; err=[]; keep=[]; ang=[]
for nm,raw,S,fl in R:
    if "guard" not in nm: keep.append(raw); continue
    MP,MN,MU,MC,MF=S["Metal"]; CP,CN,CU,CC,CF=S["Concrete"]; k=0; allC=[]; allN=[]; sgm=None
    for r,fw in runs(MP,MF):
        a=np.r_[0,np.cumsum(np.linalg.norm(np.diff(np.c_[r[:,:2],r[:,4]],axis=0),axis=1))]; ok=np.r_[True,np.diff(a)>1e-3]; r=r[ok]; a=a[ok]; L=a[-1]; ns=max(1,round(L/SEG)); cu=np.linspace(0,L,ns+1)
        t=np.unique(np.r_[a,cu]); t=t[np.r_[True,np.diff(t)>.5]]; cu=t[[abs(t-c).argmin() for c in cu]]; q=np.c_[[np.interp(t,a,r[:,j]) for j in range(5)]].T
        nc=max(1,round(L/CH)); ce=[int(round(x)) for x in np.linspace(0,ns,nc+1)]
        # 画面网格的环：只取原网格环位置 a + 60 m 块边界（gen_city 已按弦高 2.5 cm 抽稀过，每 2.5 m 加环只是把直线段再切成直段，白白多出 5 倍环）；
        # 骨架行 q（含 2.5 m 段边界）仍完整写进 guards.bin 供碰撞墙与逐段断开用
        cu_b=cu[ce]; tm=np.unique(np.r_[a,cu_b]); tm=tm[np.r_[True,np.diff(tm)>.5]]; cu_m=tm[[abs(tm-c).argmin() for c in cu_b]]
        qm=np.c_[[np.interp(tm,a,r[:,j]) for j in range(5)]].T
        # 法线朝向由原网格定：第一条钢管带的第一个面
        fl_=None; st=[]
        ring=[(17+5*np.cos(x),80+5*np.sin(x)) for x in np.arange(6)*np.pi/3]; ring2=[(x,h+22) for x,h in ring]; LV=[("Concrete",PR[i],PR[i+1],0) for i in range(5)]+[("Metal",g[i],g[(i+1)%6],1) for g in(ring,ring2) for i in range(6)]
        z=np.array([0,0,1.]); ux=pt(qm,0,0)
        for m,u,v,inv in LV:
            A,B=pt(qm,*u),pt(qm,*v); V,N=strip(A,B,False); st.append([m,V,N,inv])
        # 外形朝向：钢管法线必须离开管心，底座内侧面法线必须朝路面（-D）
        for si,s_ in enumerate(st):
            m,V,N,inv=s_; h=len(qm); w=V-np.vstack([pt(qm,17,80 if si<11 else 102)]*2) if m=="Metal" else V-np.vstack([pt(qm,17.5,20)]*2); s_[3]=(N*w).sum()<0
            if s_[3]: s_[2]=-N
        for i in range(nc):
            if ce[i]==ce[i+1]: continue
            u=Out(); i0,i1=[int(np.flatnonzero(tm==cu_m[c])[0]) for c in(i,i+1)]; h=len(qm); m_=i1-i0+1; j=np.arange(m_-1); F0=np.vstack([np.c_[j,j+1,m_+j+1],np.c_[j,m_+j+1,m_+j]])
            for m,V,N,inv in st: ix=np.r_[i0:i1+1,h+i0:h+i1+1]; u.add(m,V[ix],N[ix],F0[:,::-1] if inv else F0,CC[0] if m=="Concrete" else MC[0])
            for e,sg in((0,-1),(m_-1,1)):
                if (e==0 and ce[i]==0) or (e and ce[i+1]==ns):
                    x=np.array([pt(qm[i0+e:i0+e+1],*p)[0] for p in PR]); f=np.array([[0,1,4],[0,4,5],[1,2,3],[1,3,4]]); tn=ux[min(i0+e+1,h-1)]-ux[max(i0+e-1,0)]; tn=tn/np.linalg.norm(tn)*sg; f=f if np.cross(x[1]-x[0],x[4]-x[0])@tn>0 else f[:,::-1]; u.add("Concrete",x,np.tile(tn,(6,1)),f,CC[0])
            name=f"{nm}_c{k}"; k+=1; new.append(u.raw(name,fl)); G.append((name,[q[int(np.flatnonzero(t==cu[c])[0]):int(np.flatnonzero(t==cu[c+1])[0])+1] for c in range(ce[i],ce[i+1])])); allC.append(np.vstack([l[0] for l in u.d["Concrete"]])); allN.append(np.vstack([l[1] for l in u.d["Concrete"]]))
    d,ii=cKDTree(np.vstack(allC)).query(CP); err.append((round(d.max(),2),round((d>1).mean(),4),nm)); ang.append((np.einsum('ij,ij->i',np.vstack(allN)[ii],CN)<0).mean())
    # 面朝向与原网格一致性
print("最大误差 cm",sorted(err)[-3:],"法线反向比例",max(ang)); assert sorted(err)[-1][0]<4
# 绕序核对：引擎可见面 = -cross，与原网格相同规则 → 新网格 cross·N 与原网格同号
def sgn(raw):
    ns=struct.unpack_from("<i",raw,56)[0]; o=60; r=[]
    for _ in range(ns): nv,nt=struct.unpack_from("<ii",raw,o+48); o+=56; V=np.frombuffer(raw,"<f4",nv*3,o).reshape(-1,3).astype(float); N=np.frombuffer(raw,"<f4",nv*3,o+12*nv).reshape(-1,3); F=np.frombuffer(raw,"<i4",nt*3,o+36*nv).reshape(-1,3); r.append(float((np.einsum('ij,ij->i',np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]),N[F[:,0]])>0).mean())); o+=36*nv+12*nt
    return r
print("绕序 原",sgn([r[1] for r in R if r[0]=="W_guard1"][0]),"新",sgn(new[0]),"块",len(new),"段",sum(len(s) for _,s in G))
if "-n" in sys.argv: sys.exit()
FLIP=sgn([r[1] for r in R if r[0]=="W_guard1"][0])[0]<.5
def flip(raw):
    q=bytearray(raw); o=60
    for _ in range(2):
        nv,nt=struct.unpack_from("<ii",q,o+48); o+=56; F=np.frombuffer(q,"<i4",nt*3,o+36*nv).reshape(-1,3); F[:]=F[:,::-1].copy(); o+=36*nv+12*nt
    return bytes(q)
if FLIP!=(sgn(new[0])[0]<.5): new=[flip(x) for x in new]
print("写入后绕序",sgn(new[0]))
open(D_+"city_mesh.bin","wb").write(struct.pack("<4si",b"SAM1",len(keep)+len(new))+b"".join(keep)+b"".join(new))
with open(D_+"guards.bin","wb") as f:
    f.write(struct.pack("<4si",b"SAGD",len(G)))
    for nm,L in G:
        f.write(struct.pack("<32si",nm.encode(),len(L)))
        for q in L: f.write(struct.pack("<i",len(q))+q.astype("<f4").tobytes())
