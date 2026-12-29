"""街具刚体：由 city_mesh.bin 里的街具网格算凸包，写 Content/Data/props.bin；并把桌凳、果筐拆成单件网格追加进 city_mesh.bin（可重复执行）。
格式 SAPR, 构件数; 每构件 名[32], 类别(0 自由 1 锚固可断 2 固定), 断裂能J, 单件数; 每单件 网格名[32], 质量kg, 偏移f3, 凸包数; 每凸包 顶点数, 顶点f3（厘米）。
三角形数据只拆分不改动：拆件合起来与原网格逐三角相同。"""
import sys,struct; sys.path[:0]=["stage3/scripts"]
import numpy as np
from scipy.spatial import ConvexHull
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from collision_hulls import simple
D="SpeedAwakening/Content/Data/"
# 名: 类别, 断裂能 J, 质量 kg。断裂能为估算：螺栓/埋置件折断所需能量
SPEC={"F_post":(1,3200,24),"F_chevron":(1,900,14),"F_bin":(0,0,30),"F_cabinet":(1,3500,85),"F_planter":(0,0,310),"F_bike":(0,0,17),"F_scoot":(0,0,98),"F_bulbs":(1,350,14),"F_lamp":(1,38000,170),"F_pole":(1,90000,620),"V_tree0":(2,0,900),"V_tree1":(2,0,3000),"V_tree2":(1,70000,260),"M_col":(2,0,9e4),"T_car4":(2,0,11000)}
SPEC.update({f"F_ad{i}":(1,14000,240) for i in range(4)}); SPEC.update({f"F_guide{i}":(1,60000,520) for i in range(4)}); SPEC.update({f"F_board{i}":(2,0,6000) for i in range(8)}); SPEC.update({f"F_bus{i}":(1,45000,700) for i in range(4)})
b=open(D+"city_mesh.bin","rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; R=[]
for _ in range(n):
    s=o; nm=b[o:o+48].split(b"\0")[0].decode(); c,na,ns=struct.unpack_from("<iii",b,o+48); o+=60; S=[]
    for _ in range(ns):
        mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; g=lambda t,k,off:np.frombuffer(b,t,nv*k,o+off).reshape(-1,k); S.append((mt,g("<f4",3,0),g("<f4",3,12*nv),g("<f4",2,24*nv),g("u1",4,32*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3))); o+=36*nv+12*nt
    if "__" not in nm: R.append((nm,b[s:o],S))
M={r[0]:r[2] for r in R}
def comps(S,skip=("Leaf1","Leaf2","Ped","Human","Ground")):
    out=[]
    for mt,V,N,U,C,F in S:
        if mt in skip or not len(F): continue
        q,iv=np.unique(np.round(V,1),axis=0,return_inverse=True); f=iv.ravel()[F]; k,l=connected_components(coo_matrix((np.ones(len(f)*2),(np.r_[f[:,0],f[:,1]],np.r_[f[:,1],f[:,2]])),shape=(len(q),)*2),directed=False)
        out+=[q[l==i].astype(float) for i in np.unique(l[f[:,0]])]
    return out
def vol(P):
    try: return ConvexHull(P).volume
    except Exception:
        return ConvexHull(np.vstack([P+d for d in np.array([[x,y,z] for x in(-1,1) for y in(-1,1) for z in(-1,1)])*.8])).volume
def hulls(L,cap=10,small=18):
    """L 为构件各连通块（厘米）；小块并入相邻大块，直到剩 cap 个，每次选填充空气最少的一对"""
    L=[P for P in L if np.ptp(P,axis=0).max()>small] or L; E=[(P,vol(P)) for P in L]
    # 完全落在别的凸包内的去掉
    keep=[]
    for i,(P,v) in enumerate(E):
        ins=False
        for j,(Q,w) in enumerate(E):
            if i!=j and w>v:
                try: e=ConvexHull(Q).equations; ins|=bool(((P@e[:,:3].T+e[:,3])<.5).all())
                except Exception: pass
        if not ins: keep.append((P,v))
    E=keep
    while len(E)>1:
        best=(1e18,0,0,None,0)
        for i in range(len(E)):
            for j in range(i+1,len(E)): Q=np.vstack([E[i][0],E[j][0]]); w=vol(Q); d=w-E[i][1]-E[j][1]; best=min(best,(d,i,j,Q,w),key=lambda t:t[0])
        d,i,j,Q,w=best
        if len(E)<=cap and d>.12*(E[i][1]+E[j][1]): break
        E=[e for k,e in enumerate(E) if k not in(i,j)]+[(Q[ConvexHull(Q).vertices] if len(Q)>40 else Q,w)]
    H=[]
    for P,_ in E:
        t=np.ptp(P,axis=0)
        if t.min()<2.4: a=t.argmin(); e=np.eye(3)[a]*(2.4-t[a])/2; P=np.vstack([P-e,P+e])                 # 薄片至少 2.4 cm 厚，物理求解才稳
        S=simple(P/100,24)*100; H.append(S[ConvexHull(S).vertices])
    return H
def pack(nm,S): return struct.pack("<48siii",nm.encode(),0,0,len(S))+b"".join(struct.pack("<48sii",mt.encode(),len(V),len(F))+V.astype("<f4").tobytes()+N.astype("<f4").tobytes()+U.astype("<f4").tobytes()+C.tobytes()+F.astype("<i4").tobytes() for mt,V,N,U,C,F in S)
def cut(S,lab,k,off):
    out=[]
    for (mt,V,N,U,C,F),l in zip(S,lab):
        f=F[l==k]
        if len(f): u,iv=np.unique(f,return_inverse=True); out.append((mt,V[u]-np.float32(off),N[u],U[u],C[u],iv.reshape(-1,3)))
    return out
new=[]; P=[]
def split(nm,assign,offs,mass,kind=0,E=0):
    """assign: 三角形重心(厘米)->单件号"""
    S=M[nm]; lab=[assign(V[F].mean(1)) for mt,V,N,U,C,F in S]; assert sum((l>=0).sum() for l in lab)==sum(len(s[5]) for s in S); sub=[]
    for k,(of,ms) in enumerate(zip(offs,mass)):
        T=cut(S,lab,k,of); assert T; q=f"{nm}__{k}"; new.append((q,pack(q,T))); C=comps(T)
        if k==0 and nm.startswith("F_table"): H=hulls([p for p in C if np.ptp(p[:,2])<9 and np.ptp(p[:,0])>90]+[p for p in C if np.ptp(p[:,2])>60],5)        # 桌面与四条腿
        else: H=[simple(np.vstack(C)/100,24)*100]
        sub.append((q,ms,of,H))
    assert sum(len(t[5]) for q,_ in new if q.startswith(nm+"__") for t in [] )==0; P.append((nm,kind,E,sub))
for tk in(0,1):
    a=np.arange(5)*1.2566; c=np.c_[80*np.cos(a),-80*np.sin(a)]
    def asg(X,c=c): d=np.linalg.norm(X[:,None,:2]-c[None],axis=2); j=d.argmin(1); return np.where((d.min(1)<19)&(X[:,2]<43),j+1,0)
    split(f"F_table{tk}",asg,[(0,0,0)]+[(x,y,0) for x,y in c],[26 if tk==0 else 19]+[1.4]*5)
cx=np.array([(-56,0),(0,0),(56,0),(-56,33),(2,33)],float)
def asg(X): 
    up=(X[:,2]>33.5)|((X[:,2]>32.5)&(abs(X[:,1])<18.5)&(X[:,0]<28)); L=np.where(X[:,0]<-28,0,np.where(X[:,0]<28,1,2)); return np.where((L<2)&up,L+3,L)
split("F_goods",asg,[(x,0,z) for x,z in cx],[11,9,12,8,8])
for nm,(kd,E,ms) in SPEC.items():
    if nm not in M: print("缺",nm); continue
    S=M[nm]; C=comps(S)
    if nm.startswith("V_tree"): C=[p for p in C if p[:,2].min()<-40]                                      # 只取树干
    if nm=="T_car4":
        V=np.vstack([s[1] for s in S]).astype(float); H=[]
        for x0,x1 in zip(np.linspace(-545,545,6)[:-1],np.linspace(-545,545,6)[1:]): Q=V[(V[:,0]>=x0-25)&(V[:,0]<=x1+25)]; Q=np.where(Q[:,2:]<22,np.c_[Q[:,:2],np.full(len(Q),22.)],Q); H.append(simple(Q/100,28)*100)
    else: H=hulls(C,14 if nm.startswith(("F_bus","F_scoot")) else 10,18 if nm!="F_bulbs" else 200)
    P.append((nm,kd,E,[(nm,ms,(0,0,0),H)]))
for nm,k,E,sub in P: print(f"{nm:10s} 类{k} 能{E:6d} 单件{len(sub)} 凸包{[len(s[3]) for s in sub]} 尺寸 {np.round(np.ptp(np.vstack(sub[0][3][0:]),axis=0)).astype(int)} 底 {min(h[:,2].min() for h in sub[0][3]):.0f}")
with open(D+"props.bin","wb") as f:
    f.write(struct.pack("<4si",b"SAPR",len(P)))
    for nm,k,E,sub in P:
        f.write(struct.pack("<32sifi",nm.encode(),k,float(E),len(sub)))
        for q,ms,of,H in sub:
            f.write(struct.pack("<32s4fi",q.encode(),ms,*of,len(H)))
            for h in H: f.write(struct.pack("<i",len(h))+h.astype("<f4").tobytes())
open(D+"city_mesh.bin","wb").write(struct.pack("<4si",b"SAM1",len(R)+len(new))+b"".join(r[1] for r in R)+b"".join(x[1] for x in new)); print("网格",len(R),"+",len(new))
