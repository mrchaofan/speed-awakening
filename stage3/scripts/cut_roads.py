"""数据链最后一步：路面与护栏的碰撞从画面模型里分出来，长路切段。可重复执行（先把旧段并回去）。
  C_drive_i_j  路面碰撞（路与路口铺面，200 m 一格，不显示）；W_road*、W_junction 只负责画面，切成 200 m 段，名字加 _tI_J
  C_wall_i_j   撞不动的护栏：按骨架拉成连续的墙，没有立柱和端面可勾；对应的画面网格关掉碰撞。能撞断的护栏照旧
用法 cut_roads.py cut|join [数据目录]。前面各步（clean_road、road_marks 等）认的是没切开的名字，重跑它们之前先 join"""
import sys,struct,re,os; import numpy as np; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import slivers; SV=[]
from collections import defaultdict
D=(sys.argv[2] if len(sys.argv)>2 else "SpeedAwakening/Content/Data").rstrip("/")+"/"; mode=sys.argv[1]; S=20000.
b=open(D+"city_mesh.bin","rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; M=[]
for _ in range(n):
    s=o; nm=b[o:o+48].split(b"\0")[0].decode(); c,na,ns=struct.unpack_from("<iii",b,o+48); o+=60; P=[]
    for _ in range(ns):
        mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; P.append((mt,np.frombuffer(b,"u1",nv*36,o),nv,np.frombuffer(b,"<i4",nt*3,o+nv*36).reshape(-1,3))); o+=nv*36+nt*12
    M.append([nm,c,na,P,b[s:o]])
def pack(nm,c,na,P):
    r=struct.pack("<48siii",nm.encode(),c,na,len(P))
    for mt,V,nv,F in P: r+=struct.pack("<48sii",mt.encode(),nv,len(F))+V.tobytes()+F.astype("<i4").tobytes()
    return r
def arr(sec): V,nv=sec[1],sec[2]; f=V.tobytes(); return [np.frombuffer(f,"<f4",nv*k,at*nv).reshape(-1,k) for k,at in((3,0),(3,12),(2,24))]+[np.frombuffer(f,"u1",nv*4,32*nv).reshape(-1,4)]
def sec(mt,A,F): return (mt,np.frombuffer(b"".join(np.ascontiguousarray(a).tobytes() for a in A),"u1"),len(A[0]),F)
road=lambda k:re.fullmatch(r"W_road\d*|W_junction",k); tris=lambda L:sum(len(p[3]) for m in L for p in m[3])
# 并回
SPL=("C_drive_","C_wall_","C_W_","C_S_","C_L_","C_face"); base=[m for m in M if not m[0].startswith(SPL)]; two={m[0] for m in base if m[1]==2}
for m in base:
    if m[1]==2: m[1]=1; m[4]=m[4][:48]+struct.pack("<i",1)+m[4][52:]          # split_col.py 分过的先还原
G=defaultdict(list); R=[]
for m in base:
    q=re.fullmatch(r"(W_road\d*|W_junction)_t-?\d+_-?\d+",m[0])
    if q:
        if q[1] not in G: R.append([q[1],m[1],m[2],None,None])
        G[q[1]].append(m)
    else: R.append(m)
for m in R:
    if m[3] is None:
        by=defaultdict(list); [by[p[0]].append(p) for x in G[m[0]] for p in x[3]]; P=[]
        for mt,L in by.items():
            A=[arr(p) for p in L]; off=np.cumsum([0]+[p[2] for p in L]); P.append(sec(mt,[np.concatenate([a[i] for a in A]) for i in range(4)],np.concatenate([p[3]+f for p,f in zip(L,off)])))
        m[3]=P; m[4]=pack(m[0],m[1],m[2],P)
st=[l.split() for l in open(D+"city_static.txt").read().split("\n") if l]; flag={}; 
for k,f in st:
    q=re.fullmatch(r"(W_road\d*|W_junction)_t-?\d+_-?\d+",k); k=q[1] if q else k
    if not k.startswith(SPL): flag[k]="1" if q or road(k) or "guard" in k or k in two else f
T0=tris([m for m in R if road(m[0])])
if mode=="cut":
    out=[]; col=defaultdict(list)
    for m in R:
        if not road(m[0]): out.append(m); continue
        flag.pop(m[0]); cell=defaultdict(list)
        for p in m[3]:
            A=arr(p); F=p[3]; X=A[0][F].astype(float); k=np.floor(X.mean(1)[:,:2]/S).astype(int)
            area=np.linalg.norm(np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]),axis=1)/2
            for t in np.unique(k,axis=0):
                f=F[(k==t).all(1)]; u,iv=np.unique(f,return_inverse=True); cell[tuple(t)].append(sec(p[0],[a[u] for a in A],iv.reshape(-1,3)))
                g=(k==t).all(1)&(area>1e-3); col[tuple(t)].append(X[g])                       # 碰撞面：只去掉面积为零的三角，丢碎三角会漏出针眼大的洞
        for t,P in cell.items(): nm=f"{m[0]}_t{t[0]}_{t[1]}"; out.append([nm,m[1],m[2],P,pack(nm,m[1],m[2],P)]); flag[nm]="0"
    def solid(nm,X):
        X=X.astype("<f4").reshape(-1,3); q,iv=np.unique(np.round(X,2),axis=0,return_inverse=True); F=iv.reshape(-1,3); F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,0]!=F[:,2])]
        if nm.startswith("C_drive_"): q,F,r=slivers.fix(q,F); SV.append(r)                      # 压平竖直的碎三角：否则车底会凭空撞到“墙”
        N=np.zeros_like(q); N[:,2]=1; P=[sec("Concrete",[q.astype("<f4"),N.astype("<f4"),np.zeros((len(q),2),"<f4"),np.full((len(q),4),255,"u1")],F)]; out.append([nm,1,0,P,pack(nm,1,0,P)]); flag[nm]="1"; return len(F)
    nd=sum(solid(f"C_drive_{t[0]}_{t[1]}",np.concatenate(L)) for t,L in col.items())
    # 护栏
    g=open(D+"guards.bin","rb").read(); o=4; ng=struct.unpack_from("<i",g,o)[0]; o+=4; C=[]
    for _ in range(ng):
        nm=g[o:o+32].split(b"\0")[0].decode(); k=struct.unpack_from("<i",g,o+32)[0]; o+=36; q=[]
        for _ in range(k): m=struct.unpack_from("<i",g,o)[0]; o+=4; q.append(np.frombuffer(g,"<f4",m*5,o).reshape(-1,5).astype(float)); o+=20*m
        C.append((nm,q))
    assert g[o:o+4]==b"SAGC"; o+=4; W=defaultdict(list); nw=flip=0
    for nm,q in C:
        h=g[o:o+len(q)]; o+=len(q)
        if not q or not all(h) or flag.get(nm)!="1": continue
        flag[nm]="0"; nw+=1
        for s in q:
            at=lambda x,z:np.c_[s[:,0]+s[:,2]*x,s[:,1]+s[:,3]*x,s[:,4]+z]; Q=[]   # 只有前后两片竖直平面。不能有台阶、顶面和底面：车身压进墙里时，水平面会把车往下推进路面卡死
            for u in (0,35):
                a,c=at(u,-120 if u else -15),at(u,107); no=np.repeat(((s[:-1,2:4]+s[1:,2:4])/2)[None],2,0).reshape(-1,2)*(1 if u else -1); q3=np.concatenate([np.stack([a[:-1],c[:-1],c[1:]],1),np.stack([a[:-1],c[1:],a[1:]],1)])
                nv=-np.cross(q3[:,1]-q3[:,0],q3[:,2]-q3[:,0])[:,:2]; bad=(nv*no).sum(1)<0; q3[bad]=q3[bad][:,::-1]; flip+=int(bad.sum()); Q.append(q3)   # 碰撞三角只有正面挡得住：骨架有顺有逆，朝向逐面校正，反了会把车吸进墙里
            X=np.concatenate(Q); W[tuple(np.floor(X.mean((0,1))[:2]/S).astype(int))].append(X)
    nx=sum(solid(f"C_wall_{t[0]}_{t[1]}",np.concatenate(L)) for t,L in W.items())
    assert tris([m for m in out if "_t" in m[0] and m[0].startswith(("W_road","W_junction"))])==T0
    print("竖直碎三角 原有 %d 换成窄带 %d 剩 %d 动过顶点 %d"%tuple(np.sum(SV,0)))
    print("路面画面",len([m for m in out if re.match(r"W_(road\d*|junction)_t",m[0])]),"段",T0,"三角（不变）；路面碰撞",len(col),"块",nd,"；护栏墙",len(W),"块",nx,"，校正朝向",flip,"，关掉碰撞的护栏块",nw,"/",ng); R=out
else: print("并回",len(G),"条",T0)
assert len({m[0] for m in R})==len(R)
open(D+"city_mesh.bin.tmp","wb").write(struct.pack("<4si",b"SAM1",len(R))+b"".join(m[4] for m in R)); import os; os.replace(D+"city_mesh.bin.tmp",D+"city_mesh.bin"); open(D+"city_static.txt","w").write("\n".join(f"{k} {f}" for k,f in flag.items()))
