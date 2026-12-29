"""可行走面与行人落地，直接修补 city_mesh.bin / city_move.bin / city_inst.bin（幂等，可重复运行，gen_city.py 末尾自动调用）。
1. 人行道：顶面一律正面朝上，外侧裙墙一律朝外；挡墙与墙后护坡同样翻正。引擎剔除背面，朝向错了就只剩碰撞没有画面。
2. 行走路线：按 ≤1 m 加密，每点高度取看得见的模型表面。
3. 站立人物：脚底贴到看得见的模型表面。
4. 路口断坎：上层路面突然中断处补沥青缓坡，车流路径随之抬高。
用法 walkways.py [--check]"""
import sys,struct,json; import numpy as np
from collections import defaultdict
from scipy.spatial import cKDTree
D="SpeedAwakening/Content/Data/"
WALK=("W_side","W_plaza","W_road","W_junction","W_terrain","W_deck","S_","L_station","L_skybridge","W_bridge")
def scan(b):
    """逐网格逐材质给出数组偏移；数组为可写视图"""
    n=struct.unpack_from("<i",b,4)[0]; o=8; out=[]
    for _ in range(n):
        nm=bytes(b[o:o+48]).split(b"\0")[0].decode(); ns=struct.unpack_from("<i",b,o+56)[0]; o+=60
        for _ in range(ns):
            mt=bytes(b[o:o+48]).split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56
            f=lambda c,off:np.frombuffer(b,"<f4",nv*c,o+off).reshape(-1,c); out.append((nm,mt,f(3,0),f(3,12*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3))); o+=36*nv+12*nt
    return out
def face(V,F): return -np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]])          # 引擎看得见的一侧
def fix_mesh(b):
    S=scan(b); top={nm:(V,F) for nm,mt,V,N,F in S if nm.startswith("W_side") and mt=="Paver"}; nf=0
    for nm,mt,V,N,F in S:
        if not nm.startswith("W_side") or mt not in("Paver","Concrete"): continue
        n=face(V.astype(float),F); a=np.linalg.norm(n,axis=1)+1e-9; bad=np.zeros(len(F),bool)
        if mt=="Paver": bad=n[:,2]/a<-.2
        elif nm in top:
            P,Q=top[nm]; c=P[Q].mean(1); m=V[F].mean(1); d,i=cKDTree(c[:,:2]).query(m[:,:2]); bad=((m-c[i])[:,:2]*n[:,:2]).sum(1)<0
        G=F.copy(); G[bad]=G[bad][:,::-1]; F[:]=G; nf+=int(bad.sum())
        n=face(V.astype(float),F); s=np.zeros((len(V),3)); [np.add.at(s,F[:,k],n) for k in range(3)]; N[(N*s).sum(1)<0]*=-1
    # 挡墙：墙顶与护坡应朝上、墙面朝路。整片朝里时画面被剔除，而且单面三角碰撞会让车从路侧直接穿过
    WL={}
    for nm,mt,V,N,F in S:
        if nm.startswith("W_wall") and len(F): WL.setdefault(nm,[]).append((V,N,F))
    for q in WL.values():
        if sum(face(V.astype(float),F)[:,2].sum() for V,N,F in q)<0:
            for V,N,F in q: F[:]=F[:,::-1].copy(); N*=-1; nf+=len(F)
    # 碰撞以看得见的模型为准：人行道、护栏参与碰撞；隐藏的 C_rail 是“空气墙”，停用
    o=8
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        nm=bytes(b[o:o+48]).split(b"\0")[0].decode(); col,_n,ns=struct.unpack_from("<iii",b,o+48); w=1 if nm.startswith(("W_side","W_guard")) else 0 if nm=="C_rail" else col
        if w!=col: struct.pack_into("<i",b,o+48,w); nf+=1
        o+=60
        for _ in range(ns): nv,nt=struct.unpack_from("<ii",b,o+48); o+=56+nv*36+nt*12
    return nf
def cut_road(b):
    """裁掉压在行车路面上的人行道板（支路人行道穿过主路或路口）"""
    R=Seen(b,only=("W_road","W_junction")); S=[x for x in scan(b) if x[0].startswith("W_side")]; q=[V[F].astype(float)/100 for nm,mt,V,N,F in S]; R.index(np.vstack([t.reshape(-1,3) for t in q]+[t.mean(1) for t in q])); k=0
    for (nm,mt,V,N,F),t in zip(S,q):
        if not len(F): continue
        c=t.mean(1); P=np.concatenate([t*.98+c[:,None]*.02,c[:,None],(t+np.roll(t,1,1))/2],1); bad=np.array([any(np.isfinite(R.z(p,up=.45,down=3.2)) for p in x) for x in P])&(F[:,0]!=F[:,1])
        if bad.any(): F[bad]=F[bad][:,:1]; k+=int(bad.sum()); print("  裁",nm,mt,int(bad.sum()),"块",c[bad].mean(0).round(1))
    return k
class Seen:
    """只收正面朝上的三角形，竖直求支撑面高度（米）"""
    def __init__(s,b,cell=2.,only=WALK):
        T=[V[F][face(V.astype(float),F)[:,2]>0] for nm,mt,V,N,F in scan(b) if nm.startswith(only)]; T=np.vstack(T).astype(float)/100; n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); s.T=T[np.abs(n[:,2])>.5*np.linalg.norm(n,axis=1)]; s.c=cell
    def index(s,P):
        q=np.unique(np.floor(P[:,:2]/s.c).astype(int),axis=0); base=q.min(0); sh=q.max(0)-base+1; m=np.zeros(sh,bool); m[tuple((q-base).T)]=1; I=np.zeros(sh+1,int); I[1:,1:]=m.cumsum(0).cumsum(1); lo=np.floor(s.T[:,:,:2].min(1)/s.c).astype(int)-base; hi=np.floor(s.T[:,:,:2].max(1)/s.c).astype(int)-base+1; a=np.clip(lo,0,sh); e=np.clip(hi,0,sh); n=I[e[:,0],e[:,1]]-I[a[:,0],e[:,1]]-I[e[:,0],a[:,1]]+I[a[:,0],a[:,1]]; g=defaultdict(list)
        for t in np.flatnonzero(n>0):
            for i in range(a[t,0],e[t,0]):
                for j in range(a[t,1],e[t,1]):
                    if m[i,j]: g[i+base[0],j+base[1]].append(t)
        s.G={k:np.array(v) for k,v in g.items()}
    def z(s,p,up=.6,down=2.5):
        t=s.G.get((int(np.floor(p[0]/s.c)),int(np.floor(p[1]/s.c))))
        if t is None: return np.nan
        A,B,C=s.T[t,0],s.T[t,1],s.T[t,2]; u=B-A; v=C-A; w=np.asarray(p[:2])-A[:,:2]; d=u[:,0]*v[:,1]-u[:,1]*v[:,0]; d=np.where(abs(d)<1e-12,1e-12,d); a=(w[:,0]*v[:,1]-w[:,1]*v[:,0])/d; b=(u[:,0]*w[:,1]-u[:,1]*w[:,0])/d; z=(A[:,2]+a*u[:,2]+b*v[:,2])[(a>=-1e-4)&(b>=-1e-4)&(a+b<=1.0001)]; z=z[(z<p[2]+up)&(z>p[2]-down)]
        return z.max() if len(z) else np.nan
def ramps(b,mv):
    """路面断坎：两层路面在路口叠放、上层突然中断处，补一块沥青缓坡。原网格不动；高度取路面上包络（坡度受限），只在比原路面高的地方出面"""
    L,F=movers(mv); vs=sorted({v[0] for nm,V in F if not nm.startswith("H_") for v in V}); Q=[dense(L[l],.5)[0] for l in vs]
    for n in(1,3,7,9,10):
        q=open(D+f"route{n}.bin","rb").read(); N=struct.unpack_from("<i",q,4)[0]; A=np.frombuffer(q,"<f4",N*5,8).reshape(-1,5).astype(float)[:,:3]/100; Q.append(dense(np.vstack([A,A[:1]]),.5)[0])
    R=Seen(b,only=("W_road","W_junction")); R.index(np.vstack(Q)); B=[]
    for q in Q:
        z=np.array([R.z(p,up=1.5,down=3) for p in q]); d=np.abs(np.diff(z)); g=np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1); B+=[(*q[i+1,:2],max(z[i],z[i+1]),d[i]) for i in np.flatnonzero((d>.10)&(d>.3*np.maximum(g,.05)))]
    if not B: return None,0,L,F
    B=np.array(B); left=np.ones(len(B),bool); P=[]; T=[]; nv=0
    for i in np.argsort(-B[:,3]):
        if not left[i]: continue
        c=B[i]; m=(np.hypot(*(B[:,:2]-c[:2]).T)<9)&(abs(B[:,2]-c[2])<3); left&=~m; h_=.25; k=48; u=(np.arange(2*k+1)-k)*h_; X,Y=np.meshgrid(u+c[0],u+c[1],indexing="ij"); G=np.c_[X.ravel(),Y.ravel(),np.full(X.size,c[2])]; R.index(G); z=np.array([R.z(p,up=1.6,down=4) for p in G]); ok=np.isfinite(z); s=.30 if c[3]>.30 else .12
        if s==.12: A_=np.c_[G[ok,:2]-c[:2],np.ones(ok.sum())]; n_=np.hypot(A_[:,0],A_[:,1])<6; pl=np.linalg.lstsq(A_[n_],z[ok][n_],rcond=None)[0]; tr=np.c_[G[:,:2]-c[:2],np.ones(len(G))]@pl
        else: tr=np.zeros(len(G))
        y=(z-tr)[ok]; xy=G[ok,:2]; src=np.hypot(*(xy-c[:2]).T)<9; e=np.full(ok.sum(),-1e9)
        for j in range(0,len(xy),400): dd=np.hypot(xy[j:j+400,None,0]-xy[None,src,0],xy[j:j+400,None,1]-xy[None,src,1]); e[j:j+400]=(y[src][None]-s*dd).max(1)
        t=np.full(len(G),np.nan); t[ok]=np.maximum(e,y)+tr[ok]; up=t-z; w=np.clip((11.5-np.hypot(*(G[:,:2]-c[:2]).T))/2,0,1); up=up*w; on=up>.008; V=np.c_[G[:,:2],np.where(on,z+up+.004,z-.03)]; I=np.arange(len(G)).reshape(2*k+1,-1); q=np.stack([I[:-1,:-1],I[1:,:-1],I[1:,1:],I[:-1,1:]],-1).reshape(-1,4); q=q[ok[q].all(1)&on[q].any(1)]; f=np.vstack([q[:,[0,1,2]],q[:,[0,2,3]]]); a,inv=np.unique(f,return_inverse=True); P.append(V[a]); T.append(inv.reshape(-1,3)+nv); nv+=len(a)
        print("  缓坡 %.0f,%.0f 断坎 %.2f m 最大垫高 %.2f m 面积 %.0f m²"%(c[0],c[1],c[3],np.nanmax(up),len(q)*h_*h_))
        for l in vs:                                                    # 车流随新路面抬高
            p=L[l]; m=(np.hypot(*(p[:,:2]-c[:2]).T)<11)&(abs(p[:,2]-c[2])<3.5)
            for a_ in np.flatnonzero(m):
                x=np.round((p[a_,:2]-c[:2])/h_).astype(int)+k
                if ((x>=0)&(x<=2*k)).all() and np.isfinite(up[I[x[0],x[1]]]) and on[I[x[0],x[1]]]: p[a_,2]=max(p[a_,2],z[I[x[0],x[1]]]+up[I[x[0],x[1]]])
    V=np.vstack(P); T=np.vstack(T); n=face(V,T); T[n[:,2]<0]=T[n[:,2]<0][:,::-1]; n=face(V,T); N=np.zeros_like(V); [np.add.at(N,T[:,k],n) for k in range(3)]; N/=np.linalg.norm(N,axis=1)[:,None]+1e-9
    # 追加进 W_junction 的沥青段
    o=8
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        nm=bytes(b[o:o+48]).split(b"\0")[0].decode(); ns,=struct.unpack_from("<i",b,o+56); o+=60
        for _ in range(ns):
            mt=bytes(b[o:o+48]).split(b"\0")[0].decode(); a,c=struct.unpack_from("<ii",b,o+48); q=o+56; e=q+a*36+c*12
            if nm=="W_junction" and mt=="Asphalt":
                old=[bytes(b[q:q+12*a]),bytes(b[q+12*a:q+24*a]),bytes(b[q+24*a:q+32*a]),bytes(b[q+32*a:q+36*a]),bytes(b[q+36*a:e])]; col=np.frombuffer(old[3],"u1").reshape(-1,4); med=np.median(col,0).astype("u1")
                new=[(V*100).astype("<f4").tobytes(),N.astype("<f4").tobytes(),np.zeros((len(V),2),"<f4").tobytes(),np.tile(med,(len(V),1)).tobytes(),(T+a).astype("<i4").tobytes()]
                return b[:o+48]+struct.pack("<ii",a+len(V),c+len(T))+b"".join(x+y for x,y in zip(old,new))+b[e:],len(T),L,F
            o=e
def movers(b):
    nl,nt=struct.unpack_from("<ii",b,4); o=12; L=[]; F=[]
    for _ in range(nl): n,=struct.unpack_from("<i",b,o); L.append(np.frombuffer(b,"<f4",3*n,o+4).reshape(n,3).astype(float)/100); o+=4+12*n
    for _ in range(nt): nm=bytes(b[o:o+48]).split(b"\0")[0].decode(); n,=struct.unpack_from("<i",b,o+48); F.append([nm,[list(struct.unpack_from("<iff3f",b,o+52+24*i)) for i in range(n)]]); o+=52+24*n
    return L,F
def save_movers(L,F):
    with open(D+"city_move.bin","wb") as f:
        f.write(struct.pack("<4sii",b"SAV1",len(L),len(F))); [f.write(struct.pack("<i",len(p))+(p*100).astype("<f4").tobytes()) for p in L]
        for nm,V in F: f.write(struct.pack("<48si",nm.encode(),len(V))); [f.write(struct.pack("<iff3f",*v)) for v in V]
def dense(p,step):
    d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; s=np.unique(np.r_[np.arange(0,d[-1],step),d]); return np.column_stack([np.interp(s,d,p[:,k]) for k in range(3)]),d[-1]
def run(check=False):
    b=bytearray(open(D+"city_mesh.bin","rb").read()); nf=0 if check else fix_mesh(b)+cut_road(b)
    if not check:
        c,k,L,F=ramps(b,open(D+"city_move.bin","rb").read())
        if k: b=bytearray(c); nf+=k; save_movers(L,F)
    if nf: open(D+"city_mesh.bin","wb").write(b)
    G=Seen(b); L,F=movers(open(D+"city_move.bin","rb").read()); hl=sorted({v[0] for nm,V in F if nm.startswith("H_") for v in V}); B=bytearray(open(D+"city_inst.bin","rb").read()); n,=struct.unpack_from("<i",B,4); o=8; St=[]
    for _ in range(n):
        nm=bytes(B[o:o+48]).split(b"\0")[0].decode(); k,=struct.unpack_from("<i",B,o+48); o+=52
        if nm.startswith("H_"): St.append((nm,np.frombuffer(B,"<f4",k*11,o).reshape(k,11)))
        o+=44*k
    Q={l:dense(L[l],.5 if check else .2)[0] for l in hl}; G.index(np.vstack([q for q in Q.values()]+[a[:,:3]/100 for nm,a in St])); rep={}
    gap=[]; none=0; lost={}
    for l,q in Q.items():
        z=np.array([G.z(p) for p in q]); g=q[:,2]-z; bad=~np.isfinite(z); none+=int(bad.sum()); gap.append(g[~bad]); lost[l]=bad
        if not check:
            ok=np.flatnonzero(~bad)
            if len(ok)<2: continue
            z=np.interp(np.arange(len(z)),ok,z[ok]); q[:,2]=z; q[-1]=q[0]; keep=[0]; 
            for i in range(1,len(q)):                                   # 直段每 1 m 一点，台阶处保留 0.2 m 细分
                a=keep[-1]; t=(np.arange(a,i+1)-a)/max(i-a,1); e=np.abs(q[a:i+1]-(q[a]+(q[i]-q[a])*t[:,None])).max()
                if (e>.015 or i-a>5) and i-1>a: keep.append(i-1)
            keep.append(len(q)-1); q=q[np.unique(keep)]; old=np.linalg.norm(np.diff(L[l],axis=0),axis=1).sum(); L[l]=q; new=np.linalg.norm(np.diff(q,axis=0),axis=1).sum()
            for nm,V in F:
                for v in V:
                    if v[0]==l: v[1]*=new/old
    gap=np.concatenate(gap); rep["行走"]=dict(点=len(gap),无支撑=none,悬空5cm=int((gap>.05).sum()),埋入5cm=int((gap<-.05).sum()),最大悬空=round(float(gap.max()),3),最深埋入=round(float(gap.min()),3))
    c=e=t=u=0; mx=0.
    for nm,a in St:
        if "sit" in nm: continue                                    # 坐姿由凳面支撑
        for r in a:
            z=G.z(r[:3]/100); t+=1
            if not np.isfinite(z): u+=1; continue
            d=r[2]/100-z; mx=max(mx,d); c+=d>.05; e+=d<-.05
            if not check: r[2]=z*100
    rep["站立"]=dict(人数=t,无支撑=u,悬空5cm=int(c),埋入5cm=int(e),最大悬空=round(float(mx),3))
    if not check: save_movers(L,F); open(D+"city_inst.bin","wb").write(B)
    print(("检查" if check else "修补前"),"翻正三角形",nf,json.dumps(rep,ensure_ascii=False)); return rep
if __name__=="__main__": run("--check" in sys.argv)
