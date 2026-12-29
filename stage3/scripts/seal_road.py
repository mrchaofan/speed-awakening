"""路面修顺：找出五条路线（中线与两侧轮迹）上坡度突变或台阶处，在其周围把路面最上层解成弯曲能最小的光滑面，
再把同一位移场施加给路面、铺面、桥底、标线、护栏、人行道、地形、实例、行人与车流路径，互相不留缝。由 seal_city.py 调用。单位米（文件为厘米）。"""
import numpy as np, citybin as cb
from collections import deque
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.ndimage import maximum_filter, distance_transform_edt, map_coordinates, gaussian_filter
CELL=.4; ROAD=lambda k:k.startswith("W_road") or k=="W_junction"
def heights(T,P,tile=4.):
    """每个点上各层路面高度：返回 (点号, 高度)。T 为 n×3×3，P 为 m×2"""
    if not len(T) or not len(P): return np.zeros(0,int),np.zeros(0)
    b=np.floor(P/tile).astype(int); u,inv=np.unique(b,axis=0,return_inverse=True); inv=inv.ravel(); o=np.argsort(inv,kind="stable"); s=np.searchsorted(inv[o],np.arange(len(u)+1)); lo,hi=T[:,:,:2].min(1),T[:,:,:2].max(1); I=[];Z=[]
    order=np.argsort(lo[:,0]); lo,hi,T=lo[order],hi[order],T[order]; w=(hi[:,0]-lo[:,0]).max()
    for k,(x,y) in enumerate(u*tile):
        a,e=np.searchsorted(lo[:,0],[x-w-.01,x+tile]); c=a+np.flatnonzero((hi[a:e,0]>=x)&(lo[a:e,1]<=y+tile)&(hi[a:e,1]>=y))
        if not len(c): continue
        i=o[s[k]:s[k+1]]; A=T[c]; p=P[i]; e1=A[:,1]-A[:,0]; e2=A[:,2]-A[:,0]; d=e1[:,0]*e2[:,1]-e1[:,1]*e2[:,0]; ok=abs(d)>1e-9; A,e1,e2,d=A[ok],e1[ok],e2[ok],d[ok]; wx=p[:,None,0]-A[None,:,0,0]; wy=p[:,None,1]-A[None,:,0,1]; g=(wx*e2[:,1]-wy*e2[:,0])/d; h=(e1[:,0]*wy-e1[:,1]*wx)/d; m=(g>=-1e-4)&(h>=-1e-4)&(g+h<=1.0002); q,t=np.nonzero(m); I.append(i[q]); Z.append(A[t,0,2]+g[q,t]*e1[t,2]+h[q,t]*e2[t,2])
    return (np.concatenate(I),np.concatenate(Z)) if I else (np.zeros(0,int),np.zeros(0))
_heights=heights                                                         # 上面是原理写法，实际用同结果的编译版
from fast_heights import heights
def road_tris(M):
    T=np.vstack([m.tri() for k,m in M.items() if ROAD(k)]).astype(float)/100; n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); return T[n[:,2]>.5*np.linalg.norm(n,axis=1)+1e-9]
def near(T,P,r=3.):
    lo,hi=P.min(0)-r,P.max(0)+r; return T[(T[:,:,0].max(1)>lo[0])&(T[:,:,0].min(1)<hi[0])&(T[:,:,1].max(1)>lo[1])&(T[:,:,1].min(1)<hi[1])]
def follow(P,z0,I,Z,step=.5):
    """沿折线逐点跟踪最上层：先用路线高程 ±1.6 m 找起点，之后只接受与上一点相差不大的最高层"""
    o=np.argsort(I,kind="stable"); I,Z=I[o],Z[o]; s=np.searchsorted(I,np.arange(len(P)+1)); out=np.full(len(P),np.nan); last=None
    for i in range(len(P)):
        z=Z[s[i]:s[i+1]]
        if last is not None:
            c=z[abs(z-last)<step]
            if len(c): last=out[i]=c.max(); continue
        c=z[abs(z-z0[i])<1.6]; last=c.max() if len(c) else None
        if last is not None: out[i]=last
    return out
def lines(D,ds=.25,lat=(0,-1.2,1.2),names=(1,3,7,9,10)):
    L=[]
    for r in names:
        A=cb.read_route(D+f"route{r}.bin").astype(float)/100; Q=np.vstack([A[:,:3],A[:1,:3]]); s=np.r_[0,np.cumsum(np.hypot(*np.diff(Q[:,:2],axis=0).T))]; u=np.arange(0,s[-1],ds); X=np.c_[[np.interp(u,s,Q[:,k]) for k in range(3)]].T; t=np.roll(X,-4,0)-np.roll(X,4,0); t=t[:,:2]/np.hypot(t[:,0],t[:,1])[:,None]
        for o in lat: L.append((r,o,u,np.c_[X[:,:2]+np.c_[-t[:,1],t[:,0]]*o,X[:,2]]))
    return L
def profile(T,L):
    """各线的路面高程。返回 [(路线,横移,里程,点,路面高)]"""
    out=[]
    for r,o,u,X in L:
        z=np.full(len(X),np.nan); I,Z=heights(T,X[:,:2]); z=follow(X,X[:,2],I,Z); out.append((r,o,u,X,z))
    return out
def kinks(z,X=None,ds=.25):
    """1.5 m 基线前后坡度差；去线性后的 0.25 m 台阶。给出 X 时排除路线自身在 3 m 内拐过 60° 的急折点：那里坡度变号来自掉头，不是路面不平"""
    k=round(1.5/ds); g=np.full(len(z),0.); e=np.abs(np.roll(z,-k)-2*z+np.roll(z,k))/(k*ds); g=np.nan_to_num(e); d=np.roll(z,-1)-z; st=np.abs(d-(np.roll(z,-3)-np.roll(z,2))/5); st=np.nan_to_num(st); st[:4]=st[-4:]=0
    if X is not None: a=X[:,:2]-np.roll(X[:,:2],k,0); b=np.roll(X[:,:2],-k,0)-X[:,:2]; t=np.degrees(np.abs(np.arctan2(a[:,0]*b[:,1]-a[:,1]*b[:,0],(a*b).sum(1))))>60; t=np.convolve(t,np.ones(9),"same")>0; g=np.where(t,0,g)
    return g,st
def report(D,M,T=None):
    R={}
    for r,o,u,X,z in profile(road_tris(M) if T is None else T,lines(D,lat=(0,))):
        g,st=kinks(z,X); one=np.where(g>0,np.abs(np.roll(z,-4)-2*z+np.roll(z,4)),0); top=np.flatnonzero(g>.03); n=int((np.diff(top)>32).sum()+1) if len(top) else 0; R[r]=dict(最大坡度突变=round(float(g.max())*100,1),超3pct处=n,最大台阶cm=round(float(st.max())*100,1),最大1m折差cm=round(float(np.nanmax(one))*100,1),路面缺失点=int(np.isnan(z).sum()),路面与路线最大差=round(float(np.nanmax(abs(z-X[:,2]))),2))
    return R
class Zone:
    """一处修顺区：规则网格上的原高 top、新高 H、掩码 m、位移 dz（向外延伸并衰减）"""
    def __init__(s,T,C,R,seeds):
        s.C,s.R=C,R; mg=9.; lo=(C[:,:2]-R[:,None]-mg).min(0); hi=(C[:,:2]+R[:,None]+mg).max(0); s.o=np.floor(lo/CELL)*CELL; s.n=np.ceil((hi-s.o)/CELL).astype(int)+1; G=s.o+np.stack(np.meshgrid(*[np.arange(k) for k in s.n],indexing="ij"),-1)*CELL; s.dist=np.min([np.hypot(G[...,0]-c[0],G[...,1]-c[1])-r for c,r in zip(C,R)],0)   # 到修顺圆边的距离，负为内
        P=G.reshape(-1,2); tt=near(T,P,1); I,Z=heights(tt,P); o=np.argsort(I,kind="stable"); I,Z=I[o],Z[o]; st=np.searchsorted(I,np.arange(len(P)+1)); top=np.full(len(P),np.nan); q=deque()
        for p in seeds:
            i=np.round((p[:2]-s.o)/CELL).astype(int)
            if (i<0).any() or (i>=s.n).any() or np.isnan(p[2]): continue
            j=i[0]*s.n[1]+i[1]; z=Z[st[j]:st[j+1]]; z=z[abs(z-p[2])<.3]
            if len(z) and np.isnan(top[j]): top[j]=z.max(); q.append(j)
        W=s.n[1]; far=s.dist.ravel()
        while q:
            j=q.popleft(); y=j%W
            for k,okk in((j-W,j>=W),(j+W,j+W<len(P)),(j-1,y>0),(j+1,y<W-1)):
                if okk and np.isnan(top[k]) and far[k]<8.5:
                    z=Z[st[k]:st[k+1]]; z=z[abs(z-top[j])<.4]
                    if len(z): top[k]=z.max(); q.append(k)
        s.top=top.reshape(s.n); s.solve(-3.2)
    def solve(s,e0):
        """e0：区内保真权重的对数（越小越平）。圆外 3 m 起权重升到钉死"""
        ok=~np.isnan(s.top); idx=np.full(s.n,-1); idx[ok]=np.arange(ok.sum()); n=int(ok.sum()); w=10**np.interp(s.dist[ok],[-3.5,3.,5.],[e0,.6,3.]); r=[];c=[];v=[];k=0
        def term(cells,co):
            nonlocal k; m=np.all([x>=0 for x in cells],0); q=int(m.sum()); rr=k+np.arange(q); k+=q
            for x,a in zip(cells,co): r.append(rr); c.append(x[m]); v.append(np.full(q,a))
        term([idx[:-2],idx[1:-1],idx[2:]],(1,-2,1)); term([idx[:,:-2],idx[:,1:-1],idx[:,2:]],(1,-2,1)); q2=2**.5; term([idx[:-1,:-1],idx[1:,:-1],idx[:-1,1:],idx[1:,1:]],(q2,-q2,-q2,q2)); B=coo_matrix((np.concatenate(v),(np.concatenate(r),np.concatenate(c))),(k,n)).tocsr(); t0=s.top[ok]; b=t0.mean(); h=spsolve((B.T@B*10+diags(w)).tocsc(),w*(t0-b))+b; H=np.full(s.n,np.nan); H[ok]=h; d,ix=distance_transform_edt(~ok,return_indices=True); d*=CELL
        s.ok,s.off=ok,d; s.H=H[tuple(ix)]; s.T0=s.top[tuple(ix)]; s.m=np.clip((6.-s.dist)/2.,0,1); dz=(s.H-s.T0)*s.m; f=np.clip((9-d)/5,0,1); s.dz=np.where(ok,dz,gaussian_filter(dz,1.2)*f*f*(3-2*f)); s.act=maximum_filter(np.abs(s.dz),13).astype(float)
    def at(s,A,P): q=((P-s.o)/CELL).T; return map_coordinates(A,q,order=1,mode="nearest")
    def inside(s,P,pad=0): q=(P-s.o)/CELL; return ((q>=pad)&(q<=s.n-1-pad)).all(1)
def refine(V,N,U,C,F,sel,L):
    """把边长超过 L（米）且中点落在选区内的边切半，直到不再需要：只按边决定切不切，相邻三角形切法一致"""
    L=L*100
    for _ in range(8):
        E=np.stack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]],1); ln=np.linalg.norm(V[E[...,0]]-V[E[...,1]],axis=2); cut=ln>L
        if cut.any(): cut[cut]=sel(((V[E[...,0]]+V[E[...,1]])/2)[cut])
        if not cut.any(): break
        e=np.sort(E[cut],1); u,inv=np.unique(e,axis=0,return_inverse=True); id=np.full(cut.shape,-1); id[cut]=inv.ravel()+len(V); V,N,U,C=[np.vstack([X,(X[u[:,0]]+X[u[:,1]])/2]) for X in(V,N,U,C)]; k=cut.sum(1); out=[F[k==0]]
        for r in range(3):                                          # 旋转到标准位
            a,b,c=[F[:,(r+j)%3] for j in range(3)]; x,y,z=[id[:,(r+j)%3] for j in range(3)]; one=(k==1)&(x>=0); out+=[np.c_[a,x,c][one],np.c_[x,b,c][one]]; two=(k==2)&(z<0); out+=[np.c_[x,b,y][two],np.c_[a,x,y][two],np.c_[a,y,c][two]]
        t=k==3; a,b,c=F[t].T; x,y,z=id[t].T; out+=[np.c_[a,x,z],np.c_[x,b,y],np.c_[z,y,c],np.c_[x,y,z]]; F=np.vstack(out).astype(int)
    return V,N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None],U,C,F
def bend(M,Zs,T,log):
    """把位移场施加给所有静态网格；只触碰修顺区内的三角形"""
    changed=set(); zt=[near(T,np.array([z.o,z.o+z.n*CELL]),1) for z in Zs]
    for k,mesh in M.items():
        if k[:2] not in("W_","S_","C_") or k in("W_water","S_h","S_v") or k.startswith("W_mural"): continue
        road=ROAD(k); terr=k=="W_terrain"
        for q in mesh.S:
            if not len(q[1]) or not len(q[5]): continue
            lo,hi=q[1].min(0)/100,q[1].max(0)/100; js=[j for j,z in enumerate(Zs) if (z.o<hi[:2]).all() and (z.o+z.n*CELL>lo[:2]).all()]; paint=q[0]=="Paint" and k.startswith(("W_deck","W_mark")) or k.startswith("W_marks")
            for j in js:
                z=Zs[j]; X=q[1][q[5]]; a,b=z.o*100,(z.o+z.n*CELL)*100; tri=np.flatnonzero((X[:,:,0].max(1)>a[0])&(X[:,:,0].min(1)<b[0])&(X[:,:,1].max(1)>a[1])&(X[:,:,1].min(1)<b[1]))
                if not len(tri): continue
                def sel(Y,z=z):
                    c=Y/100; r=z.inside(c[:,:2]); i=np.flatnonzero(r); p=c[i,:2]; r[i]=(abs(c[i,2]-z.at(z.T0,p))<3.5)&(z.at(z.act,p)>.003); return r
                use,fi=np.unique(q[5][tri],return_inverse=True); V,N,U,C=[q[x][use].astype("f8") for x in(1,2,3,4)]; F=fi.reshape(-1,3); s0=sel(V)
                if not s0.any() and not sel(V[F].mean(1)).any() and not sel(np.vstack([(V[F]+np.roll(V[F],1,1)).reshape(-1,3)/2])).any(): continue
                # 护栏（guard_segments 拆段后环距 1.5~36 m）只切到约 9 m 一段：16 轮修顺区里按 1.5 m 切会把 44.9 万三角的护栏切到 139 万；9 m 一段对位移场的插值误差约 1~3 cm，底座仍埋进路面
                V,N,U,C,F=refine(V,N,U,C,F,sel,1.2 if road or paint else 9. if "guard" in k else 1.5 if not terr else 3.); P=V/100; i=np.flatnonzero(z.inside(P[:,:2])); p=P[i]; t=z.at(z.T0,p[:,:2]); H=z.at(z.H,p[:,:2]); m=z.at(z.m,p[:,:2]); dz=z.at(z.dz,p[:,:2]); off=z.at(z.off,p[:,:2]); new=p[:,2].copy()
                if road or paint:
                    I,Zv=heights(zt[j],p[:,:2]); g=abs(Zv-t[I])<.42; tx=np.full(len(p),-1e9); np.maximum.at(tx,I[g],Zv[g]); tx=np.where(tx<-1e8,t,tx); h=p[:,2]-tx; on=off<.9
                    if road: a=on&(h>-.004)&(h<.3); b=on&(h<=-.004)&(h>-.6); new[a]+=((H-new)*m)[a]; new[b]+=((H-.015-new)*m)[b]
                    else: a=(h>-.008)&(h<.05); b=(h<=-.008)&(h>-.6); new[a]+=((H+np.clip(h,.012,.025)-new)*m)[a]; new[b]+=((H-.04-new)*m)[b]
                    c=~a&~b&(h>-3)&(h<1); new[c]+=dz[c]
                elif terr:
                    h=p[:,2]-t; dn=np.minimum(dz,0); a=(h>-3)&(h<4); new[a]+=dn[a]; b=(off<1.2)&(h<.6)&(h>-4)&(m>0)&(np.abs(dz)>.003); new[b]=np.minimum(new,H-.5)[b]
                else: new+=dz*np.interp(p[:,2]-t,[-3.2,-1.6,1.6,6.],[0,1,1,0])
                moved=np.abs(new-p[:,2])>2e-4
                if not moved.any(): continue
                V[i,2]=new*100; changed.add(k)
                if road: n=cb.face(V,F); a=np.zeros_like(V); [np.add.at(a,F[:,x],n) for x in range(3)]; r=i[moved]; N[r]=a[r]/np.maximum(np.linalg.norm(a[r],axis=1),1e-9)[:,None]
                o=len(q[1]); keep=np.ones(len(q[5]),bool); keep[tri]=False; q[1],q[2],q[3]=[np.vstack([q[x],Y.astype("f4")]) for x,Y in((1,V),(2,N),(3,U))]; q[4]=np.vstack([q[4],np.clip(np.round(C),0,255).astype("u1")]); F=np.vstack([q[5][keep],(F+o).astype("i4")]); us,fi=np.unique(F,return_inverse=True); q[5]=fi.reshape(-1,3).astype("i4"); q[1],q[2],q[3],q[4]=[q[x][us] for x in(1,2,3,4)]
    return changed
def reach(P,Zs,_c={}):
    """外框与点集外框相交的修顺区（次序不变）。其余的区 inside 必为空，提前跳过，结果与逐区判断逐位相同"""
    if _c.get("k") is not Zs or len(_c["o"])!=len(Zs): _c.update(k=Zs,o=np.array([z.o for z in Zs]).reshape(-1,2),e=np.array([z.o+(z.n-1)*CELL for z in Zs]).reshape(-1,2))
    lo,hi=P[:,:2].min(0)-1e-3,P[:,:2].max(0)+1e-3; return [Zs[j] for j in np.flatnonzero(((_c["o"]<=hi)&(_c["e"]>=lo)).all(1))]
def shift(P,Zs,lift=0.,win=(-3.2,3.)):
    """点集（米）随路面升降；lift 为该点高出路面的名义值"""
    d=np.zeros(len(P))
    if not len(P): return d
    for z in reach(P,Zs):
        i=np.flatnonzero(z.inside(P[:,:2]))
        if len(i): h=P[i,2]-lift-z.at(z.T0,P[i,:2]); v=z.at(z.dz,P[i,:2]); d[i]=np.where((h>win[0])&(h<win[1])&(abs(v)>abs(d[i])),v,d[i])
    return d
def smooth_roads(D,M,I,log=print):
    """返回修顺区列表与改动网格名；就地修改 M、I"""
    allz=[]; changed=set(); L=lines(D); grow={}
    for it in range(8):
        T=road_tris(M); bad=[]; prof=profile(T,L)
        for r,o,u,X,z in prof:
            g,st=kinks(z,X); lim=.024 if it==0 else .028; one=np.nan_to_num(np.where(g>0,np.abs(np.roll(z,-4)-2*z+np.roll(z,4)),0)); i=np.flatnonzero((g>lim)|(st>.016)|(one>.028)); bad+=[(X[j,0],X[j,1],z[j],max(g[j],st[j]*3)) for j in i if np.isfinite(z[j])]
        if not bad: break
        B=np.array(bad); left=np.ones(len(B),bool); C=[];R=[]
        for i in np.argsort(-B[:,3]):                                # 先处理最厉害的；半径随突变大小
            if not left[i]: continue
            r=float(np.clip(5+75*B[i,3],6.5,24))*(1+.35*min(it,3)); C.append(B[i,:3]); R.append(r); left&=~((np.hypot(*(B[:,:2]-B[i,:2]).T)<r*.55)&(abs(B[:,2]-B[i,2])<3))
        C,R=np.array(C),np.array(R); n=len(C); lab=np.arange(n)       # 相互重叠的圆并成一区
        for a in range(n):
            for b in range(a):
                if np.hypot(*(C[a,:2]-C[b,:2]))<R[a]+R[b]+11 and abs(C[a,2]-C[b,2])<6: lab[lab==lab[a]]=lab[b]
        sd=np.vstack([np.c_[X[:,:2],z] for r,o,u,X,z in prof]); Zs=[]
        for l in np.unique(lab):
            j=lab==l; s=sd[(cKDTree(C[j][:,:2]).query(sd[:,:2])[0]<R[j].max()+4)]; s=s[np.min(abs(s[:,2:]-C[j][None,:,2]),1)<4]; Zs.append(Zone(T,C[j],R[j],s))
        ch=bend(M,Zs,T,log); changed|=ch; apply_rest(D,M,I,Zs); allz+=Zs; mx=[np.abs(z.dz[z.ok]).max() if z.ok.any() else 0 for z in Zs]; log("修顺第",it+1,"轮：突变点",len(B),"处理区",len(Zs),"最大升降 %.2f m"%max(mx),"改动网格",len(ch))
    return allz,changed
REST={}
def apply_rest(D,M,I,Zs):
    """实例、护栏骨架、移动路径、路灯随路面升降；首次调用时读入，最后由 save_rest 写出"""
    if not REST: REST.update(G=cb.read_guards(D+"guards.bin"),mv=cb.read_move(D+"city_move.bin"),path=open(D+"city_path.bin","rb").read())
    for k,A in I.items():
        if len(A) and k[:2] not in("B_","R_","S_"): A[:,2]+=100*shift(A[:,:3].astype(float)/100,Zs)
    for nm,L in REST["G"]:
        for j,q in enumerate(L):
            c=q[:,[0,1,4]]/100.; d=shift(c,Zs)
            if not(np.abs(d)>.002).any(): continue
            s=np.r_[0,np.cumsum(np.hypot(*np.diff(c[:,:2],axis=0).T))]; t=np.unique(np.r_[s,np.linspace(0,s[-1],max(2,int(s[-1]/.8)+1))]); t=t[np.r_[True,np.diff(t)>.05]]; t[-1]=s[-1]; q=np.c_[[np.interp(t,s,q[:,x]) for x in range(5)]].T; q[:,4]+=100*shift(q[:,[0,1,4]]/100.,Zs); L[j]=q
    L,tail,nt=REST["mv"]
    for j,q in enumerate(L):
        c=q.astype(float)/100; d=shift(c,Zs)
        if not(np.abs(d)>.002).any(): continue
        near_=np.zeros(len(c),bool)
        for z in reach(c,Zs): near_|=z.inside(c[:,:2])
        out=[c[0]]
        for a,b,x,y in zip(c,c[1:],near_,near_[1:]): n=max(1,int(np.hypot(*(b-a)[:2])/1.)) if x or y else 1; out+=[a+(b-a)*k/n for k in range(1,n+1)]
        c=np.array(out); c[:,2]+=shift(c,Zs); L[j]=(c*100).astype("f4")
    import struct
    b=bytearray(REST["path"]); n,=struct.unpack_from("<i",b,4); a=np.frombuffer(b,"<f4",n*3,12).reshape(-1,3); a[:,2]+=100*shift(a.astype(float)/100,Zs,9.); REST["path"]=bytes(b)
def save_rest(O):
    cb.write_guards(O+"guards.bin",REST["G"]); cb.write_move(O+"city_move.bin",*REST["mv"]); open(O+"city_path.bin","wb").write(REST["path"])
def fit_routes(D,O,M):
    """路线高程改成真实路面高度（平面位置、宽度、目标车速不变）"""
    T=road_tris(M); R={}
    for r in(1,3,7,9,10):
        A=cb.read_route(D+f"route{r}.bin"); X=A[:,:3].astype(float)/100; _,_,u,P,z=profile(T,lines(D,lat=(0,),names=(r,)))[0]; Q=np.vstack([X,X[:1]]); s=np.r_[0,np.cumsum(np.hypot(*np.diff(Q[:,:2],axis=0).T))][:-1]; ok=np.isfinite(z); h=np.interp(s,u[ok],z[ok],period=s[-1]+np.hypot(*(X[0]-X[-1])[:2])); R[r]=round(float(abs(h-X[:,2]).max()),2); A[:,2]=h*100; cb.write_route(O+f"route{r}.bin",A)
    return R
def ground(M):
    """能站人、摆东西的朝上地面（米）"""
    T=np.vstack([m.tri() for k,m in M.items() if k.startswith(("W_road","W_junction","W_side","W_jdeck","W_deck","W_terrain"))]).astype(float)/100; n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); return T[n[:,2]>.5*np.linalg.norm(n,axis=1)+1e-9]
def gap(T,P):
    """脚下最近一层地面到各点的高差"""
    I,Z=heights(T,P[:,:2]); d=P[I,2]-Z; g=np.full(len(P),9e9); o=np.argsort(-abs(d)); g[I[o]]=d[o]; return g
def reseat(Ta,Ia,M,I,Zs):
    """修顺区里原来贴地（±5 cm）的实例，修后若离开地面 1.5 cm 以上，重新落到原来的间隙"""
    Tb=ground(M); R={}
    for k,A in I.items():
        if k[:2] in("B_","R_","S_") or not len(A): continue
        P=Ia[k][:,:3].astype(float)/100; j=np.flatnonzero(np.min([(np.hypot(P[:,0,None]-z.C[:,0],P[:,1,None]-z.C[:,1])-z.R-10).min(1) for z in Zs],0)<0)
        if not len(j): continue
        a=gap(near(Ta,P[j]),P[j]); j,a=j[abs(a)<.05],a[abs(a)<.05]
        if not len(j): continue
        Q=A[j,:3].astype(float)/100; d=gap(near(Tb,Q),Q)-a; w=(abs(d)>.015)&(abs(d)<.8); A[j[w],2]-=100*d[w]
        if w.any(): R[k]=int(w.sum())
    return R
