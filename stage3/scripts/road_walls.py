"""护墙、挡墙、桥底、人行道、立柱、灯带：全部从路面外沿这一条线扫出来。在 road_surf.py 之后、road_marks.py 之前跑。
护墙内侧墙脚就是路面外沿的顶点，没有第二条线，所以不会悬空、不会被淹、不会错开。分叉口两侧护墙逐渐变薄、背靠背收拢。
外沿按 200 m 方格切断，每格独立分段、起名，所以改一处路只会改到那几格的网格。
用法 road_walls.py 数据目录 raw目录。米，y 用引擎方向。"""
import sys,os,struct,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, shapely, citybin as cb, seal_road as sr; from fast_heights import heights
from collections import defaultdict,Counter
from scipy.spatial import cKDTree
W,SEG,CH,TILE=.35,2.5,24,200.; PR=[(0,-.1),(0,.5),(.06,.58),(.29,.58),(.35,.5),(.35,-1.2)]
T0=time.time(); say=lambda *a:print("[%4.0fs]"%(time.time()-T0),*a,flush=True)
cr=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
def nrm(v): return v/np.maximum(np.linalg.norm(v,axis=-1),1e-9)[...,None]
def boundary(M):
    T=np.concatenate([m.tri() for k,m in M.items() if sr.ROAD(k)]).astype(float)/100; _,ix,iv=np.unique(np.round(T*500).astype(np.int64).reshape(-1,3),axis=0,return_index=True,return_inverse=True); X=T.reshape(-1,3)[ix]; F=iv.reshape(-1,3); E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); S=np.sort(E,1); key=S[:,0]*len(X)+S[:,1]; _,inv,c=np.unique(key,return_inverse=True,return_counts=True); E=E[c[inv.ravel()]==1]; nx=defaultdict(list); [nx[a].append(b) for a,b in E.tolist()]; return T,X,nx
def loops(X,nx):
    """外沿 → 首尾相接的环（点号）；遇到公共点靠外侧走"""
    nx=dict(nx); inn=Counter(b for L in nx.values() for b in L)
    for a in [a for a,L in nx.items() if len(L)==2 and not inn[a]]:       # 个别边方向反了：掉个头
        for b in nx[a]:
            if inn[b]==2 and b not in nx: nx[a]=[k for k in nx[a] if k!=b]; nx[b]=[a]; break
    used=set(); out=[]
    for s in list(nx):
        for b in nx[s]:
            if (s,b) in used: continue
            c=[s]; e=(s,b)
            while e not in used:
                used.add(e); c.append(e[1]); q=[k for k in nx.get(e[1],[]) if (e[1],k) not in used]
                if not q: break
                if len(q)>1: d=X[e[1]]-X[e[0]]; q.sort(key=lambda k:np.arctan2(cr(d[:2],(X[k]-X[e[1]])[:2]),d[:2]@(X[k]-X[e[1]])[:2]))
                e=(e[1],q[0])
            assert c[0]==c[-1],("外沿没有闭合",X[c[0]],X[c[-1]]); out.append(X[c])
    return out
def rows(P,closed):
    """外沿 → 骨架行 E、朝外方向 D（外沿有向：路面在右手侧固定一边；折角处按斜接放大，尖角处分几步转过去）"""
    Q=[P[0]]
    for a,b in zip(P,P[1:]):
        h=np.linalg.norm(b-a)
        if h<.02: continue
        m=int(np.ceil(h/1.25)); Q+=[a+(b-a)*k/m for k in range(1,m+1)]
    Q=np.array(Q)
    if closed: Q[-1]=Q[0]
    t=nrm(np.diff(Q[:,:2],axis=0)); n=np.c_[-t[:,1],t[:,0]]; m=len(Q); E=[];D=[]
    for i in range(m):
        if not closed and i in(0,m-1): E.append(Q[i]); D.append(n[0 if i==0 else -1]); continue
        p,q=(i-1)%(m-1),i%(m-1); a=np.arctan2(cr(n[p],n[q]),(n[p]*n[q]).sum())
        if abs(a)>.6 and not(closed and i in(0,m-1)):                    # 尖角：在 3 cm 内转过去
            k=int(np.ceil(abs(a)/.4))
            for x in range(k+1): u=(x/k-.5)*.03; f=a*x/k; E.append(Q[i]+(np.r_[t[p],0]*u if u<0 else np.r_[t[q],0]*u)); D.append(np.array([np.cos(f)*n[p][0]-np.sin(f)*n[p][1],np.sin(f)*n[p][0]+np.cos(f)*n[p][1]]))
        else: d=nrm(n[p]+n[q]); E.append(Q[i]); D.append(d/max(d@n[q],.8))
    return np.array(E),np.array(D)
class Mesh:
    def __init__(s): s.d=defaultdict(list)
    def add(s,m,V,F,col=(255,255,255,255),smooth=True):
        V=np.asarray(V,float); F=np.asarray(F,int); a=np.linalg.norm(np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]),axis=1); F=F[a>1e-7]
        if not len(F): return
        n=-np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]])
        if smooth: N=np.zeros_like(V); [np.add.at(N,F[:,k],n) for k in range(3)]
        else: V=V[F].reshape(-1,3); N=np.repeat(n,3,0); F=np.arange(len(V)).reshape(-1,3)
        s.d[m].append((V*100,nrm(N),np.tile(np.array(col,float),(len(V),1)),F))
    def strip(s,m,A,B,toward,col=(255,)*4):
        """两条线之间的面；toward：每行应朝向的方向"""
        n=len(A); i=np.arange(n-1); F=np.vstack([np.c_[i,i+1,n+i+1],np.c_[i,n+i+1,n+i]]); V=np.vstack([A,B]); f=-np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]); w=np.tile((toward[:-1]+toward[1:])/2,(2,1)); s.add(m,V,F if (f*w).sum()>0 else F[:,::-1],col)
    def mesh(s,name,col=1,nan=1):
        q=cb.Mesh(name,col,nan)
        for m,L in s.d.items(): o=np.cumsum([0]+[len(l[0]) for l in L]); q.S.append([m,np.vstack([l[0] for l in L]).astype("f4"),np.vstack([l[1] for l in L]).astype("f4"),np.zeros((o[-1],2),"f4"),np.vstack([l[2] for l in L]).round().astype("u1"),np.vstack([l[3]+k for l,k in zip(L,o)]).astype("i4")])
        return q
STAND=[]; METAL=(140,148,153,107)
def guard(name,R,cap,col=1,nan=1,cc=(255,)*4,mc=METAL):
    """一块护栏：R 为骨架行（米）E.xy D.xy Z；cap 两端是否封口"""
    g=Mesh(); E,D,Z=R[:,:2],R[:,2:4],R[:,4]; d3=np.c_[D,np.zeros(len(D))]; up=np.tile([0,0,1.],(len(E),1)); at=lambda x,h:np.c_[E+D*x,Z+h]; out=(-d3,-d3+up,up,d3+up,d3)
    for (a,b),w in zip(zip(PR,PR[1:]),out): g.strip("Concrete",at(*a),at(*b),w,cc)
    for h in(.80,1.02):
        th=np.arange(6)*np.pi/3
        for k in range(6): a,b=th[k],th[(k+1)%6]; m=(a+th[k]+np.pi/3)/2; g.strip("Metal",at(.17+.05*np.cos(a),h+.05*np.sin(a)),at(.17+.05*np.cos(b),h+.05*np.sin(b)),d3*np.cos(m)+up*np.sin(m),mc)
    for e,s in((0,-1),(-1,1)):
        if cap[e]:
            x=np.array([at(*p)[e] for p in PR]); f=np.array([[0,1,4],[0,4,5],[1,2,3],[1,3,4]]); j=1 if e==0 else -2; tn=(at(0,0)[e]-at(0,0)[j]); n=-np.cross(x[1]-x[0],x[4]-x[0]); g.add("Concrete",x,f if n@tn>0 else f[:,::-1],cc,False)
    return g.mesh(name,col,nan)
def runs(k):
    i=np.flatnonzero(k); return np.split(i,np.flatnonzero(np.diff(i)>1)+1) if len(i) else []
def tile(p): return tuple(np.floor(np.asarray(p)[:2]/TILE).astype(int))
def main():
    D,Rw=[x.rstrip("/")+"/" for x in sys.argv[1:3]]; M=cb.read_mesh(D+"city_mesh.bin"); raw=cb.read_mesh(Rw+"city_mesh.bin"); I=cb.read_inst(D+"city_inst.bin"); T,X,nx=boundary(M); old=ground(M); LP=loops(X,nx); say("外沿环",len(LP),"长 %.1f km"%(sum(np.linalg.norm(np.diff(P,axis=0),axis=1).sum() for P in LP)/1000))
    G=cb.read_guards(D+"guards.bin"); gb=open(D+"guards.bin","rb").read(); cut_=gb.rfind(b"SAGC"); cl=np.frombuffer(gb[cut_+4:],"u1") if cut_>0 else np.ones(sum(len(L) for _,L in G),"u1"); segs=[q[:,[0,1,4]].astype(float)/100 for _,L in G for q in L]; KP=np.array([q.mean(0) for q in segs]); oldg=np.vstack([np.c_[[np.interp(np.linspace(0,1,9),np.linspace(0,1,len(q)),q[:,k]) for k in range(3)]].T for q in segs]); oldt=cKDTree(oldg); Z1=[1,1,.3]
    # ---- 哪些外沿不立墙：行车线穿过的、施工封闭挡着的
    LN=np.vstack(lanes(D)); wc=M["W_close"].tri().mean(1)/100 if "W_close" in M else np.zeros((0,3)); chains=[]; opened=[]; lt=cKDTree(LN)
    for P in LP:
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
        if s[-1]<3: say("很小的环，不立墙 %.2f m"%s[-1],P[0].round(1).tolist()); continue
        keep=np.ones(len(P)-1,bool); mid=(P[1:]+P[:-1])/2; far=oldt.query(mid*1.)[0]>1.3
        if far.any():
            f=np.flatnonzero(far); d1=lt.query(mid[f])[0]; d2=cKDTree(wc).query(mid[f])[0] if len(wc) else np.full(len(f),99.); keep[f[(d1<.6)|(d2<9)]]=False
        for r in runs(~keep): opened.append((round(float(s[r[-1]+1]-s[r[0]]),1),mid[r[len(r)//2]].round(1).tolist()))
        if keep.all(): chains.append((P,True)); continue
        k0=int(np.flatnonzero(~keep)[0]); P=np.vstack([P[:-1][k0:],P[:-1][:k0],P[:-1][k0:k0+1]]); keep=np.roll(keep,-k0)
        for r in runs(keep):
            if s[-1] and np.linalg.norm(np.diff(P[r[0]:r[-1]+2],axis=0),axis=1).sum()>.6: chains.append((P[r[0]:r[-1]+2],False))
    say("护墙链",len(chains),"不立墙的缺口",opened)
    # ---- 外沿的朝外一侧（全图同一个手性，抽样确认）
    E0=np.array([(P[i],P[i+1]) for P,_ in chains for i in range(0,len(P)-1,37)]); t=nrm((E0[:,1]-E0[:,0])[:,:2]); n=np.c_[-t[:,1],t[:,0]]; m_=E0.mean(1); J,Z=heights(T,m_[:,:2]+n*.03); hit=np.zeros(len(m_),bool); hit[J[abs(Z-m_[J,2])<.3]]=True; assert hit.mean()<.02 or hit.mean()>.98,hit.mean(); flip=hit.mean()>.5
    bs=np.vstack([np.stack([P[:-1],P[1:]],1) for P in LP]); bt=shapely.STRtree(shapely.linestrings(bs[:,:,:2])); bz=bs[:,:,2].mean(1); terr=up(M["W_terrain"].tri().astype(float)/100)
    def hat(P,z): J,Z=heights(terr,P); h=np.full(len(P),-99.); k=Z<z[J]+3; np.maximum.at(h,J[k],Z[k]); return h
    def gap(E,n,lim):
        """朝外方向上到另一条同层外沿的距离"""
        r=np.full(len(E),lim); ray=shapely.linestrings(np.stack([E[:,:2]+n*.004,E[:,:2]+n*lim],1)); a,b=bt.query(ray,predicate="intersects"); k=(abs(bz[b]-E[a,2])<1.8)&(shapely.distance(shapely.points(E[a,:2]),bt.geometries[b])>.0015); a,b=a[k],b[k]; x=shapely.distance(shapely.intersection(ray[a],bt.geometries[b]),shapely.points(E[a,:2])); np.minimum.at(r,a,x); return r
    pv=np.concatenate([m.tri(("Paver",)) for k,m in raw.items() if k.startswith("W_side")]).astype(float)/100; pt=shapely.STRtree(shapely.polygons(pv[:,:,:2])); pz=pv[:,:,2].mean(1); led=[(s[1][s[5]].mean(1)/100,s[4][s[5][:,0]]) for k,m in M.items() if k.startswith("W_led") for s in m.S]; lc=np.vstack([x for x,_ in led]); lk=np.vstack([x for _,x in led]); ltr=cKDTree(lc)
    kt=cKDTree(KP*Z1); new=[]; cls=[]; post=[]; deck=defaultdict(Mesh); side=defaultdict(Mesh); lite=defaultdict(Mesh); num=Counter(); AE=[]; AN=[]; thin=0; walk=0.
    if flip: chains=[(P,c) for P,c in chains]
    for P,closed in chains:
        E,Dn=rows(P,closed); Dn=-Dn if flip else Dn; n=nrm(Dn); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(E,axis=0),axis=1))]; g=gap(E,n,8.); w=np.clip(g/2-.01,.02,W)
        for i in np.flatnonzero(w<W): w=np.where(abs(s-s[i])<.6,np.minimum(w,w[i]+(W-.02)*abs(s-s[i])),w)
        if closed: w[0]=w[-1]=min(w[0],w[-1])
        thin+=int((w<W-.01).sum()); z=E[:,2]; R=np.c_[E[:,:2],Dn*(w/W)[:,None],z]; o_=E[:,:2]+R[:,2:4]*W; h=hat(o_+n*.8,z); bot=np.where(z-h<7,np.minimum(h-1.2,z-1.2),z-1.2); d3=np.c_[Dn,0*s]; AE.append(E); AN.append(n)
        pj,pk=pt.query(shapely.points(E[:,:2]+n*1.6),predicate="dwithin",distance=.05); has=np.zeros(len(E),bool); has[pj[abs(pz[pk]-z[pj])<2.2]]=True; wd=np.where(g<8,np.minimum(3.2,g-.8),3.2); i=np.flatnonzero(has)
        for x,y in zip(i,i[1:]):                                          # 断口不到 14 m 的接成一条，灯和导向牌才不会悬空
            if y-x>1 and s[y]-s[x]<14: has[x:y]=True
        has&=wd>1.1; hang=(z-h>5); q_,j_=ltr.query(np.c_[E[:,:2]+n*.37,z-.54]); glow=hang&(q_<2.2)
        cut=np.flatnonzero((np.floor(E[1:,:2]/TILE)!=np.floor(E[:-1,:2]/TILE)).any(1))+1; cut=np.unique(np.r_[0,cut,len(E)-1])      # 过方格线就断开
        if len(cut)>2: cut=np.array([c for k,c in enumerate(cut) if k in(0,len(cut)-1) or (s[c]-s[0]>1.2 and s[-1]-s[c]>1.2)]); cut=cut[np.r_[True,np.diff(s[cut])>1.2]]; cut[-1]=len(E)-1
        for a,b in zip(cut,cut[1:]):
            t_=tile((E[a]+E[b])[:2]/2 if b-a<3 else E[(a+b)//2]); sl=slice(a,b+1); r=R[sl]; l=s[sl]-s[a]; ns=max(1,round(l[-1]/SEG)); c=np.unique([int(abs(l-x).argmin()) for x in np.linspace(0,l[-1],ns+1)]); L=[r[x:y+1] for x,y in zip(c,c[1:])]
            dd,j=kt.query(np.array([q[:,[0,1,4]].mean(0)*Z1 for q in L])); K=np.where(dd<3,cl[j],1)
            for x in range(0,len(L),CH):
                q=L[x:x+CH]; nm="W_guard_%d_%d_%d"%(*t_,num[t_]); num[t_]+=1; cp=(not closed and a==0 and x==0,not closed and b==len(E)-1 and x+CH>=len(L)); new.append((nm,q)); M[nm+"~"]=guard(nm,np.vstack([q[0]]+[y[1:] for y in q[1:]]),cp); cls+=K[x:x+CH].tolist()
            for x in np.linspace(0,l[-1],max(2,round(l[-1]/3)+1))[:-1]+min(1.5,l[-1]/max(1,round(l[-1]/3))/2):                    # 立柱等距
                v=[np.interp(x,l,r[:,k]) for k in range(5)]
                if np.hypot(v[2],v[3])>.6: post.append((v[0]+v[2]*.17,v[1]+v[3]*.17,v[4]+.5,np.degrees(np.arctan2(-v[3],v[2]))))
            K_=deck[t_]; ix=np.arange(a,b+1); K_.strip("Concrete",np.c_[E[ix,:2],z[ix]-1.2],np.c_[o_[ix],z[ix]-1.2],np.tile([0,0,-1.],(len(ix),1)))
            for q in runs(bot[ix]<z[ix]-1.21):
                q=ix[np.arange(max(q[0]-1,0),min(q[-1]+2,len(ix)))]; K_.strip("Concrete",np.c_[o_[q],z[q]-1.15],np.c_[o_[q],np.minimum(bot[q],z[q]-1.2)],d3[q]) if len(q)>1 else None
            for q in runs(glow[ix]):
                q=ix[q]
                if len(q)>2: y=o_[q]+n[q]*.02; lite[t_].strip("Glow",np.c_[y,z[q]-.38],np.c_[y,z[q]-.70],d3[q],tuple(lk[j_[q[len(q)//2]]]))
            for q in runs(has[ix]):
                q=ix[q]
                if len(q)<3: continue
                S_=side[t_]; u=np.c_[o_[q]+n[q]*.005,z[q]+.12]; v=np.c_[E[q,:2]+n[q]*wd[q][:,None],z[q]+.12]; hh=hat(v[:,:2]+n[q]*.5,z[q]); bb=np.where(z[q]-hh>7,z[q]-.5,np.minimum(hh-.8,z[q]-.5)); f=np.c_[v[:,:2],bb]; S_.strip("Paver",u,v,np.tile([0,0,1.],(len(q),1))); S_.strip("Concrete",v,f,np.c_[n[q],0*z[q]]); S_.strip("Concrete",np.c_[u[:,:2],z[q]-.5],np.c_[v[:,:2],z[q]-.5],np.tile([0,0,-1.],(len(q),1)))
                for e,j in((0,1),(-1,-2)):                                # 两端封口（过方格线的接头不封）
                    if (e==0 and q[0]>0 and has[q[0]-1]) or (e and q[-1]<len(E)-1 and has[q[-1]+1]): continue
                    x=np.array([u[e],v[e],f[e],np.r_[u[e,:2],bb[e]]]); tn=u[e]-u[j]; F=np.array([[0,1,2],[0,2,3]]); nn=-np.cross(x[1]-x[0],x[2]-x[0]); S_.add("Concrete",x,F if nn@tn>0 else F[:,::-1],smooth=False)
                STAND.extend(((u+v)/2)[2:-2]); walk+=s[q[-1]]-s[q[0]]
    AE=np.vstack(AE); AN=np.vstack(AN); at=cKDTree(AE*Z1); a2=cKDTree(AE[:,:2]); say("护墙块",len(new),"段",len(cls),"撞不动",int(sum(cls)),"立柱",len(post),"收薄的行",thin,"人行道 %.1f km"%(walk/1000))
    # ---- 桥底：路面三角下移 1.2 m；埋在土里的不要
    c=T.mean(1); q=T.reshape(-1,3); h=hat(q[:,:2],q[:,2]).reshape(-1,3); hid=(h>T[:,:,2]-1.1).all(1); t=T[~hid]-[0,0,1.2]; ti=np.floor(t.mean(1)[:,:2]/TILE).astype(int)
    for k in np.unique(ti,axis=0): V=t[(ti==k).all(1)][:,::-1].reshape(-1,3); v,j=np.unique(np.round(V,4),axis=0,return_inverse=True); deck[tuple(k)].add("Concrete",v,j.reshape(-1,3))
    say("桥底三角",len(t),"埋在土里省掉",int(hid.sum()))
    # ---- 拿掉旧的
    wires=defaultdict(list); gone=Counter()
    for k in list(M):
        if k.endswith("~"): continue
        if "guard" in k or k=="W_jdeck" or k.startswith(("W_deck","W_led")): gone[k.split("_")[1].rstrip("0123456789")]+=len(M[k].tri()); M.pop(k); continue
        if k.startswith("W_side"):
            S=[s for s in M[k].S if s[0]=="Paint"]; gone["side"]+=len(M[k].tri())-sum(len(s[5]) for s in S); M[k].S=S
            if not S: M.pop(k)
    for k in [k for k in M if k.endswith("~")]: m=M.pop(k); M[m.name]=m
    for pre,d,co in(("W_deck",deck,1),("W_side",side,1),("W_led",lite,0)):
        for t_,g in d.items():
            nm="%s_%d_%d"%(pre,*t_); m=g.mesh(nm,co,1)
            if m.S: M[nm]=m
    def drop(k,f):
        r=0
        for s in M[k].S:
            c=s[1][s[5]].astype(float)/100; kill=f(c,s[0]); r+=int(kill.sum()); F=s[5][~kill]; u,iv=np.unique(F,return_inverse=True); s[1],s[2],s[3],s[4]=[x[u] for x in s[1:5]]; s[5]=iv.reshape(-1,3).astype("i4")
        M[k].S=[s for s in M[k].S if len(s[5])]; return r
    Rt=up(T); Ut=shapely.union_all(shapely.polygons(Rt[:,:,:2])) if False else None
    def inroad(c,lo=-.3,hi=2.2,m_=.05):
        """落在路面里的面（贴着外沿 m_ 以内的不算）"""
        o=np.zeros(len(c),bool); q=np.concatenate([c,c.mean(1)[:,None]],1).reshape(-1,3); J,Z=heights(Rt,q[:,:2]); d=q[J,2]-Z; j=np.unique(J[(d>lo)&(d<hi)])
        if len(j): e,_=bt.query_nearest(shapely.points(q[j,:2]),return_distance=False,all_matches=False); x=shapely.distance(shapely.points(q[j[e],:2]),bt.geometries[_]); o[np.unique(j[e][x>m_]//4)]=True
        return o
    def patch(c,mt):
        """给旧路沿、旧桥底、旧人行道打的补丁"""
        m=c.mean(1); d,j=a2.query(m[:,:2],distance_upper_bound=60); ok=np.isfinite(d); j=np.where(ok,j,0); dd,jj=at.query(m*Z1); e=AE[jj]; lat=((m-e)[:,:2]*AN[jj]).sum(1); dz=m[:,2]-e[:,2]; hz=np.hypot(*(m-e)[:,:2].T); nz=np.cross(c[:,1]-c[:,0],c[:,2]-c[:,0]); vert=abs(nz[:,2])<.3*np.linalg.norm(nz,axis=1); near=hz<1.4
        k=near&(lat>-.3)&(lat<.6)&(dz<1.4)&(dz>-9)&(mt!="Ground"); k|=(hz<4)&(lat>.2)&(lat<3.4)&(abs(dz-.12)<.35)&(mt=="Paver"); k|=(hz<4)&(lat>2.9)&(lat<3.4)&vert&(dz<.3)&(dz>-3)&(mt=="Concrete"); return k|inroad(c,-1.7,2.2)
    ns=sum(drop(k,patch) for k in [k for k in M if k.startswith("W_seal")]); nw=sum(drop(k,lambda c,m:inroad(c,-.2,3.)) for k in [k for k in M if k.startswith(("W_wall","W_mural"))])
    for k in [k for k,m in M.items() if not m.S]: M.pop(k)
    say("拿掉旧三角",dict(gone),"旧补丁",ns,"伸进路里的挡墙",nw)
    # ---- 地形让位：冒出路面的地形往下压
    s=M["W_terrain"].S[0]; low=0
    for _ in range(12):
        F=s[5]; t=s[1][F].astype(float)/100; q=np.vstack([X,c]); lo=t[:,:,:2].min(1); J,Z=heights(np.dstack([t[:,:,:2],np.repeat(np.arange(len(t))[:,None],3,1)]),q[:,:2]); f=np.round(Z).astype(int); a=t[f]; e1,e2=a[:,1]-a[:,0],a[:,2]-a[:,0]; w=q[J]-a[:,0]; de=cr(e1,e2); zt=a[:,0,2]+cr(w,e2)/de*e1[:,2]+cr(e1,w)/de*e2[:,2]; x=zt-q[J,2]; k=(x>-.12)&(x<2.5)
        if not k.any(): break
        cut=np.zeros(len(s[1])); [np.maximum.at(cut,F[f[k],v],(x[k]+.25)*100) for v in range(3)]; s[1]=s[1].copy(); s[1][:,2]-=cut.astype("f4"); low=max(low,cut.max())
    say("地形压低轮数",_,"最大一次 %.0f cm"%low)
    I["F_post"]=np.array([[x*100,y*100,z*100,a,0,1,1,1,1,1,1] for x,y,z,a in post],"f4")
    # ---- 贴地的东西随新地面升降；原来在路外、现在被圆角盖住的挪到新护墙外
    nw_=ground(M); Eo=np.vstack(segs); to=cKDTree(Eo[:,:2]*1.); mv={}; lost=[]; stand=np.array(STAND); st=cKDTree(stand); busy=set(); e0=cKDTree(Eo*Z1)
    def lift(P):
        d=np.zeros(len(P)); c=np.flatnonzero(at.query(P*Z1)[0]<4.4)
        if len(c): a,b=under(old,P[c]),under(nw_,P[c],1.2); k=np.isfinite(a)&(abs(a)<.12)&np.isfinite(b); d[c[k]]=b[k]-a[k]; k=np.isfinite(a)&(abs(a)<.12)&~np.isfinite(b); lost.extend(P[c[k]].round(1).tolist())
        return d
    for k,A in I.items():
        if k[:2] in("B_","R_","S_","M_","T_","P_","J_","G_") or k in("F_post","F_drain","F_manhole") or not len(A): continue
        P=A[:,:3].astype(float)/100; d1,j1=at.query(P*Z1); d2,j2=e0.query(P*Z1); hang=(d2<1.4)&(d1<4) if k in("F_chevron","F_lamp","V_vine") else np.zeros(len(P),bool); hang&=abs(Eo[j2,2]-P[:,2])<2.5; d=np.zeros(len(P))
        o=np.flatnonzero(d1<14); J,Z=heights(Rt,P[o,:2]); q=o[np.unique(J[(P[o[J],2]-Z>-1.)&(P[o[J],2]-Z<2.)])] if len(o) else o
        if len(q):
            q=q[d1[q]>.03]; e=AE[j1[q]]; off={"V_tree":2.,"V_bush":2.2,"F_note":.74,"F_lamp":.75,"F_chev":.75}.get(k[:6],1.7); P0=P[q].copy(); P[q,:2]=e[:,:2]+AN[j1[q]]*off; A[q,:2]=P[q,:2]*100; d[q]=e[:,2]+(0 if k[:2]=="V_" else .12)-P[q,2]; mv["挪出路面 "+k]=len(q); hang[q]=False
        r=np.ones(len(P),bool); r[q]=False; r&=~hang; x=np.flatnonzero(r); d[x]=lift(P[x]); d[hang]=AE[j1[hang],2]-Eo[j2[hang],2]
        if k[:2]=="H_":                                                # 站在旧的错位人行道上的行人：挪到最近的新铺装上
            x=np.flatnonzero((d1<4.4)&~np.isfinite(under(nw_,P+np.c_[0*d,0*d,d],.3))&np.isfinite(under(old,A[:,:3].astype(float)/100,.3)))
            for j in x:
                for y in np.atleast_1d(st.query(P[j],k=min(60,len(stand)))[1]):
                    if y not in busy: break
                busy|=set(st.query_ball_point(stand[y],.9)); mv["挪动 "+k]=mv.get("挪动 "+k,0)+1; A[j,:2]=stand[y,:2]*100; d[j]=stand[y,2]-P[j,2]
        A[:,2]+=100*d; j=abs(d)>.004
        if j.any(): mv[k]=(int(j.sum()),round(float(abs(d).max()*100),1))
    L,t2,nt=cb.read_move(D+"city_move.bin")
    for q in L: q[:,2]+=(100*lift(q.astype(float)/100)).astype("f4")
    cb.write_guards(D+"guards.bin",[(n,[(q*[100,100,1,1,100]).astype("f4") for q in L_]) for n,L_ in new]); open(D+"guards.bin","ab").write(b"SAGC"+np.array(cls,"u1").tobytes()); cb.write_move(D+"city_move.bin",L,t2,nt); cb.write_inst(D+"city_inst.bin",I); cb.write_mesh(D+"city_mesh.bin",M); cb.write_static(D,M); say("随地面升降（个数, 最大 cm）",mv,"脚下没地面了",len(lost),lost[:30])
def lanes(D):
    import smooth_all as sa; return [P/100 for P in sa.net(D+"roadnet.bin")]
def up(T): n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); return T[n[:,2]>.5*np.linalg.norm(n,axis=1)+1e-9]
def ground(M): return up(np.concatenate([m.tri(("Paver","Asphalt","Concrete","Ground")) for k,m in M.items() if k.startswith(("W_road","W_junction","W_side","W_seal","W_terrain"))]).astype(float)/100)
def under(T,P,r=1.): I,Z=heights(T,P[:,:2]); d=Z-P[I,2]; k=abs(d)<r; o=np.full(len(P),np.nan); j=np.argsort(-abs(d[k])); o[I[k][j]]=d[k][j]; return o
if __name__=="__main__": main()
