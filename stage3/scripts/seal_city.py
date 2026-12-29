"""场景封闭补丁：seal_city.py 输入Data目录 输出Data目录（可相同）。已处理过（含 W_seal_ 网格）直接退出。
1. 路面与护墙已由 road_surf.py、road_walls.py 做好，这里只把路线高程贴上去。
2. 翻正朝里的面：桥墩盖梁、门式墩、轨道侧条、雨棚、井盖、弯道牌箭头、彩绘墙。
3. 新增带碰撞的封口网格 W_seal_*：无护栏路板的侧面；地形东缘断面接成入江山坡；挡墙与护坡的开边向下接到地面。
4. 用审计射线找仍能看到背面的薄面，补同位置的反向面（材质、颜色、UV 相同，单面剔除，不会闪烁）。"""
import sys,os,shutil,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_road as sr, seal_audit as sa, seal_shape as sh
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter
def flip(q,i):
    """翻转第 i 批三角形（顶点拆开，法线取反）"""
    F=q[5].copy(); i=np.asarray(i); i=np.flatnonzero(i) if i.dtype==bool else i
    if not len(i): return 0
    f=F[i][:,::-1]; o=len(q[1]); v=f.ravel(); q[1]=np.vstack([q[1],q[1][v]]); n=cb.face(q[1][v],np.arange(len(v)).reshape(-1,3)); q[2]=np.vstack([q[2],np.repeat(n/np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None],3,0).astype("f4")]); q[3]=np.vstack([q[3],q[3][v]]); q[4]=np.vstack([q[4],q[4][v]]); F[i]=(o+np.arange(len(v))).reshape(-1,3); us,fi=np.unique(F,return_inverse=True); q[5]=fi.reshape(-1,3).astype("i4"); q[1],q[2],q[3],q[4]=[q[x][us] for x in(1,2,3,4)]; return len(i)
def sec(m,mt): return next(q for q in m.S if q[0]==mt)
def comps(q):
    """按位置焊接后的连通件编号（逐三角形）"""
    from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    id=np.unique(np.round(q[1]).astype(int),axis=0,return_inverse=True)[1].ravel()[q[5]]; n=id.max()+1; return connected_components(coo_matrix((np.ones(len(id)*2),(np.r_[id[:,0],id[:,1]],np.r_[id[:,1],id[:,2]])),(n,n)),False)[1][id[:,0]]
def fix_facing(M):
    R={}; q=sec(M["M_cap"],"Concrete"); R["M_cap"]=flip(q,np.arange(len(q[5]))); q=sec(M["P_awning"],"Paint"); R["P_awning"]=flip(q,np.arange(len(q[5])))
    q=sec(M["F_manhole"],"Metal"); n=cb.face(q[1],q[5]); R["F_manhole"]=flip(q,(n*q[2][q[5][:,0]]).sum(1)<0)
    q=sec(M["F_chevron"],"Paint"); c=q[1][q[5]].mean(1); n=cb.face(q[1],q[5]); R["F_chevron"]=flip(q,(c[:,1]<-5.2)&(n[:,1]>0))
    q=sec(M["W_mural0"],"Mural"); R["W_mural0"]=flip(q,np.arange(len(q[5]))); q[3]=q[3]*[-1,1]              # 翻面后左右也反，一并改回
    q=sec(M["L_portal"],"Concrete"); k=comps(q); T=q[1][q[5]].astype(float); n=cb.face(q[1],q[5]); c=T.mean(1); w=np.linalg.norm(n,axis=1); ce=np.stack([np.bincount(k,w*c[:,x]) for x in range(3)],1)/np.bincount(k,w)[:,None]; R["L_portal"]=flip(q,((c-ce[k])*n).sum(1)<0)
    q=sec(M["L_beam"],"Metal"); T=q[1][q[5]].astype(float); n=cb.face(q[1],q[5]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; c=T.mean(1); kt=cKDTree(c); d,j=kt.query(c+n*8,k=8,distance_upper_bound=60); bad=np.zeros(len(c),bool)
    for x in range(8): m=np.isfinite(d[:,x]); jj=np.where(m,j[:,x],0); u=((c[jj]-c)*n).sum(1); bad|=m&(u>4)&(u<12)&((n[jj]*n).sum(1)<-.95)              # 看得见的一侧 6~10 cm 外正对着同类面：朝里
    R["L_beam"]=flip(q,bad); return R
class Seal:
    """封口面收集器，按 260 m 分块写成 W_seal_*"""
    def __init__(s): s.d={}
    def add(s,mt,V,F,col=(255,255,255,255),N=None,U=None):
        """V 单位米"""
        V=np.asarray(V,float); F=np.asarray(F,int).reshape(-1,3); c=V[F].mean(1); k=np.floor((c[:,:2]+2100)/260).astype(int)
        for u in np.unique(k,axis=0):
            m=(k==u).all(1); us,fi=np.unique(F[m],return_inverse=True); nm="W_seal_%d_%d"%tuple(u); g=s.d.setdefault(nm,cb.Mesh(nm,1,0)); C=np.asarray(col,"u1"); g.add(mt,V[us]*100,fi.reshape(-1,3),None if N is None else N[us],None if U is None else U[us],C[us] if C.ndim==2 else C)
def edge_slope(M,S,T):
    """地形边缘断面：从边缘向外接山坡入江。路面下方留 2.5 m 以上净空"""
    q=sec(M["W_terrain"],"Ground"); V=q[1].astype(float)/100; lo,hi=V[:,:2].min(0),V[:,:2].max(0); tr=T.mean(1); g=np.random.default_rng(3)
    for ax,val,sg in((0,hi[0],1),(0,lo[0],-1),(1,lo[1],-1),(1,hi[1],1)):
        i=np.abs(V[:,ax]-val)<.01; o=1-ax; t=V[i,o]; z=V[i,2]; t,ix=np.unique(np.round(t,3),return_index=True); z=z[ix]; tt=np.unique(np.r_[t,np.arange(t[0],t[-1],4.)]); zz=np.interp(tt,t,z); D=np.r_[0,1.5,3.5,6,9,12.5,16.5,21,26,32,39,47,56,66,77,89,102,116,131]
        A,B=np.meshgrid(tt,D,indexing="ij"); n1=gaussian_filter(g.standard_normal(A.shape),(5,1.6),mode="nearest"); n1/=n1.std(); sm=gaussian_filter(zz,6,mode="nearest"); f=np.clip(B/9,0,1); Z=np.where(zz[:,None]>-5.5,zz[:,None]*(1-f)+sm[:,None]*f-B*.92-B*.0022*B+n1*np.clip(B/8,0,1)*2.4,zz[:,None]); Z=np.maximum(Z,-6.)
        P=np.zeros(A.shape+(3,)); P[...,o]=A; P[...,ax]=val+sg*B; pts=P[...,:2].reshape(-1,2); road=sr.near(T,pts,8)
        if len(road):                                                # 路面下压低：对路面取样 12 m 内线性放宽
            r=np.concatenate([road.mean(1),*[road[:,k] for k in range(3)]]); d,j=cKDTree(r[:,:2]).query(pts,k=24,distance_upper_bound=26); lim=np.where(np.isfinite(d),r[np.minimum(j,len(r)-1),2]-2.6+np.maximum(d-7,0)*.9,1e9).min(1).reshape(A.shape); lim[:,0]=1e9; lim[:,1:]=lim[:,1:]; Z=np.minimum(Z,np.maximum(lim,-6)); Z[:,0]=zz
        P[...,2]=Z; n,m=A.shape; I=np.arange(n*m).reshape(n,m); F=np.concatenate([np.stack([I[:-1,:-1],I[1:,:-1],I[1:,1:]],-1).reshape(-1,3),np.stack([I[:-1,:-1],I[1:,1:],I[:-1,1:]],-1).reshape(-1,3)]); Q=P.reshape(-1,3); h=Q[F][:,:,2].max(1)-Q[F][:,:,2].min(1); F=F[(Q[F][:,:,2].max(1)>-5.9)]
        nr=cb.face(Q,F); F=np.where((nr[:,2]<0)[:,None],F[:,::-1],F); nr=cb.face(Q,F); N=np.zeros_like(Q); [np.add.at(N,F[:,k],nr) for k in range(3)]; S.add("Ground",Q,F,N=N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None])
ROCK=lambda Q:np.hypot(*(Q[:2,:2].mean(0)-[-870.1,-526.])) <3.5     # 岩壁裂口：用同一种岩土材质缝合
def skirts(M,S,T,inst=None,D=None):
    """挡墙网格的开边（墙端、护坡端头与外沿）向下接到地形；下方有别的路面时不做，交给反向面处理"""
    q=sec(M["W_terrain"],"Ground"); tt=q[1][q[5]].astype(float)/100; nt=0; tm=tt.mean(1); ktr=cKDTree(tm[:,:2]); cand=[]
    for k,m in M.items():
        if not k.startswith("W_wall"): continue
        X=np.vstack([s[1][s[5]] for s in m.S]).astype(float)/100; id=np.unique(np.round(X.reshape(-1,3)*50).astype(int),axis=0,return_inverse=True)[1].reshape(-1,3); E=np.stack([id[:,[0,1]],id[:,[1,2]],id[:,[2,0]]],1).reshape(-1,2); _,inv,ct=np.unique(np.sort(E,1),axis=0,return_inverse=True,return_counts=True); b=np.flatnonzero((ct[inv.ravel()]==1)&(E[:,0]!=E[:,1])); ti,e=b//3,b%3; A=X[ti,e]; B=X[ti,(e+1)%3]; O=X[ti,(e+2)%3]; h=np.hypot(*(B-A)[:,:2].T); g=h>.08; A,B,O,h=A[g],B[g],O[g],h[g]
        cv=[sec(m,"Concrete")[1].astype(float)/100] if any(q[0]=="Concrete" for q in m.S) else []; gs=np.concatenate([np.full(len(q[5]),q[0]=="Ground") for q in m.S])[ti[g]]
        if cv and gs.any(): kt=cKDTree(cv[0]); on=gs&(kt.query(A)[0]<.08)&(kt.query(B)[0]<.08); A,B,O,h,gs=A[~on],B[~on],O[~on],h[~on],gs[~on]     # 护坡内侧边贴着墙背，不需要
        if not len(A): continue
        u=(B-A)[:,:2]/h[:,None]; nrm=np.c_[u[:,1],-u[:,0]]; s=((O-A)[:,:2]*nrm).sum(1); flat=abs(s)<.02; nrm*=np.where(s>0,-1,1)[:,None]; A,B,nrm,gs=A[~flat],B[~flat],nrm[~flat],gs[~flat]
        n=len(A); P=np.vstack([A[:,:2]+nrm*.15,B[:,:2]+nrm*.15,(A+B)[:,:2]/2+nrm*.15]); z0=np.r_[A[:,2],B[:,2],(A+B)[:,2]/2]; near_=sr.near(tt,P,2); I,Z=sr.heights(near_,P); zt=np.full(len(P),np.nan); zt[I]=Z; I,Z=sr.heights(sr.near(T,P,2),P); mid=np.zeros(len(P),bool); c=(Z<z0[I]-.6)&(Z>np.nan_to_num(zt[I],nan=-1e9)-.3); mid[I[c]]=True; zt,mid=zt.reshape(3,n),mid.reshape(3,n).any(0); dep=np.c_[A[:,2],B[:,2]].min(1)-np.nanmin(np.where(np.isnan(zt),1e9,zt),0); ok=~mid&~np.isnan(zt).any(0)&(dep>-.4)&(dep<16)
        for a,b_,nn,rk,z1,z2 in zip(A[ok],B[ok],nrm[ok],gs[ok],np.minimum(zt[0],zt[2])[ok]-.6,np.minimum(zt[1],zt[2])[ok]-.6):
            Q=np.array([a,b_,[*b_[:2],min(z2,b_[2]-.05)],[*a[:2],min(z1,a[2]-.05)]]); F=np.array([[0,1,2],[0,2,3]]); F=F if (cb.face(Q,F)[0,:2]*nn).sum()>0 else F[:,::-1]; cand.append((Q,F,rk,k)); nt+=2     # 护坡边用同一种岩土材质往下接
    if not cand: return 0
    QQ=np.array([c[0] for c in cand]); e=np.r_[QQ[:,0],QQ[:,1]]; pr=cKDTree(e).query_pairs(.06,output_type="ndarray")%len(QQ)      # 首尾相接的裙边算同一条，一起留或一起撤
    from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    own=connected_components(coo_matrix((np.ones(len(pr)),(pr[:,0],pr[:,1])),(len(QQ),len(QQ))),False)[1]; far=sh.prune(M,QQ,own,inst,sa,D) if inst is not None else np.zeros(len(QQ),bool)
    for (Q,F,rk,_),x in zip(cand,far):
        if not x: S.add("Ground" if rk and ROCK(Q) else "Concrete",Q,F)
    return int((~far).sum())*2
def fascia(M,S,T,G):
    """没有护栏遮挡的路面、铺面外缘：补 1.25 m 高的板侧封口，否则能从侧面看进空心的桥板"""
    X=np.vstack([M[k].tri() for k in M if sr.ROAD(k)]).astype(float)/100; id=np.unique(np.round(X.reshape(-1,3)*50).astype(int),axis=0,return_inverse=True)[1].reshape(-1,3); E=np.stack([id[:,[0,1]],id[:,[1,2]],id[:,[2,0]]],1).reshape(-1,2); _,inv,ct=np.unique(np.sort(E,1),axis=0,return_inverse=True,return_counts=True); b=np.flatnonzero((ct[inv.ravel()]==1)&(E[:,0]!=E[:,1])); ti,e=b//3,b%3; A,B,O=X[ti,e],X[ti,(e+1)%3],X[ti,(e+2)%3]
    n=np.linalg.norm(B-A,axis=1); k=np.maximum(1,np.ceil(n/3)).astype(int); r=np.repeat(np.arange(len(A)),k); j=np.concatenate([np.arange(x) for x in k]); a=A[r]+(B-A)[r]*(j/k[r])[:,None]; b=A[r]+(B-A)[r]*((j+1)/k[r])[:,None]; O=O[r]; h=np.hypot(*(b-a)[:,:2].T); m=h>.05; a,b,O,h=a[m],b[m],O[m],h[m]; u=(b-a)[:,:2]/h[:,None]; nn=np.c_[u[:,1],-u[:,0]]; nn*=np.where(((O-a)[:,:2]*nn).sum(1)>0,-1,1)[:,None]; c=(a+b)/2; P=c[:,:2]+nn*.12; ok=np.ones(len(a),bool)
    I,Z=sr.heights(T,P); ok[I[abs(Z-c[I,2])<.7]]=False                 # 外侧还是路面
    q=sec(M["W_terrain"],"Ground"); I,Z=sr.heights(q[1][q[5]].astype(float)/100,P); ok[I[(Z>c[I,2]-.05)&(Z<c[I,2]+6)]]=False      # 埋在土里
    g=np.vstack([np.vstack([np.c_[[np.interp(np.linspace(0,1,7),np.linspace(0,1,len(s)),s[:,x]) for x in(0,1,4)]].T for s in L]) for _,L in G])/100; d,_=cKDTree(g).query(c); ok&=d>.45
    a,b,nn=a[ok],b[ok],nn[ok]; Q=np.stack([a,b,b-[0,0,1.25],a-[0,0,1.25]],1); i=np.arange(len(a))*4; F=np.stack([np.c_[i,i+1,i+2],np.c_[i,i+2,i+3]],1); fc=cb.face(Q.reshape(-1,3),F[:,0]); r=(fc[:,:2]*nn).sum(1)<0; F[r]=F[r][:,:,::-1]; S.add("Concrete",Q.reshape(-1,3),F.reshape(-1,3)) if len(a) else None; return len(a)*2
def tuck(D,M,T,I):
    """楼前平台铺面压在可达路面上（高出 2~40 cm，含支路）的地方：局部细分，把压在路面上的部分收到路面以下 3 cm"""
    import road_block; _,Q,_,_,pl,_,_=road_block.find(D,M,I); R={}; P=Q[(pl>.0)&(pl<.42)]
    if not len(P): return R
    h=P[:,2]
    for nm,m in M.items():
        if nm[:2]!="S_" or not m.col: continue
        X=m.tri(("Paver",)).astype(float)/100
        if not len(X): continue
        I,Z=sr.heights(X,P[:,:2]); e=Z-h[I]; I=I[(e>.02)&(e<.42)]
        if not len(I): continue
        kt=cKDTree(P[I]); lo,hi=(P[I].min(0)-8)*100,(P[I].max(0)+8)*100
        for q in m.S:
            if q[0] not in("Paver","Concrete"): continue
            X=q[1][q[5]]; j=np.flatnonzero((X.max(1)>lo).all(1)&(X.min(1)<hi).all(1))
            if not len(j): continue
            use,fi=np.unique(q[5][j],return_inverse=True); V,N,U,C=[q[x][use].astype("f8") for x in(1,2,3,4)]; V,N,U,C,F=sr.refine(V,N,U,C,fi.reshape(-1,3),lambda Y:kt.query(Y/100)[0]<6,.4)
            i,z=sr.heights(sr.near(T,V[:,:2]/100,1),V[:,:2]/100); e=V[i,2]/100-z; w=(e>-.03)&(e<.42)&(kt.query(V[i]/100)[0]<6); V[i[w],2]=np.minimum(V[i[w],2],(z[w]-.03)*100); o=len(q[1]); keep=np.ones(len(q[5]),bool); keep[j]=False
            q[1]=np.vstack([q[1],V.astype("f4")]); q[2]=np.vstack([q[2],N.astype("f4")]); q[3]=np.vstack([q[3],U.astype("f4")]); q[4]=np.vstack([q[4],C.round().astype("u1")]); q[5]=np.vstack([q[5][keep],(F+o).astype("i4")]); R[nm]=R.get(nm,0)+int(w.sum())
    return R
def mates(q,ids):
    """把共面、共边的另一半三角形也带上：反向面要成整块，不留半个四边形的尖角"""
    F=q[5]; X=q[1][F].astype(float); c=X.mean(1); w=X[ids]; lo,hi=w.min((0,1))-2,w.max((0,1))+2; j=np.flatnonzero((X.max(1)>lo).all(1)&(X.min(1)<hi).all(1)); id=np.unique(np.round(X[j].reshape(-1,3)/2).astype(int),axis=0,return_inverse=True)[1].reshape(-1,3); n=cb.face(X[j].reshape(-1,3),np.arange(len(j)*3).reshape(-1,3)); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; E={}
    for t in range(len(j)):
        for a,b in((0,1),(1,2),(2,0)): E.setdefault((min(id[t,a],id[t,b]),max(id[t,a],id[t,b])),[]).append(t)
    pos={x:t for t,x in enumerate(j)}; r=set(int(x) for x in ids)
    for x in ids:
        t=pos[x]; L=[np.linalg.norm(X[x][a]-X[x][b]) for a,b in((0,1),(1,2),(2,0))]; a,b=((0,1),(1,2),(2,0))[int(np.argmax(L))]   # 四边形的另一半在最长边（对角线）那侧
        for y in E[(min(id[t,a],id[t,b]),max(id[t,a],id[t,b]))]:
            if y!=t and n[y]@n[t]>.97: r.add(int(j[y]))
    return sorted(r)
def back(M,I,O,rounds=8,nd=1200,log=print):
    """逐轮射线审计，给被看到的背面补反向面；静态网格的补面进 W_seal_*，构件直接加在自身网格上"""
    S=Seal(); S.d={k:M[k] for k in M if k.startswith("W_seal_")}; done=set(); part={}; tot=0
    for it in range(rounds):
        M2=dict(M); M2.update(S.d); sc=sa.Scene(O,M2,I); d=sa.leaks(sc,O,nd=nd,seed=100+it)
        H,nm,mt=d["H"],d["nm"],d["mt"]; j=np.flatnonzero(d["keep"]&(H["kind"]==1)); new=0; cnt={}; by={}
        for x in j: cnt.setdefault((nm[x],mt[x]),set()).add(d["loc"][x])
        for (k,m),ids in cnt.items():
            if k=="W_terrain": continue
            q=sec(M[k],m); ids=np.array(sorted(ids)); T=q[1][q[5]].astype(float)
            if k not in I and m in("Concrete","Ground","Asphalt","Paver","Plaster","Tile") and not k.startswith("W_guard"):    # 同一片薄面上相邻的三角形一起补，免得逐块漏
                n=cb.face(q[1],q[5]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; c=T.mean(1); near_=cKDTree(c).query_ball_point(c[ids],350 if k[:2]=="W_" else 60); ids=np.unique(np.concatenate([[y for y in L if n[y]@n[x]>.93] for x,L in zip(ids,near_)]).astype(int))
            ids=mates(q,ids) if k not in I else ids
            ids=[x for x in ids if (k,m,x) not in done]; done|={(k,m,x) for x in ids}
            if not ids: continue
            f=q[5][ids][:,::-1]; new+=len(ids); by[sa.fam(k)+"/"+m]=by.get(sa.fam(k)+"/"+m,0)+len(ids); v=f.ravel(); V,U,C=q[1][v].astype(float),q[3][v],q[4][v]; F=np.arange(len(v)).reshape(-1,3)
            if k in I: part.setdefault((k,m),[]).append((V,F,U,C)); M[k].add(m,V,F,U=U,C=C)
            else: S.add(*(("Concrete",V/100,F) if m=="Asphalt" or m=="Ground" and k.startswith("W_wall") and any(np.hypot(*(V[:,:2].mean(0)/100-[x,y]))<r+16 for x,y,r in sh.OPEN) else (m,V/100,F,C)),U=U)          # 路板底面、店前挑出的护坡盖板底面按混凝土做
        tot+=new; log("补反向面第",it+1,"轮：背面漏点",len(j),"补",new,dict(sorted(by.items(),key=lambda x:-x[1])[:9]))
        if new<40: break
    return S,sorted({k for k,_ in part}),tot
def main(D,O,keep=""):
    t=time.time(); D,O=[x.rstrip("/")+"/" for x in(D,O)]; M=cb.read_mesh(D+"city_mesh.bin")
    if any(k.startswith("W_seal_") for k in M): print("已封闭过，不重复处理"); return 0
    os.makedirs(O,exist_ok=True)
    if os.path.realpath(D)!=os.path.realpath(O): [shutil.copy2(D+f,O+f) for f in os.listdir(D) if f!="city_mesh.bin"]
    n0={k:sum(len(s[5]) for s in m.S) for k,m in M.items()}; I=cb.read_inst(D+"city_inst.bin"); base={k:(m.col,[tuple(id(x) for x in q[1:]) for q in m.S]) for k,m in M.items()}; r0=sr.report(D,M); Ta=sr.ground(M); Ia={k:A.copy() for k,A in I.items()}; S=Seal(); keep!="--keep-cover" and sh.uncover(M,O); print("桥台",sh.abutments(M,S,sr.road_tris(M))); M.update(S.d); Zs=[]; sr.REST.update(G=cb.read_guards(D+"guards.bin"),mv=cb.read_move(D+"city_move.bin"),path=open(D+"city_path.bin","rb").read()); del Ta,Ia; T=sr.road_tris(M); print("翻正",fix_facing(M)); S=Seal(); S.d={k:m for k,m in M.items() if k.startswith("W_seal_")}; edge_slope(M,S,T); print("挡墙裙边三角形",skirts(M,S,T,I,D)); G=sr.REST["G"] if sr.REST else cb.read_guards(D+"guards.bin"); print("板侧封口三角形",fascia(M,S,T,G)); print("车站楼前收窄",sh.pinch(M,S,T,sr.REST["mv"][0]) if sr.REST else 0); print("条纹地面改法线",sh.renormal(M)); M.update(S.d)
    sr.save_rest(O)
    dr=sr.fit_routes(D,O,M); print('平台收到路面下的顶点',tuck(O,{**M,**S.d},sr.road_tris(M),I)); S2,parts,n=back(M,I,O); 
    M.update(S2.d); S3=Seal(); S3.d={k:m for k,m in M.items() if k.startswith('W_seal_')}; import seal_lips; [print('  ',x) for x in seal_lips.close(M,I,S3,D)]; M.update(S3.d)
    if keep!="--keep-cover": print("盖板上的植物落座",sh.drop(M,I,{k:cb.read_mesh(O+f"seal_{k}_原网格.bin")[k] for k in sh.CUT}))
    sh.stitch(M); print('改走 Nanite 的网格',len(sh.nanite(M,n0))); print('收尾落地',sh.settle(D,O,M,I)); cb.write_mesh(O+"city_mesh.bin",M); cb.write_inst(O+"city_inst.bin",I); r1=sr.report(O,M,T)
    L=[l for l in open(D+"city_static.txt").read().split("\n") if l and not l.startswith("W_seal_")]+[f"{k} 1" for k in M if k.startswith("W_seal_")]; open(O+"city_static.txt","w").write("\n".join(L))
    mod=[k for k,m in M.items() if k not in base or base[k][1]!=[tuple(id(x) for x in q[1:]) for q in m.S]]; open(O+"seal_改动网格.txt","w").write("\n".join(mod)); print("路线高程最大改动 m",dr); [print("路线",r,"前",r0[r],"\n       后",r1[r]) for r in r0]; print("补了反向面的构件",parts,"反向面",n); print("改动网格",len(mod),"其中新增",sum(k.startswith("W_seal_") for k in mod),"新增三角形",sum(len(q[5]) for k in M if k.startswith("W_seal_") for q in M[k].S),"用时 %.0fs"%(time.time()-t)); return 0
if __name__=="__main__": sys.exit(main(*sys.argv[1:4]))
