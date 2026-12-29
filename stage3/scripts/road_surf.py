"""整张路面换成曲面规则网格：全图一套顶点，碰撞与画面都从它切出来（cut_roads.py）。
  路带  沿原站点成排、横向等分的四边形格子；边线就是原来的折线，路缘、桥底、护栏不用挪
  路口  铺面 + 路带互相重叠或急弯内侧自叠的格子，合成一片重新铺；与路带共用边上的顶点，没有搭接，也没有缝
  高度  取修顺后的现有路面，再在整张网上解一次光滑面；有台阶的地方放松后重解。路面升降超过 5 mm 处，护栏、人行道、摆设等跟着动
在 smooth_all.py 之后、road_marks.py 之前跑。用法 road_surf.py 数据目录 raw目录 [-n 只算不写] [-o 三角.bin]。单位米，y 用引擎方向。"""
import sys,os,time,pickle; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, shapely, citybin as cb, seal_road as sr
from collections import defaultdict
from shapely.geometry import Polygon,Point
from shapely.ops import unary_union
from scipy.spatial import cKDTree,Delaunay
from scipy.sparse import coo_matrix,diags,csr_matrix
from scipy.sparse.linalg import spsolve
from scipy.sparse.csgraph import connected_components
ROOT=os.path.abspath(os.path.dirname(os.path.abspath(__file__))+"/../.."); t0=time.time(); say=lambda *a:print("[%4.0fs]"%(time.time()-t0),*a,flush=True)
LAT,LON,GRID,LV=1.55,1.6,1.25,2.3            # 横向、纵向最大格距；路口内点距；同层高差上限
cr=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
def polys(g): return [p for p in getattr(g,"geoms",[g]) if p.geom_type=="Polygon" and not p.is_empty]
# ---------- 路带 ----------
def narrow(rid,X):
    """13 号路在车站楼前：楼体占进车道 0.5~2.5 m。楼不动，路带按楼前实际宽度等比收窄，护墙、标线自然沿新路边走。X 引擎坐标，米"""
    if rid!=13: return X
    a=np.array([5.5,26.6]); b=np.array([-38.,75.]); t=(b-a)/np.hypot(*(b-a)); nn=np.array([t[1],-t[0]]); nn=nn if nn[0]<0 else -nn; d=X[...,:2]-a; u,o=d@t,d@nn
    k=(u>-9)&(u<68)&(o>-.3)&(o<10.6)&(X[...,2]>50)&(X[...,2]<66); X=X.copy(); X[...,:2]+=nn*np.where(k,o*(np.interp(u,[-9,-3.4,2,12,33,44,47,60,68],[10,9.5,8.3,8.,7.55,6.95,6.95,9.8,10])/10-1),0)[...,None]; return X
OBST=None                                                                  # 路口圆角不能填到的东西（跨路门架的立柱），引擎坐标
def obstacles(M):
    global OBST; T=M["L_portal"].tri()/100 if "L_portal" in M else np.zeros((0,3,3)); n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); T=T[(abs(n[:,2])<.2*np.linalg.norm(n,axis=1))&(np.ptp(T[:,:,2],axis=1)>3)]; OBST=unary_union([shapely.LineString(t[:,:2]).buffer(.75) for t in T]) if len(T) else Polygon()
def ribbons(raw):
    """返回 顶点表 P(xyz)、亮度 A、行片段列表 [(路, 行号, 左边点号…右边点号两排)]"""
    P=[];A=[];Q=[];own=[]; o=0
    for k,m in raw.items():
        if not k.startswith("W_road"): continue
        rid=int(k[6:] or 0); q=m.S[0]; V=q[1].astype(float)/100; n=len(V)//2; F=len(q[5]); assert len(m.S)==1 and len(V)==2*n and F in(2*n,2*(n-1)),k
        l,r=V[:n],V[n:]; al,ar=q[4][:n,3].astype(float),q[4][n:,3].astype(float); cl=F==2*n
        if cl: l,r,al,ar=[np.concatenate([x,x[:1]]) for x in(l,r,al,ar)]
        d=np.maximum(np.linalg.norm(np.diff(l,axis=0),axis=1),np.linalg.norm(np.diff(r,axis=0),axis=1)); u=np.concatenate([np.linspace(i,i+1,max(1,int(np.ceil(x/LON-1e-6)))+1)[:-1] for i,x in enumerate(d)]+[[len(l)-1.]]); u=u[:-1] if cl else u
        i=np.minimum(u.astype(int),len(l)-2); f=(u-i)[:,None]; mix=lambda X:X[i]*(1-f)+X[i+1]*f; L,R=mix(l),mix(r); a0,a1=mix(al[:,None]),mix(ar[:,None])
        nt=int(np.ceil(np.linalg.norm(l-r,axis=1).max()/LAT))+1; t=np.linspace(0,1,nt); G=narrow(rid,L[:,None]*(1-t[None,:,None])+R[:,None]*t[None,:,None]); ix=np.arange(len(u)*nt).reshape(len(u),nt)+o; P.append(G.reshape(-1,3)); A.append((a0*(1-t)+a1*t).ravel()); own.append(np.full(ix.size,rid)); o+=ix.size
        for j in range(len(u) if cl else len(u)-1): Q.append((rid,j,ix[j],ix[(j+1)%len(u)]))
    return np.vstack(P),np.concatenate(A),np.concatenate(own),Q
# ---------- 约束三角化 ----------
def cdt(X,E):
    """X 点、E 必须出现的边。先做普通三角化，缺的边用翻边找回"""
    n0=len(X); m=X.mean(0); h=np.ptp(X,0).max()*4+10; X=np.vstack([X,m+h*np.array([[-1,-1],[1,-1.1],[1.2,1],[-1.1,1.3]])]); F=Delaunay(X).simplices; a=cr(X[F[:,1]]-X[F[:,0]],X[F[:,2]]-X[F[:,0]]); F=F[abs(a)>1e-10]; a=a[abs(a)>1e-10]; F[a<0]=F[a<0][:,::-1]; opp={}
    for f in F.tolist():
        for k in range(3): opp[(f[k],f[(k+1)%3])]=f[(k+2)%3]
    rnd=np.random.default_rng(1); S=lambda p,q,r:(X[q][0]-X[p][0])*(X[r][1]-X[p][1])-(X[q][1]-X[p][1])*(X[r][0]-X[p][0]); fail=0
    adj=defaultdict(set); [adj[p].add(q) for p,q in opp]
    for a,b in E:
        if (a,b) in opp or (b,a) in opp: continue
        for _ in range(400):
            if (a,b) in opp or (b,a) in opp: break
            hit=None                                                    # 找一条与 ab 相交、且两侧三角形合成凸四边形的边
            x0=np.minimum(X[a],X[b]); x1=np.maximum(X[a],X[b]); done=False
            q=[(p,r) for r in list(adj[a]) if (a,r) in opp for p in[opp[(a,r)]] if S(a,b,r)<0<S(a,b,p)]   # 从 a 出发对面的边 (r,p)
            if not q: break
            r,p=q[0][1],q[0][0]; cross=[]                                # r 在右，p 在左
            while True:
                cross.append((r,p)); w=opp.get((p,r))
                if w is None or w==b: break
                if S(a,b,w)>0: p=w
                else: r=w
            C=[]
            for r,p in cross:                                            # 能换的边（两侧合成凸四边形）；换完不再相交的优先，否则随机换一条，免得原地打转
                u,v=opp.get((r,p)),opp.get((p,r))
                if u is not None and v is not None and S(u,r,v)>1e-12 and S(v,p,u)>1e-12: C.append((not(u in(a,b) or v in(a,b)) and S(a,b,u)*S(a,b,v)<0,rnd.random(),r,p,u,v))
            if not C: break
            _,_,r,p,u,v=min(C)
            for e in((r,p),(p,r),(p,u),(u,r),(r,v),(v,p)): opp.pop(e,None)
            adj[r].discard(p); adj[p].discard(r)
            for t in((u,r,v),(v,p,u)):
                for k in range(3): opp[(t[k],t[(k+1)%3])]=t[(k+2)%3]; adj[t[k]].add(t[(k+1)%3]); adj[t[(k+1)%3]].add(t[k])
        if (a,b) not in opp and (b,a) not in opp: fail+=1; print("边没找回",X[a].round(3),X[b].round(3),"相交",len(cross) if q else "起点无面")
    return np.array([t for (p,q),r in opp.items() for t in[(p,q,r)] if p<q and p<r and max(p,q,r)<n0]),fail
# ---------- 主流程 ----------
KEEP=None; ROUND=None     # None：所有路口都修圆
def rounded(JN):
    """路口外沿修圆：凹角填成半径 6 m 的圆弧，凸角削成 3 m；与主路相接处不动"""
    for k in (ROUND if ROUND is not None else range(len(JN))):
        global KEEP; J=JN[k]; U=unary_union([J["road"],J["pg"]]).buffer(.05).buffer(-.05); C=U.buffer(6,quad_segs=24).buffer(-6,quad_segs=24); O=C.buffer(-3,quad_segs=24).buffer(3,quad_segs=24); pg=unary_union([O.intersection(J["pg"].buffer(14)).difference(J["road"]).difference(shapely.transform(OBST,lambda c:c*[1,-1]).difference(J["pg"])),J["pg"].intersection(O)]); L=[g for g in polys(pg.buffer(-.05).buffer(.05)) if g.distance(J["pg"])<.1 and g.area>1.]; J["pg"]=unary_union(L); g=shapely.transform(J["pg"],lambda c:c*[1,-1]); KEEP=g if KEEP is None else unary_union([KEEP,g])      # 护墙直接立在边上，不用外推
def build(raw,JN):
    obstacles(raw); rounded(JN)
    P,A,own,Q=ribbons(raw); nq=len(Q); C=np.array([(P[a].mean(0)+P[b].mean(0))/2 for _,_,a,b in Q]); rid=np.array([q[0] for q in Q]); row=np.array([q[1] for q in Q]); W=defaultdict(list); [W[q[0]].append(1) for q in Q]
    ring=[np.concatenate([a,b[::-1]]) for _,_,a,b in Q]; pg=np.array([Polygon(P[r,:2]) for r in ring],object); val=shapely.is_valid(pg)
    # 四边形是否正常（凸、朝向一致）
    e=np.array([P[[a[0],a[-1],b[-1],b[0]],:2] for _,_,a,b in Q]); sg=np.stack([cr(e[:,(k+1)%4]-e[:,k],e[:,(k+2)%4]-e[:,(k+1)%4]) for k in range(4)],1); maj=np.array([np.sign(np.median(sg[rid==r])) for r in range(rid.max()+1)])[rid]; drop=((sg*maj[:,None])<=1e-3).any(1)|~val
    pg[~val]=[shapely.convex_hull(x) for x in pg[~val]]; tr=shapely.STRtree(pg); a,b=tr.query(pg,predicate="intersects"); m=a<b; a,b=a[m],b[m]; ar=shapely.area(shapely.intersection(pg[a],pg[b])); same=rid[a]==rid[b]; near=abs(C[a,2]-C[b,2])<LV; hit=near&(ar>2e-3)
    drop[a[hit&same]]=drop[b[hit&same]]=True; ln={r:len(W[r])+(1e9 if r==0 else 0) for r in W}                           # 自叠两边都拆；异路重叠拆短的那条
    for i,j in zip(a[hit&~same],b[hit&~same]): drop[i if ln[rid[i]]<ln[rid[j]] else j]=True
    say("路带格排",nq,"拆掉重铺",int(drop.sum()),"（异路重叠",int((hit&~same).sum()),"对，自叠",int((hit&same).sum()),"对）")
    # 片区：铺面与拆掉的格子，同层相接的并成一组
    grow=lambda p,J:p.buffer(.22,join_style="mitre").simplify(.012) if ROUND is not None and not any(J is JN[k] for k in ROUND) else unary_union([p,p.buffer(.22,join_style="mitre").intersection(shapely.transform(J["road"],lambda c:c*[1,-1]))]).buffer(.004).buffer(-.004).simplify(.004)
    It=[(grow(p,J),J) for J in JN for p in polys(shapely.transform(J["pg"],lambda c:c*[1,-1]))]
    def jz(J,x): dd,ii=J["tree"].query(np.atleast_2d(x)*[1,-1],k=min(40,len(J["pts"]))); w=1/(dd+.03)**2.6; return (w*J["pts"][ii,2]).sum(1)/w.sum(1)
    dq=np.flatnonzero(drop); geo=[g for g,_ in It]+[pg[i] for i in dq]; zf=[(lambda x,J=J:jz(J,x)) for _,J in It]+[(lambda x,z=C[i,2]:np.full(len(np.atleast_2d(x)),z)) for i in dq]; tg=shapely.STRtree(geo); a,b=tg.query(geo,predicate="dwithin",distance=.35); L=[]
    for i,j in zip(a,b):
        if i<j: x=np.array(shapely.shortest_line(geo[i],geo[j]).coords[0])[None]; L+= [(i,j)] if abs(zf[i](x)-zf[j](x))[0]<LV else []
    L=np.array(L).reshape(-1,2); lab=connected_components(coo_matrix((np.ones(len(L)),(L[:,0],L[:,1])),(len(geo),)*2),False)[1]
    keep=np.flatnonzero(~drop); tk=shapely.STRtree(pg[keep]); X=[P]; Al=[A]; nP=len(P); Fj=[]; split=defaultdict(list); bad=[]; patch=0; fail=0
    edge={}                                                              # 保留格子的外沿边：点号对 → (格, 第几段)
    cnt=defaultdict(int)
    for i in keep:
        r=ring[i]
        for p,q in zip(r,np.roll(r,-1)): cnt[(min(p,q),max(p,q))]+=1
    be=np.array([k for k,v in cnt.items() if v==1]); say("路带外沿边",len(be)); bl=shapely.linestrings(P[be][:,:,:2]); tb=shapely.STRtree(bl); bn=np.unique(be); 
    for g in range(lab.max()+1):
        ids=np.flatnonzero(lab==g); R0=unary_union([geo[i] for i in ids]).buffer(0); zz=lambda x:np.mean([zf[i](x) for i in ids[np.argsort([geo[i].distance(Point(*np.atleast_2d(x)[0])) for i in ids])[:1]]],0)
        kk=keep[tk.query(R0.buffer(6),predicate="intersects")]; kk=np.array([i for i in kk if abs(zz(np.array(shapely.shortest_line(pg[i],R0).coords[1]))[0]-C[i,2])<LV+.6],int); U=unary_union(list(pg[kk])) if len(kk) else Polygon()
        S=unary_union([R0,U]); gap=S.buffer(.3,join_style="mitre").buffer(-.3,join_style="mitre").difference(S); ex=[p for p in polys(gap) if p.area>1e-5 and p.distance(R0)<.5]
        for s in polys(S.buffer(.01)): ex+=[Polygon(h).buffer(.012) for h in s.interiors if Polygon(h).area<5 and Polygon(h).distance(R0)<.5]
        patch+=sum(x.area for x in ex); R=unary_union([R0,*ex]).difference(U); zc=float(zz(np.array(R0.representative_point().coords[0]))[0])
        # 边上的已有顶点：只认同层的
        nn=np.unique(np.concatenate([ring[i] for i in kk])) if len(kk) else np.zeros(0,int); nn=np.intersect1d(nn,bn); kn=cKDTree(P[nn,:2]) if len(nn) else None; loc={}; pts=[]; 
        def vid(x):
            """片区顶点 → 点号：1.5 cm 内有路带顶点就用它，否则新建"""
            if kn is not None:
                d,i=kn.query(x)
                if d<.1: return int(nn[i])
            key=(round(x[0]*10),round(x[1]*10))
            for u in range(-1,2):
                for v in range(-1,2):
                    j=loc.get((key[0]+u,key[1]+v))
                    if j is not None and np.hypot(*(pts[j-nP]-x))<.1: return j
            loc[key]=nP+len(pts); pts.append(np.array(x)); return loc[key]
        gx=lambda i:P[i,:2] if i<nP0 else (Xn[i-nP0] if i<nP else pts[i-nP]); nP0=len(P); Xn=np.vstack(X)[nP0:,:2] if len(X)>1 else np.zeros((0,2)); RG=[]
        for p in polys(R):
            if p.area<4e-3: continue
            for q in [p.exterior,*p.interiors]:
                c=np.array(q.coords)[:-1]; O=[]
                for x,y in zip(c,np.roll(c,-1,0)):
                    O.append(vid(x)); h=np.hypot(*(y-x))
                    if kn is not None and h>.05:                          # 这条边经过的路带顶点都要收进来
                        k=np.array(kn.query_ball_point((x+y)/2,h/2+.01),int)
                        if len(k): v=P[nn[k],:2]-x; s=(v@(y-x))/h; w=abs(cr(v,(y-x)[None]))/h; k=k[(w<.012)&(s>.02)&(s<h-.02)]; s=s[(w<.012)&(s>.02)&(s<h-.02)]; O+=[int(nn[i]) for i in k[np.argsort(s)]]
                T=[O[0]]
                for i in O[1:]:
                    if i!=T[-1]: T.append(i)
                while len(T)>1 and T[0]==T[-1]: T.pop()
                for _ in range(20):
                    k=0
                    while len(T)>2 and k<len(T):                          # 去掉来回重合的尖刺
                        if T[k-1]==T[(k+1)%len(T)]: T=[t for n,t in enumerate(T) if n not in(k,(k+1)%len(T))]; k=0
                        else: k+=1
                    if len(T)<4: break
                    G=np.array([gx(i) for i in T]); H=np.roll(G,-1,0)-G; LS=shapely.linestrings(np.stack([G,G+H],1)); ia,ib=shapely.STRtree(LS).query(LS,predicate="crosses"); fix=None
                    for a,b in zip(ia,ib):                                # 并点后环自己打结：一条边的端点贴着另一条边，就把它插进去，再当尖刺去掉
                        for e in(b,(b+1)%len(T)):
                            if T[e] not in(T[a],T[(a+1)%len(T)]) and shapely.distance(LS[a],Point(G[e]))<.1: fix=(a+1,T[e])
                    if fix is None: break
                    T.insert(*fix)
                if len(T)<3: continue
                N=[]                                                     # 自由边切到 1.5 m 一段
                for i,j in zip(T,T[1:]+T[:1]):
                    N.append(i); x,y=gx(i),gx(j); h=np.hypot(*(y-x)); m=int(np.ceil(h/1.5-1e-6))
                    for s in range(1,m): N.append(vid(x+(y-x)*s/m))
                RG.append(N)
        if not RG: continue
        E=sorted({(min(i,j),max(i,j)) for N in RG for i,j in zip(N,N[1:]+N[:1]) if i!=j}); par=defaultdict(int)
        for N in RG:
            for i,j in zip(N,N[1:]+N[:1]): par[(min(i,j),max(i,j))]+=1
        bi=sorted({i for e in E for i in e}); B=np.array([gx(i) for i in bi]); inn=shapely.union_all([shapely.make_valid(Polygon([gx(i) for i in N])) for N in RG[:0]]) if 0 else None
        Rs=unary_union([shapely.make_valid(Polygon([gx(i) for i in N])) for N in RG]) if len(RG)==1 else None
        # 奇偶规则判断内外，外环与洞不必分开
        reg=Rs
        if reg is None:
            reg=Polygon()
            for N in RG: reg=reg.symmetric_difference(shapely.make_valid(Polygon([gx(i) for i in N])))
        x0,y0,x1,y1=reg.bounds; gr=np.stack(np.meshgrid(np.arange(x0,x1,GRID),np.arange(y0,y1,GRID*.866)),-1); gr[1::2,:,0]+=GRID/2; gr=gr.reshape(-1,2); s=shapely.contains_xy(reg,gr[:,0],gr[:,1]); gr=gr[s]; gr=gr[shapely.distance(shapely.points(gr),reg.boundary)>.6] if len(gr) else gr
        sh=B.mean(0); Y=np.vstack([B,gr])-sh; ix={i:k for k,i in enumerate(bi)}; F,fl=cdt(Y,[(ix[i],ix[j]) for i,j in E]); fail+=fl; c=Y[F].mean(1)+sh; F=F[shapely.contains_xy(reg,c[:,0],c[:,1])]
        nb=len(pts); idm=np.r_[np.array(bi),nP+nb+np.arange(len(gr))].astype(int); xy=np.vstack([np.array(pts).reshape(-1,2),gr]); zn=np.concatenate([zf[ids[np.argmin([geo[i].distance(Point(*x)) for i in ids])]](x) for x in xy]) if len(xy) else np.zeros(0)
        X.append(np.c_[xy,zn]); Al.append(np.full(len(xy),140.)); nP+=len(xy); Fj.append(idm[F])
        ra=reg.area; ta=abs(cr(Y[F[:,1]]-Y[F[:,0]],Y[F[:,2]]-Y[F[:,0]])).sum()/2; bad+= [(round(ra,2),round(ta,2),np.r_[sh,zc].round(1).tolist())] if abs(ra-ta)>.02+.001*ra else []
        for i in range(nb):                                              # 落在路带边中间的新顶点：路带那条边要在这里断开
            for k in tb.query(Point(pts[i]),predicate="dwithin",distance=.013):
                p,q=be[k]
                if abs(P[p,2]-zn[i])<LV+.6: split[(p,q)].append(nP-len(xy)+i)
    X=np.vstack(X); A=np.concatenate(Al); say("片区",lab.max()+1,"重铺三角",sum(map(len,Fj)),"补上的缝与小洞 %.1f m²"%patch,"没找回的边",fail,"面积不符",bad[:8],len(bad),"路带边断点",sum(map(len,split.values())))
    # 路带三角；边上有断点的扇形切开
    Fr=[]; ow=[]
    for i in keep:
        r_,_,a,b=Q[i]
        for t in np.r_[np.c_[a[:-1],b[:-1],b[1:]],np.c_[a[:-1],b[1:],a[1:]]].tolist():
            S=[t]
            for k in range(3):
                p,q=t[k],t[(k+1)%3]; s=split.get((min(p,q),max(p,q)))
                if s: s=sorted(set(s),key=lambda i:np.hypot(*(X[i,:2]-X[p,:2]))); c=[p,*s,q]; N=[]; [N.extend([[u,v,[w for w in f if w not in(p,q)][0]] for u,v in zip(c,c[1:])] if p in f and q in f else [f]) for f in S]; S=N
            Fr+=S; ow+=[r_]*len(S)
    F=np.vstack([np.array(Fr),*Fj]); ow=np.r_[ow,np.full(len(F)-len(ow),-1)]; v=X[F]; d=cr(v[:,1,:2]-v[:,0,:2],v[:,2,:2]-v[:,0,:2]); F[d>0]=F[d>0][:,::-1]; k=abs(d)>1e-7; say("三角",len(F),"面积为零去掉",int((~k).sum())); F,ow=F[k],ow[k]
    u,iv=np.unique(F,return_inverse=True); own=np.r_[own,np.full(len(X)-len(own),-1)][u]; return X[u],A[u],own,iv.reshape(-1,3),ow
def heights0(M,X,own):
    """每个顶点在现有路面上的高度：取全部路面的最上层（车实际开的那层；路带端头常陷在铺面下面）"""
    T=sr.road_tris(M); c=X[:,:2]; hs=np.full(len(X),-1e9)
    for dx in((0,0),(.004,0),(-.004,0),(0,.004),(0,-.004)):              # 边上的点可能差几微米落在三角外
        m=np.flatnonzero(hs<-1e8)
        if not len(m): break
        I,Z=sr.heights(T,c[m]+dx); k=abs(Z-X[m[I],2])<2.2; np.maximum.at(hs,m[I[k]],Z[k])
    return np.where(hs>-1e8,hs,np.nan)
def edges(E):
    """np.unique(axis=0) 的整数键版本：边表、每条边属于哪一条、出现次数"""
    S=np.sort(E,1).astype(np.int64); n=int(S.max())+1; u,iv,c=np.unique(S[:,0]*n+S[:,1],return_inverse=True,return_counts=True); return np.c_[u//n,u%n],iv.ravel(),c
def opened(F):
    E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); _,iv,c=edges(E); k=c[iv]==1; return E[k],np.tile(np.arange(len(F)),3)[k]
def stitch(X,A,own,F,ow,tol=.12):
    """缝合：外沿上贴得很近的顶点并成一个；顶点落在别人边上就把那条边断开；小洞补上；太短的边并掉，太扁的三角换对角线"""
    st=defaultdict(int); nx=len(X)
    def remap(m): nonlocal F,ow; F=m[F]; k=(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,0]!=F[:,2]); F,ow=F[k],ow[k]; _,i=np.unique(np.sort(F,1),axis=0,return_index=True); i.sort(); F,ow=F[i],ow[i]
    area=lambda T:cr(X[T[...,1],:2]-X[T[...,0],:2],X[T[...,2],:2]-X[T[...,0],:2])       # 正面朝上时为负
    for rd in range(4):
        E,_=opened(F); n=np.unique(E); q=cKDTree(X[n]*[1,1,.1]).query_pairs(tol if rd<2 else .02,output_type="ndarray"); m=np.arange(nx); par={}
        def root(i):
            while i in par: i=par[i]
            return i
        for i,j in n[q]:
            i,j=root(i),root(j)
            if i==j: continue
            a,b=(i,j) if (own[i]>=0,-i)>(own[j]>=0,-j) else (j,i); par[b]=a; st["并点"]+=1
        for i in par: m[i]=root(i)
        remap(m)
        for _ in range(4):                                              # 三个以上三角共用一条边：同侧的小三角去掉
            _,iv,c=edges(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]])); ti=np.tile(np.arange(len(F)),3); ar=abs(area(F)); k=np.ones(len(F),bool)
            for e in np.flatnonzero(c>2): t=ti[iv==e]; k[t[np.argmin(ar[t])]]=False; st["去重面"]+=1
            if k.all(): break
            F,ow=F[k],ow[k]
        E,te=opened(F); n=np.unique(E); L=shapely.linestrings(X[E][:,:,:2]); a,b=shapely.STRtree(L).query(shapely.points(X[n,:2]),predicate="dwithin",distance=.05); cut=defaultdict(list)
        for i,e in zip(n[a],b):
            p,q=E[e]
            if i in(p,q): continue
            d=X[q]-X[p]; t=((X[i]-X[p])[:2]@d[:2])/(d[:2]@d[:2])
            if 0<t<1 and abs(X[p,2]+t*d[2]-X[i,2])<1.: cut[e].append((t,i))
        add=[];ao=[];dead=np.zeros(len(F),bool); byt=defaultdict(list); [byt[te[e]].append(e) for e in cut]
        for t,es in byt.items():
            e=es[0]; p,q=E[e]; w=[v for v in F[t] if v not in(p,q)][0]; c=[p]+[i for _,i in sorted(cut[e]) if i!=w]+[q]; N=[(u,v,w) for u,v in zip(c,c[1:]) if u!=v]; dead[t]=True; add+=N; ao+=[ow[t]]*len(N); st["断边"]+=len(N)-1
        if add: F=np.vstack([F[~dead],add]); ow=np.r_[ow[~dead],ao]
        # 小洞
        E,_=opened(F); nxt=defaultdict(list); [nxt[q].append(p) for p,q in E]; seen=set(); add=[]
        for s in list(nxt):
            if s in seen: continue
            c=[s]; 
            while len(nxt[c[-1]])==1 and nxt[c[-1]][0]!=s and len(c)<14 and nxt[c[-1]][0] not in c: c.append(nxt[c[-1]][0])
            if len(c)<3 or nxt[c[-1]]!=[s]: continue
            Pc=X[c]; per=np.linalg.norm(Pc-np.roll(Pc,1,0),axis=1).sum(); g=Polygon(Pc[:,:2])
            if per>7 or (g.area>.6 and per>4) or np.ptp(Pc[:,2])>1: continue
            seen|=set(c); c=list(c); st["补洞"]+=1
            while len(c)>=3:                                             # 逐个切耳
                T=np.array([(c[k-1],c[k],c[(k+1)%len(c)]) for k in range(len(c))]); ar=-area(T); k=int(np.argmax(ar)) if len(c)>3 else 0; ls=np.linalg.norm(X[T[:,0],:2]-X[T[:,2],:2],axis=1); ok=np.flatnonzero(ar>1e-6); k=int(ok[np.argmin(ls[ok])]) if len(ok) else k
                if ar[k]>1e-6: add.append(T[k])
                del c[k]
        if add: F=np.vstack([F,add]); ow=np.r_[ow,np.full(len(add),-1)]
        # 短边与扁三角：只处理路口片区与它的接边
        for _ in range(6):
            v=X[F][:,:,:2]; e=np.linalg.norm(v-np.roll(v,-1,1),axis=2); h=abs(area(F))/np.maximum(e.max(1),1e-9); bad=np.flatnonzero((e.min(1)<.16)|(h<.07))
            if not len(bad): break
            V2=defaultdict(set); fl=F.tolist(); near=np.unique(F[bad]); md=np.isin(F,near).any(1)
            for t in np.flatnonzero(md): [V2[x].add(int(t)) for x in fl[t]]
            bn=set(np.unique(opened(F)[0]).tolist()); lock=set(); gone=set(); ch=0
            for t in bad[np.argsort(h[bad])]:
                if t in gone or any(x in lock for x in fl[t]): continue
                k=int(e[t].argmin()); done=False
                if e[t,k]<.16:
                    p,q=fl[t][k],fl[t][(k+1)%3]
                    for a,b in((p,q),(q,p)):                           # 把 b 并到 a：外沿点只能并到外沿点
                        if b in bn and a not in bn: continue
                        if b in bn and own[b]>=0 and own[a]<0: continue
                        R=[x for x in V2[b] if x not in gone]; N=[[a if y==b else y for y in fl[x]] for x in R if a not in fl[x]]
                        if N and (area(np.array(N))>-1e-4).any(): continue
                        for x in R:
                            if a in fl[x]: gone.add(x)
                            else: fl[x]=[a if y==b else y for y in fl[x]]; V2[a].add(x)
                        lock|=set(y for x in V2[a] for y in fl[x]); st["并短边"]+=1; done=True; ch+=1; break
                if done or h[t]>=.07: continue
                k=int(e[t].argmax()); p,q,w=fl[t][k],fl[t][(k+1)%3],fl[t][(k+2)%3]; o=[x for x in V2[p]&V2[q] if x!=t and x not in gone]
                if len(o)!=1 or any(y in lock for y in fl[o[0]]): continue
                u=[y for y in fl[o[0]] if y not in(p,q)][0]; N=np.array([[p,u,w],[u,q,w]]); hh=lambda T:(abs(area(T))/np.linalg.norm(X[T][:,:,:2]-np.roll(X[T][:,:,:2],-1,1),axis=2).max(1)).min()
                if (area(N)>-1e-4).any() or hh(N)<=h[t]: continue
                fl[t],fl[o[0]]=N[0].tolist(),N[1].tolist(); lock|={p,q,u,w}; st["换对角线"]+=1; ch+=1
            k=np.ones(len(fl),bool); k[list(gone)]=False; F=np.array(fl)[k]; ow=ow[k]
            if not ch: break
    for _ in range(12):                                                  # 尖口：外沿上夹角很小、开口不到 0.9 m 的缺口补一片三角
        E,_=opened(F); nx_=defaultdict(list); pv=defaultdict(list); [(nx_[p].append(q),pv[q].append(p)) for p,q in E]; add=[]; used=set()
        for v in nx_:
            for a in pv[v]:
                for b in nx_[v]:
                    if a==b or {a,b,v}&used: continue
                    p,q=X[a]-X[v],X[b]-X[v]; g=np.linalg.norm(X[a]-X[b]); t=-cr(p[:2],q[:2]); c=(p[:2]@q[:2])/max(np.hypot(*p[:2])*np.hypot(*q[:2]),1e-9)
                    tr=(b,v,a); ar=-area(np.array(tr))
                    if ar>1e-5 and c>.77 and g<.9 and abs(p[2])+abs(q[2])<1.5: add.append(tr); used|={a,b,v}
        if not add: break
        F=np.vstack([F,add]); ow=np.r_[ow,np.full(len(add),-1)]; st["补尖口"]+=len(add)
    E,_=opened(F); nn=np.zeros((nx,2)); d=X[E[:,1],:2]-X[E[:,0],:2]; d=np.c_[-d[:,1],d[:,0]]/np.maximum(np.hypot(*d.T),1e-9)[:,None]; [np.add.at(nn,E[:,k],d) for k in(0,1)]; i=np.unique(E); i=i[own[i]<0]; i=i[shapely.distance(shapely.points(X[i,:2]),KEEP)>.5] if KEEP is not None else i; h=np.hypot(*nn[i].T); i,h=i[h>.6],h[h>.6]; X0=X.copy(); X[i,:2]+=nn[i]/h[:,None]*.05   # 路口自由外沿外推 5 cm，压住人行道和路缘的边
    b=np.unique(F[area(F)>-1e-4]); X[b]=X0[b]; st["外推"]=len(i)
    a=area(F); say("缝合",dict(st),"翻面",int((a>=0).sum())); u,iv=np.unique(F,return_inverse=True); return X[u],A[u],own[u],iv.reshape(-1,3),ow
def fair(X,F,z0,own,rounds=10):
    """整张网上解光滑面：惩罚每条边两侧三角的坡度差（折角），同一斜平面内为零，坡道不会被压平"""
    n=len(X); E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); op=np.r_[F[:,2],F[:,0],F[:,1]]; ue,inv,ct=edges(E); po=np.argsort(inv,kind="stable"); st=np.r_[0,np.cumsum(ct)][:-1]; two=np.flatnonzero(ct==2); fi=np.tile(np.arange(len(F)),3); i1,i2=po[st[two]],po[st[two]+1]; fa,fb=fi[i1],fi[i2]
    v=X[F][:,:,:2]; ar=abs(cr(v[:,1]-v[:,0],v[:,2]-v[:,0]))/2; mass=np.zeros(n); [np.add.at(mass,F[:,k],ar/3) for k in range(3)]
    a,b=ue[two].T; d=X[b,:2]-X[a,:2]; l=np.hypot(*d.T); r=[];c=[];w=[]; ks=np.arange(len(two)); wt=l*np.sqrt(3/np.maximum(ar[fa]+ar[fb],.02))
    for o in(op[i1],op[i2]): q=X[o,:2]-X[a,:2]; s=(q*d).sum(1)/l**2; hh=np.maximum(abs(cr(d,q))/l,.02); r+=[ks]*3; c+=[o,a,b]; w+=[wt/hh,-wt*(1-s)/hh,-wt*s/hh]
    B=coo_matrix((np.concatenate(w),(np.concatenate(r),np.concatenate(c))),(len(two),n)).tocsr(); H=B.T@B*.12; fin=np.isfinite(z0); w0=np.maximum(mass,.05)*fin+~fin*1e-7; z1=np.where(fin,z0,X[:,2]); f=np.ones(n); g=np.ones(n); xy=X*[1,1,1.5]; T3=cKDTree(xy)
    for it in range(rounds):
        W=diags(w0*f*g); z=spsolve((H+W).tocsc(),W@z1); Y=np.c_[X[:,:2],z]; t=Y[F]; N=-np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); N/=np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]; an=np.degrees(np.arccos(np.clip((N[fa]*N[fb]).sum(1),-1,1))); s=two[an>3.]
        say("光滑第",it+1,"轮 折角>3° %d >5° %d >10° %d 最大 %.1f°"%(len(s),(an>5).sum(),(an>10).sum(),an.max()),"升降>2cm",int((abs(z-z1)[fin]>.02).sum()),"最大 %.1f cm"%(abs(z-z1)[fin].max()*100))
        if not len(s) or it==rounds-1: break
        hit=np.unique(np.concatenate(T3.query_ball_point(xy[np.unique(ue[s])],3.))).astype(int); f[hit]=np.maximum(f[hit]*.35,.02); g=1/(1+((z-z1)/.03)**2)
    return z
def normals(V,F):
    n=cb.face(V,F); N=np.zeros((len(V),3)); [np.add.at(N,F[:,k],n) for k in range(3)]; return N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]
def follow(D,M,V,z0):
    """路面升降的地方，贴着路的东西跟着动：护栏、桥底、人行道、地形、实例、护栏骨架、车流路径。离路 1 m 内全跟，到 4 m 渐变为零"""
    dz=np.nan_to_num(V[:,2]-z0); dz[abs(dz)>.25]=0; mv=abs(dz)>.004; T=cKDTree(V*[1,1,.5]); H=cKDTree(V[mv]*[1,1,.5]) if mv.any() else None; say("路面升降超过 4 mm 的顶点",int(mv.sum()),"最大 %.1f cm"%(abs(dz).max()*100))
    if H is None: return
    def d(P):
        P=np.asarray(P,float); o=np.zeros(len(P))
        if not len(P): return o
        i=np.flatnonzero(np.isfinite(H.query(P*[1,1,.5],distance_upper_bound=4.)[0]))
        if len(i): a,b=T.query(P[i]*[1,1,.5],k=4); w=1/(a+.05)**2; o[i]=(dz[b]*w).sum(1)/w.sum(1)*np.interp(a[:,0],[1.,4.],[1,0])
        return o
    ch=0; mx=0
    for k,m in M.items():
        if k[:2] not in("W_","S_","C_") or k in("W_water","S_h","S_v") or sr.ROAD(k) or k.startswith("W_mural"): continue
        for q in m.S:
            e=d(q[1]/100.); e=np.minimum(e,0) if k=="W_terrain" else e
            if abs(e).max(initial=0)>.002: q[1]=q[1].copy(); q[1][:,2]+=(100*e).astype("f4"); ch+=1; mx=max(mx,abs(e).max())
    I=cb.read_inst(D+"city_inst.bin"); ni=0
    for k,A in I.items():
        if len(A) and k[:2] not in("B_","R_","S_"): e=d(A[:,:3]/100.); A[:,2]+=100*e; ni+=int((abs(e)>.002).sum())
    cb.write_inst(D+"city_inst.bin",I); gb=open(D+"guards.bin","rb").read(); cut=gb.rfind(b"SAGC"); tail=gb[cut:] if cut>0 else b""; G=cb.read_guards(D+"guards.bin")
    for _,L in G:
        for q in L: q[:,4]+=100*d(q[:,[0,1,4]]/100.)
    cb.write_guards(D+"guards.bin",G); open(D+"guards.bin","ab").write(tail); L,t2,nt=cb.read_move(D+"city_move.bin")
    for q in L: q[:,2]+=(100*d(q/100.)).astype("f4")
    cb.write_move(D+"city_move.bin",L,t2,nt); b=bytearray(open(D+"city_path.bin","rb").read()); n=int(np.frombuffer(b,"<i4",1,4)[0]); a=np.frombuffer(b,"<f4",n*3,12).reshape(-1,3); a[:,2]+=(100*d(a/100.-[0,0,9.])).astype("f4"); open(D+"city_path.bin","wb").write(bytes(b)); say("跟着动的网格段",ch,"最大 %.1f cm"%(mx*100),"实例",ni)
def patches(M,V,F):
    """以前补在路面上的沥青片（W_seal）压到新曲面下 1 cm，伸出路外的部分 1 m 内渐变接回"""
    T=V[F]; tr=cKDTree(V); n=0
    for k,m in M.items():
        if not k.startswith("W_seal"): continue
        for q in m.S:
            if q[0]!="Asphalt" or not len(q[1]): continue
            P=q[1].astype(float)/100; I,Z=sr.heights(sr.near(T,P,3),P[:,:2]); g=abs(Z-P[I,2])<.6; e=np.full(len(P),np.nan); e[I[g]]=(Z-P[I,2])[g]-.01; on=np.flatnonzero(np.isfinite(e))
            if not len(on): continue
            d,j=cKDTree(P[on]).query(P); e=np.where(np.isfinite(e),np.nan_to_num(e),np.minimum(e[on][j],0)*np.clip(1-d,0,1)); q[1]=(np.c_[P[:,:2],P[:,2]+e]*100).astype("f4"); n+=len(on); say("旧沥青补片",k,"压下顶点",len(on),"最大 %.1f cm"%(abs(e).max()*100))
def spots(D,M):
    T=sr.road_tris(M); R=[]
    for l in open(D+"spots.txt").read().split("\n"):
        w=l.split(" ")
        if len(w)>4: _,Z=sr.heights(T,np.array([[float(w[1]),-float(w[2])]])); Z=Z[abs(Z-float(w[3]))<.6]; w[3]="%.3f"%(Z.max() if len(Z) else float(w[3]))
        R.append(" ".join(w))
    open(D+"spots.txt","w").write("\n".join(R))
def main():
    a=[x for x in sys.argv[1:] if not x.startswith("-")]; D,Rw=a[0].rstrip("/")+"/",a[1].rstrip("/")+"/"; raw=cb.read_mesh(Rw+"city_mesh.bin"); JN=pickle.load(open(ROOT+"/stage3/data/roads.pkl","rb"))["JN"]; [J.update(tree=cKDTree(J["pts"][:,:2])) for J in JN]
    X,A,own,F,ow=stitch(*build(raw,JN)); M=cb.read_mesh(D+"city_mesh.bin"); z0=heights0(M,X,own); say("顶点",len(X),"原路面上没有的",int(np.isnan(z0).sum()),"（路带",int((np.isnan(z0)&(own>=0)).sum()),"）"); z=fair(X,F,z0,own)
    pickle.dump(dict(X=X,z0=z0,z=z,F=F,ow=ow,A=A,own=own),open(D+"seal_road_surf.pkl" if "-n" not in sys.argv else "/tmp/sa/rs2/road_surf.pkl","wb"))
    V=np.c_[X[:,:2],z]
    if "-o" in sys.argv: (V[F]*100).astype("<f8").tofile(sys.argv[sys.argv.index("-o")+1])
    if "-n" in sys.argv: return
    follow(D,M,V,z0); patches(M,V,F); V100=(V*100).astype("f4"); N=normals(V,F).astype("f4"); c0=np.c_[np.full((len(V),3),255),np.clip(np.round(A),0,255)].astype("u1"); old=[k for k in M if sr.ROAD(k)]; tmpl={k:M[k] for k in old}; n=0
    for k in old:
        f=F[ow==(-1 if k=="W_junction" else int(k[6:] or 0))]; u,iv=np.unique(f,return_inverse=True); q=tmpl[k]; q.S=[["Asphalt",V100[u],N[u],np.zeros((len(u),2),"f4"),c0[u],iv.reshape(-1,3).astype("i4")]]; n+=len(f)
        if not len(f): say("整条路已并入路口",k); del M[k]
    assert n==len(F); cb.write_mesh(D+"city_mesh.bin",M); say("已写 路面网格",len(old),"三角",n); print("路线高程改动",sr.fit_routes(D,D,M)); spots(D,M)
if __name__=="__main__": main()
