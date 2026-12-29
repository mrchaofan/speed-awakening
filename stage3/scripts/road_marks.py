"""地面标识 → 路面表面纹理。标线、箭头、斑马线、停止线、菱形、补丁、停车位框全部画进图集，由 M_Asphalt 按世界坐标取样，不再有任何标线几何与碰撞。
用法 road_marks.py 数据目录 [--roads 路网缓存]。需先有 spots.txt；可重复运行（箭头等散件首次运行时存入 stage3/data/marks_src.pkl）。
边线 = 连通路面的外轮廓内缩 0.42 m 再平滑：路口自然转弯、两段路端头相接处连续。中线 = 首尾相接的路连成一条平滑曲线再排虚线，不出现半截线。
图集：每个路段/路口是一块刚性矩形（只旋转平移），路面网格 UV.x = 10+块号，着色器查 T_markt 得到变换。单位米，y 用引擎的 -y（向北为正）。"""
import sys,os,pickle,time,argparse; import multiprocessing as mp; import numpy as np, shapely; np.seterr(all="ignore"); from shapely.geometry import Polygon,LineString,Point,box; from shapely.ops import unary_union,substring; from scipy.spatial import cKDTree; from scipy.ndimage import gaussian_filter1d,uniform_filter,maximum_filter1d; from PIL import Image,ImageDraw
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),"../..")); sys.path.insert(0,ROOT+"/stage3/scripts"); import citybin as cb
PX=.06; SS=4; PAGE=8192; PAD=10; CH=8; INSET=.42; LW=.15; BIAS=131072; OFF=10
WHITE,YELLOW=1,2; G={}
def chains():
    """道路首尾相接 → 平滑中心曲线列表 [(点 n×3 间距 0.5 m, 闭合, 是否黄线, 优先级)]；接头用 Hermite 曲线穿过路口铺面"""
    RD=G["RD"]; E=[]
    for r,d in enumerate(RD):
        if d["closed"]: continue
        P,Z=d["P"],d["Z"]; k=min(3,len(P)-1); E+=[(r,0,P[0],Z[0],(P[0]-P[k])/np.linalg.norm(P[0]-P[k])),(r,1,P[-1],Z[-1],(P[-1]-P[-1-k])/np.linalg.norm(P[-1]-P[-1-k]))]
    C=[]
    for a in range(len(E)):
        for b in range(a):
            if E[a][0]==E[b][0]: continue
            v=E[b][2]-E[a][2]; L=np.hypot(*v)
            if L>26 or abs(E[a][3]-E[b][3])>3: continue
            f=-(E[a][4]@E[b][4]); u=v/max(L,1e-6); g=min(E[a][4]@u,-(E[b][4]@u)) if L>1.5 else 1.
            if f>.35 and g>.45:
                m=LineString([E[a][2],E[b][2]]); own={E[a][0],E[b][0]}; hit=0
                for r,j,q,z in G["QN"].near(m.centroid.coords[0],L/2+2): hit+=(r not in own and abs(z-E[a][3])<2 and q.intersection(m).length>.8)
                if not hit: C.append((L+20*(1-f),a,b))
    used={}; 
    for _,a,b in sorted(C):
        if a in used or b in used: continue
        used[a]=b; used[b]=a
    ix={(e[0],e[1]):k for k,e in enumerate(E)}; done=set(); O=[]; nj=len(used)//2
    def body(r,rev): d=RD[r]; A=np.c_[d["P"],d["Z"]]; return A[::-1] if rev else A
    for r,d in enumerate(RD):
        if r in done: continue
        if d["closed"]: A=np.c_[d["P"],d["Z"]]; done.add(r); O.append((smooth(A,True),True,r!=0,[r])); continue
        q,e=r,0; seen={r}                                            # 往前找到链头
        while (k:=ix[(q,e)]) in used:
            o=E[used[k]]; q,e=o[0],1-o[1]
            if q in seen: break
            seen.add(q)
        L=[]; ids=[]; st=(q,e)
        while True:
            q,e=st; done.add(q); ids.append(q); A=body(q,e==1)
            if L:
                p,s=L[-1][-1],A[0]; t0=L[-1][-1]-L[-1][-3]; t1=A[2]-A[0] if len(A)>2 else A[1]-A[0]; h=np.linalg.norm(s[:2]-p[:2]); t0=t0/np.linalg.norm(t0[:2])*h; t1=t1/np.linalg.norm(t1[:2])*h; n=int(h/1.5)
                if n>1: t=np.linspace(0,1,n+1)[1:-1,None]; L.append((2*t**3-3*t**2+1)*p+(t**3-2*t**2+t)*t0+(-2*t**3+3*t**2)*s+(t**3-t**2)*t1)
            L.append(A); k=ix[(q,1-e)]
            if k not in used: break
            o=E[used[k]]; st=(o[0],o[1])
            if o[0] in done: break
        O.append((smooth(np.vstack(L),False),False,True,ids))
    return O,nj
def resamp(A,ds,closed):
    if closed: A=np.vstack([A,A[:1]])
    s=np.r_[0,np.cumsum(np.hypot(*np.diff(A[:,:2],axis=0).T))]; k=np.r_[True,np.diff(s)>1e-6]; A,s=A[k],s[k]; n=max(int(round(s[-1]/ds)),2); t=np.linspace(0,s[-1],n+1); t=t[:-1] if closed else t; return np.c_[[np.interp(t,s,A[:,k]) for k in range(A.shape[1])]].T
def smooth(A,closed,sg=2.6,ds=.5):
    Q=resamp(A,ds,closed)
    if closed: return resamp(gaussian_filter1d(Q,sg/ds,axis=0,mode="wrap"),ds,True)
    n=min(int(4*sg/ds),len(Q)-1); X=np.vstack([2*Q[0]-Q[n:0:-1],Q,2*Q[-1]-Q[-2:-n-2:-1]]); return resamp(gaussian_filter1d(X,sg/ds,axis=0)[n:n+len(Q)],ds,False)   # 端点做奇对称延拓：不缩短
class Quads:
    """每条路逐段四边形"""
    def __init__(s,RD,EDG):
        s.q=[];s.c=[];s.at={}
        for r,(l,rr,zl,zr) in enumerate(EDG):
            n=len(l)
            for j in range(n if RD[r]["closed"] else n-1): k=(j+1)%n; p=Polygon([l[j],l[k],rr[k],rr[j]]); p=p if p.is_valid else p.convex_hull; s.at[(r,j)]=len(s.q); s.q.append((r,j,p,(zl[j]+zr[j]+zl[k]+zr[k])/4)); s.c.append(((l[j]+l[k]+rr[j]+rr[k])/4))
        s.c=np.array(s.c); s.t=cKDTree(s.c)
    def near(s,c,r): return [s.q[i] for i in s.t.query_ball_point(c,r+7)]
def jz(J,p): dd,ii=J["tree"].query(np.atleast_2d(p),k=min(40,len(J["pts"]))); w=1/(dd+.03)**2.6; return (w*J["pts"][ii,2]).sum(1)/w.sum(1)
def elements():
    """路面单元（9 m 一节的路段、路口铺面）与相邻关系：搭接且高差小于 1.2 m"""
    RD=G["RD"]; El=[]
    for r,d in enumerate(RD):
        n=len(d["P"]); m=n if d["closed"] else n-1
        for a in range(0,m,3): J=range(a,min(a+3,m)); q=unary_union([G["QN"].q[G["QN"].at[(r,j)]][2].buffer(.03) for j in J]); El.append((q,("r",r,a)))
    for k,J in enumerate(G["JN"]):
        for g in getattr(J["pg"],"geoms",[J["pg"]]): El.append((g.buffer(.06),("j",k,0)))
    def zat(i,p):
        t,a,b=El[i][1]
        if t=="j": return float(jz(G["JN"][a],p)[0])
        d=RD[a]; m=len(d["P"]); j=np.arange(b-1,b+5); j=j%m if d["closed"] else np.clip(j,0,m-1); D=np.hypot(*(d["P"][j]-p).T); w=1/(D+.2)**2; return float((w*d["Z"][j]).sum()/w.sum())
    T=shapely.STRtree([e[0] for e in El]); A,B=T.query([e[0] for e in El],predicate="intersects"); Ad=[[] for _ in El]; Cf=[set() for _ in El]
    for a,b in zip(A,B):
        if a>=b: continue
        x=El[a][0].intersection(El[b][0]); p=x.representative_point().coords[0]; ok=abs(zat(a,np.array(p))-zat(b,np.array(p)))<1.2
        if ok: Ad[a].append(b); Ad[b].append(a)
        elif x.area>.3: Cf[a].add(b); Cf[b].add(a)
    A,B=T.query([e[0].buffer(.75) for e in El],predicate="intersects")      # 隔着窄缝并排的路段也算相邻：rings 会闭合 0.7 m 以内的缝，缝两边的块必须看到同一片路面，否则边线在块间错开
    for a,b in zip(A,B):
        if a>=b or b in Ad[a] or b in Cf[a]: continue
        g=shapely.shortest_line(El[a][0],El[b][0]); q=np.array(g.coords)
        if g.length>1e-6 and abs(zat(a,q[0])-zat(b,q[-1]))<1.2: Ad[a].append(b); Ad[b].append(a)
    return El,Ad,Cf
def local(ids,reach=46.):
    """从若干单元出发沿连通关系走 reach 米以内的路面并集；与已收单元上下交叠的不收。
    路程只在路段之间量：路口铺面可以是上百米的细条，按它的中心算会把紧挨着的邻路提前截断，凭空多出一个路端"""
    El,Ad,Cf=G["El"],G["Ad"],G["Cf"]; import heapq; got={}; bad=set(); ce=G["Ec"]; h=[(0.,i,-1 if El[i][1][0]=="j" else i) for i in ids]
    while h:
        d,i,f=heapq.heappop(h)                                          # f：最近经过的路段，-1 表示从路口铺面出发还没上路
        if i in got or i in bad: continue
        got[i]=d; bad|=Cf[i]
        for j in Ad[i]:
            if j in got: continue
            if El[j][1][0]=="j": e,g=d+(.01 if f<0 else float(El[f][0].distance(El[j][0]))),f
            else: e,g=d+(.01 if f<0 else np.hypot(*(ce[j]-ce[f]))),j
            if e<reach: heapq.heappush(h,(e,j,g))
    return unary_union([El[i][0] for i in got])
def rings(U):
    """外轮廓内缩并平滑成闭合曲线"""
    U=U.buffer(.35,join_style="mitre").buffer(-.35,join_style="mitre"); U=unary_union([Polygon(g.exterior,[h for h in g.interiors if Polygon(h).area>3]) for g in getattr(U,"geoms",[U]) if g.area>4]); I=U.buffer(-INSET,quad_segs=12); I=I.buffer(-1.2).buffer(1.2,quad_segs=12); K=U.buffer(-.34,quad_segs=12); KB=K.boundary; O=[]
    for g in getattr(I,"geoms",[I]):
        if g.is_empty or g.area<12: continue
        for q in [g.exterior,*g.interiors]:
            if q.length<14: continue
            A=np.array(q.coords)[:-1]; S=smooth(A,True,2.4,.25)
            for _ in range(4):                                          # 平滑后仍越界的弯：沿法线整体内移，位移量沿线平滑过渡，不留折角
                pt=shapely.points(S); v=np.where(shapely.contains_xy(K,S[:,0],S[:,1]),0,shapely.distance(pt,KB))
                if v.max()<.02: break
                w=maximum_filter1d(v,17,mode="wrap"); w=gaussian_filter1d(w,6,mode="wrap")*1.05; t=np.roll(S,-1,0)-np.roll(S,1,0); t/=np.maximum(np.hypot(*t.T),1e-9)[:,None]; nn=np.c_[-t[:,1],t[:,0]]; c=S+nn*.3; ins=shapely.contains_xy(I,c[:,0],c[:,1]).mean()>.5; S=resamp(S+nn*(w if ins else -w)[:,None],.25,True); S=smooth(S,True,.6,.25)
            O.append(S)
    return U,O
def chart(k):
    """画一块：返回 (块号, 覆盖 u1 h×w, 种类 u1 h/2×w/2×3)"""
    c=G["CH"][k]; co,si=c["co"],c["si"]; w,h=c["w"],c["h"]; W,H=w*SS,h*SS; R=np.array([[co,si],[-si,co]]); f=lambda P:((np.asarray(P)[:,:2]@R.T-c["o"])/PX*SS)
    U,O=rings(local(c["el"])); im=Image.new("L",(W,H)); d=ImageDraw.Draw(im); ye=Image.new("L",(w,h)); dy=ImageDraw.Draw(ye); da=Image.new("L",(w,h)); dk=ImageDraw.Draw(da); zc=c["z"]; cz,cc=c["zp"]
    def zok(P): return abs(cz[cKDTree(cc).query(np.asarray(P)[:2])[1]]-P[2])<1.6
    def line(P,wd,yel=False,closed=False):
        P=np.asarray(P)[:,:2]; t=np.roll(P,-1,0)-np.roll(P,1,0) if closed else np.gradient(P,axis=0); t/=np.maximum(np.hypot(*t.T),1e-9)[:,None]; n=np.c_[-t[:,1],t[:,0]]*wd/2; A,B=f(P+n),f(P-n); m=len(P)
        lo=np.minimum(A,B); hi=np.maximum(A,B); vis=(hi[:,0]>-60)&(lo[:,0]<W+60)&(hi[:,1]>-60)&(lo[:,1]<H+60)
        for i in range(m if closed else m-1):
            j=(i+1)%m
            if vis[i] or vis[j]:
                d.polygon([*A[i],*A[j],*B[j],*B[i]],fill=255)
                if yel: q=(np.array([A[i],A[j],B[j],B[i]])/SS); m0=q.mean(0); q=m0+(q-m0)*[1,1]; dy.line([*((A[i]+B[i])/2/SS),*((A[j]+B[j])/2/SS)],fill=255,width=12)
    zr=c["r"]+3; ctr=c["c"]
    for P,z,s in G["patch"].hit(ctr,zr):
        if zok([*P.mean(0),z]): dk.polygon([tuple(x) for x in f(P)/SS],fill=int(s))
    for S in O:
        if np.min(np.hypot(*(S-ctr).T))<zr: line(S,LW,closed=True)
    for Q,yel in G["dash"].hit(ctr,zr):
        if zok(Q[len(Q)//2]): line(Q,LW,yel)
    for P,z,_ in G["poly"].hit(ctr,zr):
        if zok([*P.mean(0),z]): d.polygon([tuple(x) for x in f(P)],fill=255)
    a=np.asarray(im,"f4"); a=uniform_filter(a,2*SS,mode="nearest")[SS//2::SS,SS//2::SS]                  # 两个像素宽的盒滤波：覆盖率守恒，逐级缩小后线宽仍对
    g=np.zeros((h//2,w//2,3),"u1"); hb=lambda x:np.asarray(x.resize((w//2,h//2),Image.BOX)); g[...,0]=hb(ye); g[...,1]=hb(da); return k,np.clip(a+.5,0,255).astype("u1"),g
class Hit:
    def __init__(s,items,cen,rad): s.i=items; s.r=np.array(rad) if len(rad) else np.zeros(0); s.t=cKDTree(np.array(cen)) if len(items) else None; s.m=s.r.max() if len(s.r) else 0; s.c=np.array(cen)
    def hit(s,c,r): return [s.i[k] for k in s.t.query_ball_point(c,r+s.m) if np.hypot(*(s.c[k]-c))<r+s.r[k]] if s.t else []
def loose(M):
    """旧标线薄片里的箭头、斑马线、停止线、菱形、补丁：按连通件取多边形"""
    P=[];D=[]
    for n,q in M.items():
        if not n.startswith("W_marks"): continue
        for m,V,N,U,C,F in q.S:
            if not len(F): continue
            v=np.unique(np.round(V,1),axis=0,return_inverse=True)[1].ravel()[F]; from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
            k=v.max()+1; l=connected_components(coo_matrix((np.ones(len(v)*2),(np.r_[v[:,0],v[:,1]],np.r_[v[:,1],v[:,2]])),(k,k)),False)[1][v[:,0]]
            for x in np.unique(l):
                T=V[F[l==x]].astype(float)/100*[1,-1,1]; h=unary_union([Polygon(t[:,:2]).buffer(.002) for t in T]).convex_hull; s=int(C[F[l==x][0,0],0]); A=np.array(h.exterior.coords)[:-1]
                if h.area<.02 or len(A)<3: continue
                (P if m=="Paint" else D).append((A,float(T[...,2].mean()),255 if m=="Paint" else int(np.clip((1-s/255)*255,0,255))))
    return P,D
def tidy(P):
    """去掉压在一起的散件：斑马线、停止线优先，箭头和菱形碰到它们、伸出路面或落在路口里就整组去掉"""
    H=[Polygon(p[0]).buffer(0) for p in P]; T=shapely.STRtree(H); ar=np.array([h.area for h in H]); el=np.array([max(np.ptp(p[0]@R,0).max() for R in(np.eye(2),np.array([[.707,-.707],[.707,.707]]))) for p in P]); wide=np.array([h.minimum_rotated_rectangle for h in H],object)
    side=np.array([sorted(np.hypot(*np.diff(np.array(w.exterior.coords)[:3],axis=0).T)) for w in wide]); zeb=(side[:,0]>.40)&(side[:,0]<.60)&(side[:,1]>3.4); stop=(side[:,0]>.28)&(side[:,0]<.40)&(side[:,1]>.9); keep=np.ones(len(P),bool); grp=np.arange(len(P)); sm=~(zeb|stop)
    A,B=T.query([h.buffer(.12) if s else h for h,s in zip(H,sm)],predicate="intersects")
    for a,b in zip(A,B):
        if sm[a] and sm[b] and a<b and abs(P[a][1]-P[b][1])<1: grp[grp==grp[b]]=grp[a]
    HB=[h.buffer(.35) for h in H]; A,B=T.query(HB,predicate="intersects"); bad=set()
    for a,b in zip(A,B):
        if sm[a] and not sm[b] and abs(P[a][1]-P[b][1])<1: bad.add(grp[a])
    J=shapely.STRtree([j["pg"] for j in G["JN"]])
    for a in np.flatnonzero(sm):
        for k in J.query(H[a],predicate="intersects"):
            if abs(jz(G["JN"][k],P[a][0].mean(0))[0]-P[a][1])<1.2: bad.add(grp[a])
    keep=np.array([not(sm[a] and grp[a] in bad) for a in range(len(P))]); G["zeb"]=[(H[a].buffer(.7),P[a][1]) for a in np.flatnonzero(zeb|stop)]; return [p for p,k in zip(P,keep) if k],dict(斑马线条=int(zeb.sum()),停止线=int(stop.sum()),箭头菱形件=int(sm.sum()),去掉重叠件=int((~keep).sum()))
def dashes(Ln):
    """中线 3 m 实 6 m 空：每段连续区间内整数个周期，两端都从空档开始；支路中线到主路边即止"""
    O=[]; rank={r:(-1e9 if r==0 else -(d["W"].mean()*1e5+len(d["P"]))) for r,d in enumerate(G["RD"])}; nseg=0
    J=G["JN"]; JT=shapely.STRtree([j["pg"].buffer(.3) for j in J])
    for A,closed,yel,ids in Ln:
        n=len(A); ok=np.ones(n,bool); me=min(rank[r] for r in ids); own=set(ids)
        for i in range(n):
            q=Point(A[i,:2])
            for r,j,p,z in G["QN"].near(A[i,:2],1):
                if r not in own and rank[r]<me and abs(z-A[i,2])<1.5 and p.distance(q)<.6: ok[i]=False; break
        if closed and ok.all(): R=[np.r_[np.arange(n),0]]
        else:
            if closed: s=int(np.flatnonzero(~ok)[0]); I=(np.arange(n)+s)%n
            else: I=np.arange(n)
            o=ok[I]; e=np.flatnonzero(np.diff(np.r_[0,o.astype(int),0])); R=[I[a:b] for a,b in zip(e[::2],e[1::2])]
        for ix in R:
            B=A[ix]; s=np.r_[0,np.cumsum(np.hypot(*np.diff(B[:,:2],axis=0).T))]; L=s[-1]
            if L<7: continue
            loop=closed and ok.all(); k=max(int(round((L if loop else L-3)/9)),1); per=(L if loop else L-3)/k; nseg+=1
            for x in range(k if loop else k+1): a=x*per; t=np.linspace(a,min(a+3,L),13); O.append((np.c_[[np.interp(t,s,B[:,q]) for q in range(3)]].T,yel))
    T=shapely.STRtree([z[0] for z in G["zeb"]]); O=[o for o in O if not any(abs(G["zeb"][k][1]-o[0][6,2])<1.5 for k in T.query(LineString(o[0][:,:2]),predicate="intersects"))]          # 斑马线、停止线上不画中线
    return O,nseg
def pack(C):
    """按高度分层装箱：每层从最高的块开始，在高度最接近的 160 块里挑一组宽度正好填满整层的（子集和）"""
    o=sorted(range(len(C)),key=lambda k:(-C[k]["h"],k)); pg=0; y=0; U=PAGE//4
    while o:
        h=C[o[0]]["h"]; W=U-C[o[0]]["w"]//4; got=np.full(W+1,-1); got[0]=-2; order=[]                 # 宽度都是 4 的倍数
        for n,k in enumerate(o[1:161]):
            w=C[k]["w"]//4
            if w>W: continue
            new=np.flatnonzero((got[:W+1-w]!=-1)&(got[w:]==-1)); got[new+w]=n; order.append(n)
            if got[W]!=-1: break
        x=int(np.flatnonzero(got!=-1).max()); row=[o[0]]
        while x>0: k=o[1+got[x]]; row.append(k); x-=C[k]["w"]//4
        if y+h>PAGE: pg+=1; y=0
        x=0
        for k in row: C[k]["pg"],C[k]["x"],C[k]["y"]=pg,x,y; x+=C[k]["w"]
        y+=h; r=set(row); assert len(r)==len(row); o=[k for k in o if k not in r]
    return pg+1
def main():
    A=argparse.ArgumentParser(); A.add_argument("data"); A.add_argument("--roads",default=ROOT+"/stage3/data/roads.pkl"); A.add_argument("--tex",default=ROOT+"/stage2/tex"); A=A.parse_args(); D=A.data.rstrip("/")+"/"; t0=time.time(); say=lambda *a:print("%5.1fs"%(time.time()-t0),*a,flush=True)
    R=pickle.load(open(A.roads,"rb")); G.update(RD=R["RD"],JN=R["JN"],EDG=R["EDG"]); import road_surf; G["EDG"][13]=(lambda e:[(lambda q:q[:,:2]*[1,-1])(road_surf.narrow(13,np.c_[e[x]*[1,-1],e[x+2]])) for x in(0,1)]+[e[2],e[3]])(G["EDG"][13]); M=cb.read_mesh(D+"city_mesh.bin"); road_surf.obstacles(M); road_surf.rounded(G["JN"]); [J.update(tree=cKDTree(J["pts"][:,:2])) for J in G["JN"]]; G["QN"]=Quads(G["RD"],G["EDG"]); sp=ROOT+"/stage3/data/marks_src.pkl"
    if not os.path.exists(sp): pickle.dump(loose(M),open(sp,"wb"))
    P,K=pickle.load(open(sp,"rb")); P,st=tidy(P); say("散件",st,"补丁",len(K)); G["El"],G["Ad"],G["Cf"]=elements(); G["Ec"]=np.array([e[0].centroid.coords[0] for e in G["El"]]); Ln,nj=chains(); ds,ns=dashes(Ln); say("道路",len(G["RD"]),"连成",len(Ln),"条，端头相接",nj,"处，虚线",len(ds),"段")
    for l in open(D+"spots.txt"):                                      # 停车位白框
        w=l.split(); 
        if len(w)<5: continue
        x,y,z,a=map(float,w[1:5]); a=np.radians(a); c,s=np.cos(a),np.sin(a); f=lambda u,v:np.array([x+c*u-s*v,(y)+s*u+c*v]); L,B,h=2.62,1.22,.05
        for p,q in(((-L-h,-B-h),(L+h,-B+h)),((-L-h,B-h),(L+h,B+h)),((-L-h,-B),(-L+h,B)),((L-h,-B),(L+h,B))): P.append((np.array([f(p[0],p[1]),f(q[0],p[1]),f(q[0],q[1]),f(p[0],q[1])]),z,255))
    mk=lambda L:Hit(L,[p[0].mean(0)[:2] for p in L],[np.hypot(*(p[0][:,:2]-p[0][:,:2].mean(0)).T).max() for p in L]); G.update(poly=mk(P),patch=mk(K),dash=mk(ds))
    # ---- 三角形分块 ----
    qi=G["QN"]; own={}; jt=shapely.STRtree([J["pg"].buffer(.4) for J in G["JN"]]); parts=[]; eid={e[1]:i for i,e in enumerate(G["El"])}; jel={}
    for i,e in enumerate(G["El"]):
        if e[1][0]=="j": jel.setdefault(e[1][1],[]).append(i)
    zq=np.array([q[3] for q in qi.q]); rq=np.array([q[0] for q in qi.q])
    for n,q in M.items():
        if not (n.startswith(("W_road","W_junction")) or n=="W_seal_3_4"): continue
        rid=int(n[6:] or 0) if n.startswith("W_road") else -1
        for s in q.S:
            if s[0]!="Asphalt" or not len(s[5]): continue
            T=s[1][s[5]].astype(float)/100*[1,-1,1]; c=T.mean(1); key=np.full(len(c),-1)
            if rid<0:
                a,b=jt.query(shapely.points(c[:,:2]),predicate="within")
                for x in np.unique(b): i=a[b==x]; z=jz(G["JN"][x],c[i,:2]); g=np.abs(z-c[i,2])<1.6; key[i[g]]=1000000+x
            m=np.flatnonzero(key<0)
            if len(m):
                sel=np.flatnonzero(rq==rid) if rid>=0 else np.arange(len(rq)); t=cKDTree(qi.c[sel]); d,j=t.query(c[m,:2],k=min(24,len(sel))); cost=d+4*np.abs(zq[sel][j]-c[m,2][:,None]); j=sel[j[np.arange(len(m)),cost.argmin(1)]]; key[m]=[rq[x]*2000+qi.q[x][1]//CH for x in j]
            parts.append((s,key,T))
    ids=np.unique(np.concatenate([p[1] for p in parts])); C=[]; no={}
    for k in ids:
        X=np.vstack([T[key==k] for _,key,T in parts]); p=X.reshape(-1,3); h=shapely.MultiPoint(p[:,:2]).minimum_rotated_rectangle
        e=np.array(h.exterior.coords) if h.geom_type=="Polygon" else np.array([[0,0],[1,0],[1,1],[0,1],[0,0]]); a,b=e[1]-e[0],e[2]-e[1]; v=a if np.hypot(*a)>np.hypot(*b) else b; v=v/np.hypot(*v); co,si=v; Rm=np.array([[co,si],[-si,co]]); q=p[:,:2]@Rm.T; lo,hi=q.min(0)-PAD*PX,q.max(0)+PAD*PX; w,hh=[int(np.ceil(x/PX/4)*4) for x in hi-lo]
        cc=p[:,:2].mean(0); el=jel[k-1000000] if k>=1000000 else sorted({eid[("r",k//2000,min(x//3*3,(len(G["RD"][k//2000]["P"])-1-(not G["RD"][k//2000]["closed"]))//3*3))] for x in range(k%2000*CH,k%2000*CH+CH) if ("r",k//2000,x//3*3) in eid}); mid=(q.min(0)+q.max(0))/2@Rm; no[k]=len(C)
        C.append(dict(co=co,si=si,o=lo,w=w,h=hh,el=el,z=0,zp=(X.mean(1)[:,2],X.mean(1)[:,:2]),c=mid,r=np.hypot(*(hi-lo))/2))
    np_=pack(C); G["CH"]=C; say("块",len(C),"页",np_,"占用 %.0f%%"%(100*sum(c["w"]*c["h"] for c in C)/np_/PAGE**2),"最大块",max(c["w"] for c in C),max(c["h"] for c in C)); assert np_<=2
    pages=[np.zeros((PAGE,PAGE),"u1") for _ in range(np_)]; kind=[np.zeros((PAGE//2,PAGE//2,3),"u1") for _ in range(np_)]
    with mp.get_context("fork").Pool(8) as po:
        for k,a,g in po.imap_unordered(chart,range(len(C)),16): c=C[k]; pages[c["pg"]][c["y"]:c["y"]+c["h"],c["x"]:c["x"]+c["w"]]=a; kind[c["pg"]][c["y"]//2:(c["y"]+c["h"])//2,c["x"]//2:(c["x"]+c["w"])//2]=g
    say("画完")
    for i in range(2):
        a=pages[i] if i<np_ else np.zeros((4,4),"u1"); g=kind[i] if i<np_ else np.zeros((4,4,3),"u1"); Image.fromarray(a).save(f"{A.tex}/T_marks{i}.png",compress_level=1); Image.fromarray(g).save(f"{A.tex}/T_markk{i}.png",compress_level=1)
    # 变换表：4 个定点数（各 24 位）+ 页号；着色器里 px = (co*x' + si*y') + tx，x'、y' 为引擎厘米坐标除以 6
    T=np.zeros((4,1<<int(np.ceil(np.log2(len(C)))),4),"u1"); T[...,3]=255; S=1/(PX*100)
    for k,c in enumerate(C):
        m=np.array([[c["co"],-c["si"]],[-c["si"],-c["co"]]]); t=np.array([c["x"],c["y"]])-c["o"]/PX; v=[(t[0]+BIAS)/(2*BIAS),(t[1]+BIAS)/(2*BIAS),(c["co"]+1)/2,(c["si"]+1)/2]; c["m"],c["t"]=m*S,t
        for r in range(4): x=min(int(round(v[r]*(2**24-1))),2**24-1); assert x>=0; T[r,k,:3]=[x>>16,x>>8&255,x&255]
        T[0,k,3]=c["pg"]
    Image.fromarray(T).save(f"{A.tex}/T_markt.png")
    for s,key,_ in parts:
        cid=np.array([no[k] for k in key]); F=s[5]; pr=F.ravel().astype(np.int64)*100000+np.repeat(cid,3); u,inv=np.unique(pr,return_inverse=True); vi=u//100000; s[1],s[2],s[4]=s[1][vi],s[2][vi],s[4][vi]; s[3]=np.c_[(u%100000)+OFF,np.zeros(len(u))].astype("f4"); s[5]=inv.reshape(-1,3).astype("i4")
    line={(183,183,173),(191,158,45),(188,188,178),(193,193,186)}; gone=0
    for n in list(M):
        q=M[n]
        if n=="W_mark" or n.startswith("W_marks"): gone+=sum(len(s[5]) for s in q.S); del M[n]; continue
        if not n.startswith(("W_trim_deck","W_seal")): continue
        for s in q.S:
            if s[0]!="Paint" or not len(s[5]): continue
            nn=cb.face(s[1],s[5]); up=nn[:,2]>.7*np.linalg.norm(nn,axis=1); c=s[4][s[5][:,0],:3]; k=~np.array([tuple(int(y) for y in x) in line for x in c]); gone+=int((~k).sum()); F=s[5][k]; us,fi=np.unique(F,return_inverse=True); s[1],s[2],s[3],s[4]=[x[us] for x in s[1:5]]; s[5]=fi.reshape(-1,3).astype("i4")
        q.S=[s for s in q.S if len(s[5])]
        if not q.S: del M[n]
    # 井盖、雨水篦：顺着路面坡度贴平，高出路面不到 5 mm
    import seal_road as sr; I=cb.read_inst(D+"city_inst.bin"); RT=sr.road_tris(M)
    def top(P,z): J,Z=sr.heights(RT,P); g=np.abs(Z-z[J])<.6; o=np.full(len(P),np.nan); np.fmax.at(o,J[g],Z[g]); return o
    for nm,hh in(("F_manhole",.024),("F_drain",.022)):
        A=I[nm]; P=A[:,:3].astype(float)/100; z0=top(P[:,:2],P[:,2]); gx=(top(P[:,:2]+[.35,0],P[:,2])-top(P[:,:2]-[.35,0],P[:,2]))/.7; gy=(top(P[:,:2]+[0,.35],P[:,2])-top(P[:,:2]-[0,.35],P[:,2]))/.7; ok=np.isfinite(z0+gx+gy)
        if nm=="F_manhole": yaw=np.where(ok,np.degrees(np.arctan2(gy,gx)),A[:,3]); sl=np.hypot(gx,gy)
        else: yaw=A[:,3]; sl=gx*np.cos(np.radians(yaw))+gy*np.sin(np.radians(yaw))
        A[ok,3]=yaw[ok]; A[ok,4]=np.degrees(np.arctan(sl[ok])); A[ok,7]=.2; A[ok,2]=z0[ok]*100+.05; say(nm,"贴平",int(ok.sum()),"/",len(A))
    cb.write_inst(D+"city_inst.bin",I); cb.write_mesh(D+"city_mesh.bin",M); cb.write_static(D,M); say("删掉标线薄片三角形",gone); pickle.dump([{k:c[k] for k in("m","t","pg","x","y","w","h")} for c in C],open("/tmp/sa/charts.pkl","wb"))
if __name__=="__main__": main()
