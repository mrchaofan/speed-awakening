"""封口面的外形：桥台成形、路口缺口补护栏挡墙、岩壁条纹修正、封口面形状自查。由 seal_city.py 调用；单独运行 seal_shape.py Data目录 只做自查。
坐标为 UE 系的米（y 已取反）。"""
import sys; import numpy as np, citybin as cb, seal_road as sr
from scipy.spatial import cKDTree
def terrain(M): return next(q for q in M["W_terrain"].S if q[0]=="Ground")
def ground_z(tt,P):
    I,Z=sr.heights(sr.near(tt,P,2),P); z=np.full(len(P),np.nan); np.fmax.at(z,I,Z); return z
def sheet(S,mat,A,top,bot,both=True,out=None):
    """沿折线 A（n×2）从 top 到 bot 的竖墙；both=两面都做，否则只朝 out"""
    n=len(A); V=np.vstack([np.c_[A,top],np.c_[A,bot]]); i=np.arange(n-1); F=np.vstack([np.c_[i,i+1,i+1+n],np.c_[i,i+1+n,i+n]])
    if both: F=np.vstack([F,F[:,::-1]])
    elif (cb.face(V,F)[:,:2]*out).sum()<0: F=F[:,::-1]
    S.add(mat,V,F)
def abutments(M,S,T):
    """桥侧裙墙深度在一段内由“薄板边”跳到“触地”处原是悬空倒三角：削平成等高板边，并在触地端立一道横贯桥宽、底边埋进地形的台身，与两侧裙墙合成 U 形桥台"""
    q=terrain(M); tt=q[1][q[5]].astype(float)/100; R=dict(削平三角=0,台身=0,有路不立=0,太深不立=0)
    for k,m in M.items():
        if not k.startswith("W_deck"): continue
        q=next((s for s in m.S if s[0]=="Concrete"),None)
        if q is None: continue
        X=q[1][q[5]].astype(float)/100; n=cb.face(q[1],q[5]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; sf=np.flatnonzero(abs(n[:,2])<.1); soff=X[n[:,2]<-.7]
        if not len(sf) or not len(soff): continue
        P=X[sf].reshape(-1,3); u,inv=np.unique(np.round(P[:,:2]*20).astype(int),axis=0,return_inverse=True); F=inv.reshape(-1,3); N=len(u); lo=np.full(N,9e9); hi=-lo; np.minimum.at(lo,inv.ravel(),P[:,2]); np.maximum.at(hi,inv.ravel(),P[:,2]); xy=u/20.; d=hi-lo
        E=np.sort(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1); E=np.unique(E[E[:,0]!=E[:,1]],axis=0); sw=d[E[:,0]]>d[E[:,1]]; E[sw]=E[sw][:,::-1]; E=E[(d[E[:,0]]<1.)&(d[E[:,1]]>1.9)]
        if not len(E): continue
        g=ground_z(tt,xy[E[:,0]]); E=E[~(g>lo[E[:,0]]-1.)]            # 浅端本来就贴着地面的不算
        kill=np.zeros(len(q[5]),bool); fr=[]; nb={}; gu=ground_z(tt,xy); gu=np.where(np.isfinite(gu),gu,-1e9)
        for x,y in np.unique(np.sort(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1),axis=0):
            if x!=y: nb.setdefault(x,[]).append(y); nb.setdefault(y,[]).append(x)
        more=[]; hold=set()
        for a,b in E:                                                   # 从触地端继续往里走，直到地面高过板边下沿
            path=[(a,b)]; L=0.; pa,c=a,b
            while gu[c]<hi[c]-1.15 and L<30:
                w=[y for y in nb[c] if y!=pa and np.hypot(*(xy[y]-xy[c]))>.05 and (xy[y]-xy[c])@(xy[c]-xy[pa])>0]
                if not w: L=99; break
                y=min(w,key=lambda y:np.hypot(*(xy[y]-xy[c]))); L+=np.hypot(*(xy[y]-xy[c])); path.append((c,y)); pa,c=c,y
            if L<30: more+=path; R["山坡接住"]=R.get("山坡接住",0)+1
            elif L==99: more+=path; hold.add(c)                         # 裙墙到头仍没接到山坡：整段削平，在尽头立台身
            else: more.append((a,b)); hold.add(b)
        E=np.array(list(dict.fromkeys(more)))
        for a,b in E:
            t=(F==a).any(1)&(F==b).any(1)
            if not t.any(): continue
            kill[sf[t]]=True; R["削平三角"]+=int(t.sum()); nn=n[sf[t]].mean(0)[:2]; sheet(S,"Concrete",xy[[a,b]]-nn/np.linalg.norm(nn)*.04,np.array([hi[a],hi[b]]),np.array([hi[a],hi[b]])-1.25,False,nn); b in hold and fr.append((b,-nn/np.linalg.norm(nn)))
        q[5]=q[5][~kill]
        if not fr: continue
        B=np.array([b for b,_ in fr]); D=np.array([v for _,v in fr]); used=set()
        for i,b in enumerate(B):
            if i in used: continue
            used.add(i); e=xy[B]-xy[b]; L=np.hypot(*e.T); c=[j for j in range(len(B)) if j not in used and 4<L[j]<26 and (e[j]@D[i])>.45*L[j] and (-e[j]@D[j])>.45*L[j] and abs(hi[B[j]]-hi[b])<2.5]
            if c: j=min(c,key=lambda j:L[j]); used.add(j); end=xy[B[j]]
            else: end=xy[b]+D[i]*30
            w=np.hypot(*(end-xy[b])); s=np.linspace(0,w,int(w/.75)+2); A=xy[b]+(end-xy[b])*(s/w)[:,None]; I,Z=sr.heights(sr.near(soff,A,2),A); top=np.full(len(A),np.nan); ok=abs(Z-hi[b])<3; np.fmin.at(top,I[ok],Z[ok]); top[0]=np.nanmin([hi[b]-.02,top[1]]) if np.isfinite(top[1]) else hi[b]-.02
            if c and np.isnan(top[-1]): top[-1]=hi[B[j]]-.02
            gz=ground_z(tt,A); good=np.isfinite(top)&np.isfinite(gz); stop=np.flatnonzero(~good|(gz>top+.3)); m1=stop[0]+1 if len(stop) and good[stop[0]] else (stop[0] if len(stop) else len(A)); A,top,gz=A[:m1],top[:m1],gz[:m1]
            if len(A)<3: continue
            I,Z=sr.heights(sr.near(T,A,2),A)
            if ((Z<top[I]-1.)&(Z>gz[I]-.8)).any(): R["有路不立"]+=1; continue
            if (top-gz).max()>8.5: R["太深不立"]+=1; continue
            if ((top-gz)>.5).mean()<.6 and top[0]-gz[0]<1.5: R["露头太少不立"]=R.get("露头太少不立",0)+1; continue      # 只露一个楔角的不立，山坡自己接住板底
            sheet(S,"Concrete",A,top+.03,np.minimum(gz,np.r_[gz[1:],gz[-1]])-.7); R["台身"]+=1
    return R
def renormal(M):
    """地面材质按法线选投影面：顶点法线与三角形朝向差 60° 以上会拉成条纹，这些三角形改用自身法线"""
    q=terrain(M); F=q[5]; n=cb.face(q[1],F); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; bad=np.flatnonzero(((q[2][F]*n[:,None]).sum(2)).min(1)<.5); v=F[bad].ravel(); o=len(q[1]); F=F.copy(); F[bad]=np.arange(len(v)).reshape(-1,3)+o
    q[1],q[3],q[4]=[np.vstack([q[x],q[x][v]]) for x in(1,3,4)]; q[2]=np.vstack([q[2],np.repeat(n[bad],3,0).astype("f4")]); q[5]=F.astype("i4"); return len(bad)
# 路口外缘缺护栏的弧段：控制点从已有护栏端头接到下一段端头，朝外方向在行进方向左/右
GAPS=[("r9西",[(-1237.79,-954.51),(-1236.3,-956.35),(-1234.2,-957.5),(-1232.1,-958.15),(-1229.94,-958.40)]),
      ("r9东",[(-1223.57,-956.28),(-1222.2,-953.9),(-1220.9,-951.9),(-1219.5,-949.5),(-1218.0,-946.8),(-1216.88,-944.26)])]
def parapets(M,S,T,G):
    """补路缘：沥青补到平滑弧线，护栏截面同原模型（混凝土底座 + 双钢管 + 立柱），外侧挡墙落到地形下"""
    from scipy.interpolate import CubicSpline
    q=terrain(M); tt=q[1][q[5]].astype(float)/100; R={}
    for nm,L in G:                                                      # 沉到下层路面里的端头先抬回路面
        if nm!="W_guard57_c1": continue
        Q=np.vstack(L)/100.; D=Q[:,2:4]/np.linalg.norm(Q[:,2:4],axis=1)[:,None]; P=Q[:,:2]-D*.5; z=np.full(len(P),np.nan); I,Z=sr.heights(sr.near(T,P,2),P); np.fmax.at(z,I,Z); up=np.where(np.isfinite(z)&(z>Q[:,4]+.02),z-Q[:,4],0); kt=cKDTree(Q[:,:2])
        for s in M[nm].S: j=kt.query(s[1][:,:2]/100)[1]; s[1]=s[1].copy(); s[1][:,2]+=100*up[j]
        for l in L: l[:,4]+=100*up[kt.query(l[:,:2]/100.)[1]]
        R["抬回护栏端头m"]=round(float(up.max()),2)
    for nm,C in GAPS:
        C=np.array(C); s=np.r_[0,np.cumsum(np.hypot(*np.diff(C,axis=0).T))]; t=np.linspace(0,s[-1],int(s[-1]/.6)+1); A=np.c_[[CubicSpline(s,C[:,x])(t) for x in(0,1)]].T; d=np.gradient(A,axis=0); d/=np.hypot(*d.T)[:,None]; D=np.c_[-d[:,1],d[:,0]]; cen=np.array([-1227.,-945.]); D*=np.sign(((cen-A)*D).sum(1).sum())
        P=A-D*1.9; I,Z=sr.heights(sr.near(T,P,2),P); z=np.full(len(P),np.nan); np.fmax.at(z,I,Z); z=np.interp(t,t[np.isfinite(z)],z[np.isfinite(z)]); z=np.convolve(np.pad(z,2,"edge"),np.ones(5)/5,"valid"); n=len(A)
        def strip(mat,a,b,ref,c=(255,255,255,255)):
            V=np.vstack([a,b]); i=np.arange(n-1); F=np.vstack([np.c_[i,i+1,i+1+n],np.c_[i,i+1+n,i+n]]); f=cb.face(V,F); r=(f*ref[np.r_[i,i]]).sum(1)<0; F[r]=F[r][:,::-1]; S.add(mat,V,F,c)
        U=np.tile([0,0,1.],(n,1)); D3=np.c_[D,np.zeros(n)]; at=lambda a,b:np.c_[A+D*a,z+b]
        def row(o):                                                     # 有路面处压在原路面下 1.5 cm，没有路面处用路缘高程
            B=A+D*o; I,Z=sr.heights(sr.near(T,B,2),B); h=np.full(n,np.nan); k=abs(Z-z[I])<.8; np.fmax.at(h,I[k],Z[k]); return np.c_[B,np.where(np.isfinite(h),h-.015,z-.012)]
        rw=[row(o) for o in(-2.3,-1.7,-1.1,-.6,-.2)]+[at(.02,-.012)]; [strip("Asphalt",x,y,U) for x,y in zip(rw,rw[1:])]
        for (a,b),(e,f),r in(((0,-.1),(0,.5),-D3),((0,.5),(.06,.58),U-D3),((.06,.58),(.29,.58),U),((.29,.58),(.35,.5),U+D3),((.35,.5),(.35,-1.2),D3)): strip("Concrete",at(a,b),at(e,f),r)
        gz=ground_z(tt,A+D*.35); gz=np.where(np.isfinite(gz),gz,z-6); sheet(S,"Concrete",A+D*.35,z-1.15,np.minimum(gz-.7,z-1.6))
        for h in(.80,1.02):
            ring=[np.c_[A+D*(.17+np.cos(w)*.05),z+h+np.sin(w)*.05] for w in np.arange(6)*np.pi/3]
            for x in range(6): w=(x+.5)*np.pi/3; strip("Metal",ring[x],ring[(x+1)%6],D3*np.cos(w)+U*np.sin(w),(140,147,153,107))
        for i in range(2,n-1,3): post(S,A[i]+D[i]*.17,D[i],z[i])
        for i in(0,n-1): post(S,A[i]+D[i]*.17,D[i],z[i],.24,.36,-.1,1.16,"Concrete",(255,255,255,255))     # 两端与旧护栏交接处立端柱
        R[nm]=round(float(s[-1]),1)
    return R
def pinch(M,S,T,mv):
    """13 号支路在车站楼前：楼体占进车道 0.5~2.5 m。路面已由 road_surf.narrow 收窄，这里把车流线按新宽度等比收拢"""
    a=np.array([5.5,26.6]); b=np.array([-38.,75.]); t=(b-a)/np.hypot(*(b-a)); nn=np.array([t[1],-t[0]]); nn=nn if nn[0]<0 else -nn; W=10.; K=lambda s:np.interp(s,[-3.4,2,12,33,44,47,60],[9.6,8.45,8.15,7.7,7.1,7.1,9.95]); s=np.arange(-3.4,60.1,.8); R3=sr.near(T,np.vstack([a-8,a+t*60+nn*12,a+t*60,a+nn*12]),6); R3=R3[(R3[:,:,2].min(1)>50)&(R3[:,:,2].max(1)<66)]
    def rz(P,z0=None):
        I,Z=sr.heights(R3,P); z=np.full(len(P),np.nan); np.fmax.at(z,I,Z); g=np.isfinite(z); return np.interp(np.arange(len(P)),np.flatnonzero(g),z[g]) if z0 is None else np.where(g,z,z0)
    k=np.convolve(np.pad(K(s),2,"edge"),np.ones(5)/5,"valid")
    cnt=0
    def move(P):                                                       # 横向等比收拢；返回新位置与是否在区内
        d=P[:,:2]-a; u,o=d@t,d@nn; m=(u>-3.4)&(u<60)&(o>-.3)&(o<W+.4)&(P[:,2]>50)&(P[:,2]<66); f=np.where(m,o*(np.interp(u,s,k)/W-1),0); return P[:,:2]+nn*f[:,None],m
    for nm,m in M.items():
        if not nm.startswith(("W_mark","W_deck13")): continue
        for q in m.S:
            if q[0]!="Paint" or not len(q[1]): continue
            X=q[1].astype(float)/100; N,h=move(X)
            if not h.any(): continue
            h&=np.isin(np.arange(len(X)),q[5]); z1=rz(N[h],np.nan); g=np.isfinite(z1)&(abs(z1-X[h,2])<.5); j=np.flatnonzero(h)[g]; q[1]=q[1].copy(); q[1][j]=np.c_[N[j],z1[g]+.018]*100; cnt+=len(j)
    ln=0
    for L in mv:
        X=L.astype(float)/100; N,h=move(X)
        if h.any(): L[h,:2]=(N[h]*100).astype("f4"); ln+=1
    return dict(路缘长=round(float(s[-1]-s[0]),1),最窄=round(float(k.min()),2),收拢标线顶点=cnt,车流线=ln)
def post(S,c,D,z,w=.09,l=.09,b=.5,h=1.1,mat="Metal",col=(140,147,153,107)):
    t=np.array([-D[1],D[0]]); B=np.array([c+D*x*l/2+t*y*w/2 for x,y in((-1,-1),(1,-1),(1,1),(-1,1))]); V=np.vstack([np.c_[B,np.full(4,z+b)],np.c_[B,np.full(4,z+h)]]); F=np.array([[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7],[4,5,6],[4,6,7]]); f=cb.face(V,F); r=(f*(V[F].mean(1)-V.mean(0))).sum(1)<0; F[r]=F[r][:,::-1]; S.add(mat,V,F,col)
def patches(X):
    """共面相连的三角形并成片：返回每片的三角形号"""
    from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    n=cb.face(X.reshape(-1,3),np.arange(len(X)*3).reshape(-1,3)); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; id=np.unique(np.round(X.reshape(-1,3)*50).astype(int),axis=0,return_inverse=True)[1].reshape(-1,3); e=np.sort(np.stack([id[:,[0,1]],id[:,[1,2]],id[:,[2,0]]],1).reshape(-1,2),1); t=np.repeat(np.arange(len(X)),3); o=np.lexsort((e[:,1],e[:,0])); e,t=e[o],t[o]; a=[];b=[]
    for w in(1,2,3): j=np.flatnonzero((e[w:]==e[:-w]).all(1)); j=j[(n[t[j]]*n[t[j+w]]).sum(1)>.97]; a.append(t[j]); b.append(t[j+w])
    a,b=np.concatenate(a),np.concatenate(b); c=connected_components(coo_matrix((np.ones(len(a)),(a,b)),(len(X),len(X))),False)[1]; o=np.argsort(c,kind="stable"); return np.split(o,np.flatnonzero(np.diff(c[o]))+1),id,n
def shapes(M,sa,I,D,log=print,area=.8,ang=35):
    """自查：可驾驶视点看得见的封口面里，露在外面的锐角片。返回 [(网格,材质,面积,角度,顶点,片中心,视点)]"""
    sc=sa.Scene(D,M,I); P=sa.views(sc.M,seed=11); up=sc.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); room=np.minimum(up["tf"],up["tb"]); V=P[room>1.9]+[0,0,1.6]; tt=terrain(M); tt=tt[1][tt[5]].astype(float)/100; out=[]
    for k,m in M.items():
        if not k.startswith("W_seal_"): continue
        for q in m.S:
            if q[0] in("Metal","Asphalt"): continue
            X=q[1][q[5]].astype(float)/100
            if not len(X): continue
            G,id,n=patches(X)
            for g in G:
                ar=np.linalg.norm(cb.face(X[g].reshape(-1,3),np.arange(len(g)*3).reshape(-1,3)),axis=1).sum()/2
                if ar<area or abs(n[g[0],2])>.8: continue
                an={};pos={}
                for t in g:
                    for c in range(3): a,b,e=X[t,c],X[t,(c+1)%3],X[t,(c+2)%3]; u,v=b-a,e-a; w=np.degrees(np.arccos(np.clip(u@v/(np.linalg.norm(u)*np.linalg.norm(v)+1e-9),-1,1))); an[id[t,c]]=an.get(id[t,c],0)+w; pos[id[t,c]]=a
                for v,w in an.items():
                    if w<ang: out.append([k,q[0],round(float(ar),1),round(float(w)),pos[v],X[g].reshape(-1,3).mean(0),n[g[0]]])
    if not out: return []
    A=np.array([o[4] for o in out]); C=np.array([o[5] for o in out]); nn=np.array([o[6] for o in out]); probe=A+(C-A)/np.maximum(np.linalg.norm(C-A,axis=1),1e-9)[:,None]*.25+nn*.03; kt=cKDTree(V[:,:2]); R=[];own=[]
    for i,p in enumerate(probe):                                        # 尖角旁 0.25 m 处能否被 45 m 内的车内视点看见
        j=np.array(kt.query_ball_point(p[:2],45),int)
        if not len(j): continue
        j=j[((V[j]-p)@nn[i])>.2]; j=j[np.argsort(np.linalg.norm(V[j]-p,axis=1))[:40]]
        for x in j: d=p-V[x]; L=np.linalg.norm(d); R.append(np.r_[V[x],d/L]); own.append((i,L))
    if not R: return []
    H=sc.cast(2,np.array(R)); see={}
    for (i,L),h in zip(own,H):
        if min(h["tb"],h["tf"])>L-.12: see.setdefault(i,[]).append(h["o"])
    r=[out[i][:4]+[out[i][4].round(1).tolist(),out[i][5].round(1).tolist(),np.array(v[0]).round(1).tolist(),len(v)] for i,v in see.items()]; r.sort(key=lambda x:-x[2]); log("露在外面的锐角片",len(r),"（锐角顶点总数",len(out),"）"); return r
def seen(sc,R,n=14):
    """按引擎的单面剔除逐条找真正看得见的第一面：返回 距离、网格名、材质、途中是否穿过背面（穿过的说明原来就是漏洞）"""
    o=R[:,:3].astype(float).copy(); d=np.zeros(len(R)); nm=np.full(len(R),"",object); mt=nm.copy(); thru=np.zeros(len(R),bool); cur=np.arange(len(R))
    for _ in range(n):
        q=sc.cast(2,np.c_[o[cur],R[cur,3:]]); e=np.minimum(q["tb"],q["tf"]); hit=e<1e8; bk=q["tb"]<q["tf"]-.01; a,b=sc.who(q); f=hit&~bk; i=cur[f]; nm[i]=a[f]; mt[i]=b[f]; d[i]+=e[f]; d[cur[~hit]]=1e9; g=hit&bk; j=cur[g]; thru[j]=True; d[j]+=e[g]+.002; o[j]+=R[j,3:]*(e[g]+.002)[:,None]; cur=j
        if not len(cur): break
    return d,nm,mt,thru
def prune(M,Q,own,I,sa,D,step=1,log=print):
    """裙边逐块复核：Q 为候选四边形（n×4×3 米）。原来不穿背面就能看到它后面 25 m 内的行人、街具、店面、楼的，整条边撤掉；露出的背面交给反向面，外形不变。
    例外：撤掉后车内仍能看到大片护坡盖板底面的（under），保留封口墙——盖板照样挡视线，留个空心端头只会更假"""
    T=np.stack([Q[:,[0,1,2]],Q[:,[0,2,3]]],1).reshape(-1,3,3); m=cb.Mesh("W_seal_try",1,0); m.add("Concrete",(T.reshape(-1,3)*100),np.arange(len(T)*3).reshape(-1,3)); b=sa.Scene(D,{**M,"W_seal_try":m},I); a=sa.Scene(D,M,I); P=sa.views(M,seed=5)[::step]; up=a.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); V=P[np.minimum(up["tf"],up["tb"])>2]+[0,0,1.6]
    kt=cKDTree(V); c=Q.mean(1); R=[];ow=[]; g=np.random.default_rng(3)
    for i in range(len(Q)):                                             # 每块在上面撒点，从 60 m 内的车内视点看过去
        j=np.array(kt.query_ball_point(c[i],60),int)
        if not len(j): continue
        j=j[np.argsort(np.linalg.norm(V[j]-c[i],axis=1))]; j=np.r_[j[:35],g.choice(j[35:],min(len(j)-35,35),False)] if len(j)>35 else j; w=g.random((len(j),2)); p=Q[i,0]*((1-w[:,:1])*(1-w[:,1:]))+Q[i,1]*(w[:,:1]*(1-w[:,1:]))+Q[i,2]*(w[:,:1]*w[:,1:])+Q[i,3]*((1-w[:,:1])*w[:,1:]); d=p-V[j]; L=np.linalg.norm(d,axis=1); R.append(np.c_[V[j],d/L[:,None]]); ow+=[(i,x) for x in L]
    if not R: return np.zeros(len(Q),bool)
    R=np.vstack(R); ow=np.array(ow); da,na,ma,th=seen(a,R); hit=(da>ow[:,1]+.6)&(da<ow[:,1]+25)&~th&np.array([str(x)[:2] in("H_","F_","P_","B_","T_","S_") and str(x)[:4] not in("F_ad","F_la") for x in na]); bad=np.bincount(ow[hit,0].astype(int),minlength=len(Q)); r=np.isin(own,own[bad>=2]); u=under(M,a,V,Q,own,r); log("裙边候选",len(Q),"挡住原景",int(r.sum()),"其中盖板底面外露仍保留",int((r&u).sum())); return r&~u
OPEN=[(-1190.5,-833.5,9)]      # (x, y, 半径)：盖板正悬在店门前平台上空，砌封口墙会把店面封死，这里不砌
CUT={"W_wall51":list(range(12))}      # 用户同意剪掉的盖板三角形（Ground 段内编号）：悬在 (-1190,-833) 店门前平台上空。只此一处，其余原模型面一律不删
def uncover(M,O):
    """剪掉 CUT 列出的三角形，原网格先备份到输出目录 seal_<网格>_原网格.bin；剪口随后由裙边与反向面收边。碰撞直接用同一网格，自动一致。seal_city.py 加 --keep-cover 关闭"""
    for k,t in CUT.items():
        cb.write_mesh(O+f"seal_{k}_原网格.bin",{k:M[k]}); s=next(s for s in M[k].S if s[0]=="Ground"); X=s[1][s[5][t]]/100; print("剪盖板",k,"Ground 三角形",t); [print("  ",i,x.round(2).tolist()) for i,x in zip(t,X)]; s[5]=np.delete(s[5],t,0)
    OPEN.clear()
def drop(M,I,A0):
    """原来长在剪掉的盖板上的植物，落到正下方的坡或平台上，保持原来的入土深度。A0 为 uncover 备份的原网格"""
    G=np.vstack([terrain(M)[1][terrain(M)[5]]]+[m.tri(("Paver",)) for k,m in M.items() if k[:2]=="S_"]).astype(float)/100; R=[]
    for k,t in CUT.items():
        s=next(s for s in A0[k].S if s[0]=="Ground"); T=s[1][s[5][t]].astype(float)/100
        for q in [q for q in I if q[:2]=="V_" and len(I[q])]:
            P=I[q][:,:3].astype(float)/100; j,z=sr.heights(T,P[:,:2])
            for i,h in sorted({int(a):float(b) for a,b in zip(j,z) if abs(P[a,2]-b)<1.2}.items()):
                g=sr.heights(sr.near(G,P[i:i+1],3),P[i:i+1,:2])[1]; g=g[g<h]
                if len(g): I[q][i,2]-=100*(h-g.max()); R.append((q,i,P[i].round(2).tolist(),"降",round(h-float(g.max()),2)))
    return R
def settle(D,O,M,I):
    """收尾核对落地：修前贴地（±5 cm）、修后离地 3~50 cm 的实例落回原来的间隙（楼前平台收到路面下后，停在上面的车、电动车、垃圾桶）；护栏立柱跟随所在护栏的升降"""
    import seal_audit as sa; A=cb.read_mesh(D+"city_mesh.bin"); J=cb.read_inst(D+"city_inst.bin"); R={}
    K=[k for k in I if k[:2] in("T_","F_","H_") and k not in("F_post","F_lamp") and len(I[k])]
    def low(X,Y):
        P=np.vstack([Y[k][:,:3] for k in K]).astype(float)/100; h=sa.Scene("",{k:m for k,m in X.items() if k[:2] in("W_","S_") and k!="W_water"},{}).cast(2,np.c_[P+[0,0,.6],np.tile([0,0,-1.],(len(P),1))]); return np.minimum(h["tb"],h["tf"])-.6
    a,b=low(A,J),low(M,I); o=np.cumsum([0]+[len(I[k]) for k in K])
    for n,k in enumerate(K):
        x,y=a[o[n]:o[n+1]],b[o[n]:o[n+1]]; j=np.flatnonzero((abs(x)<.05)&(y-x>.03)&(y-x<.5))
        if len(j): I[k]=I[k].copy(); I[k][j,2]-=100*(y-x)[j]; R[k]=len(j)
    def base(G,P):                                                      # 立柱 → 最近护栏段的 (护栏号, 段上插值高程+50cm, 距离)
        X=[(n,q[:-1],q[1:]) for n,(_,L) in enumerate(G) for q in L if len(q)>1]; N=np.concatenate([np.full(len(a),n) for n,a,_ in X]); a,b=[np.vstack([x[c] for x in X])[:,[0,1,4]].astype(float)/100 for c in(1,2)]; a[:,2]+=.5; b[:,2]+=.5
        _,j=cKDTree((a+b)/2).query(P,k=12); d=b[j]-a[j]; t=np.clip(((P[:,None,:2]-a[j][:,:,:2])*d[:,:,:2]).sum(2)/np.maximum((d[:,:,:2]**2).sum(2),1e-9),0,1); C=a[j]+t[:,:,None]*d; return N[j],C,np.hypot(*(C[:,:,:2]-P[:,None,:2]).transpose(2,0,1))
    ga,gb=[cb.read_guards(x+"guards.bin") for x in(D,O)]; P,Q=[x["F_post"][:,:3].astype(float)/100 for x in(J,I)]; n0,C,d=base(ga,P); e=np.abs(C[:,:,2]-P[:,2:])+d; k=e.argmin(1); r=np.arange(len(P)); nm=n0[r,k]; ok=(abs(C[r,k,2]-P[:,2])<.05)&(d[r,k]<.4)
    n1,C,d=base(gb,Q); same=np.array([x[0] for x in ga])[nm][:,None]==np.array([x[0] for x in gb])[n1]; d=np.where(same,d,9e9); k=d.argmin(1); e=C[r,k,2]-Q[:,2]; j=np.flatnonzero(ok&(d[r,k]<.4)&(abs(e)>.03)&(abs(e)<2))
    if len(j): I["F_post"]=I["F_post"].copy(); I["F_post"][j,2]+=100*e[j]; R["F_post"]=len(j)
    return R
def nanite(M,A0):
    """修顺细分与补面让一批带碰撞的 W_ 网格变大，它们原来不走 Nanite，会白白加重渲染线程和阴影：凡新增或变大、且超过 300 面的一律打开 Nanite 标志（烘焙时回退网格零误差，碰撞面不变）"""
    t=lambda m:sum(len(s[5]) for s in m.S); R=[k for k,m in M.items() if k[:2]=="W_" and m.col and not m.nan and k!="W_water" and t(m)>300 and t(m)>A0.get(k,0)]
    for k in R: M[k].nan=1
    return R
def stitch(M):
    """岩壁裂口的岩石补片左端停在坡面前约 0.8 m，留了一条黑缝：顺着补片方向延长 2.2 m 埋进坡体"""
    a,b=np.array([-873.18,-526.76]),np.array([-867.04,-525.12]); e=b+(b-a)/np.linalg.norm(b-a)*2.2; Q=np.array([[*b,71.],[*e,71.],[*e,78.68],[*b,78.68]])*100; m=M["W_seal_4_6"]; m.add("Ground",Q,[[0,1,2],[0,2,3]]); m.add("Ground",Q,[[2,1,0],[3,2,0]])
def under(M,a,V,Q,own,r,lim=80):
    """各条待撤裙边 6 m 内的护坡盖板，从车内视点看到底面的最大立体角（平方度）是否超过 lim"""
    X=np.vstack([s[1][s[5]] for k,m in M.items() if k.startswith("W_wall") for s in m.S if s[0]=="Ground"]).astype(float)/100; n=-np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0])/2; X,n=X[n[:,2]>.05],n[n[:,2]>.05]; c=X.mean(1); kc,kv=cKDTree(c),cKDTree(V); u=np.zeros(len(Q),bool)
    for x in np.unique(own[r]):
        w=own==x; t=np.unique(np.concatenate(kc.query_ball_point(Q[w].reshape(-1,3),6)).astype(int))
        if not len(t) or any((np.hypot(*(Q[w].mean(1)[:,:2]-[x0,y0]).T)<r0).any() for x0,y0,r0 in OPEN): continue
        v=np.unique(np.concatenate(kv.query_ball_point(c[t],35)).astype(int))
        if not len(v): continue
        d=c[t][None]-V[v][:,None]; L=np.linalg.norm(d,axis=2); d/=L[:,:,None]; o=np.maximum((d*n[t][None]).sum(2),0)/np.maximum(L,2)**2*3283; i,j=np.nonzero(o>0)
        if not len(i): continue
        h=a.cast(2,np.c_[V[v[i]],d[i,j]]); g=(h["tb"]<h["tf"])&(abs(h["tb"]-L[i,j])<.3); z=np.bincount(i[g],o[i,j][g],len(v)); u[w]=z.max()>lim
    return u
def hidden(A,B,sa,nd=300,step=3,log=print):
    """新增封口面从可驾驶视点看，挡住了哪些原来看得见的东西（挡的是行人、街具、店面、植物、楼的算）"""
    a,b=sa.Scene(A),sa.Scene(B); P=sa.views(b.M,seed=5)[::step]; up=b.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); V=P[np.minimum(up["tf"],up["tb"])>2]+[0,0,1.6]; Dr=sa.dirs(nd); R=np.c_[np.repeat(V,nd,0),np.tile(Dr,(len(V),1))]; db,nb,mb,_=seen(b,R); k=np.flatnonzero([str(x).startswith("W_seal_") for x in nb]); da,na,ma,th=seen(a,R[k]); m=~th&(da<1e8)&(da>db[k]+.6)&np.array([str(x)[:2] in("H_","F_","P_","B_","V_","T_","M_","S_","L_") for x in na]); k,na,da=k[m],na[m],da[m]; X=R[k,:3]+R[k,3:]*db[k][:,None]; Y=R[k,:3]+R[k,3:]*da[:,None]; log("视点",len(V),"射线",len(R),"看到封口面",int((nb!="").sum() and sum(str(x).startswith("W_seal_") for x in nb)),"其中挡住原可见物",len(k)); g={}
    for i in range(len(k)): g.setdefault((nb[k[i]],mb[k[i]],*np.round(X[i]/4).astype(int)),[]).append(i)
    out=[]
    for q,v in g.items():
        c={}
        for i in v: c[str(na[i])[:7]]=c.get(str(na[i])[:7],0)+1
        out.append((len(v),q[0],q[1],X[v].mean(0).round(1).tolist(),c,"例眼",R[k[v[0]],:3].round(1).tolist(),"原见",Y[v[0]].round(1).tolist()))
    return sorted(out,key=lambda x:-x[0])
if __name__=="__main__":
    import seal_audit as sa
    D=sys.argv[1].rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); [print(*r) for r in shapes(M,sa,cb.read_inst(D+"city_inst.bin"),D)]
    if len(sys.argv)>2: [print(*r) for r in hidden(sys.argv[2].rstrip("/")+"/",D,sa)[:60]]
