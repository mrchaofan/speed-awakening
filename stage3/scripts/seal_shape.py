"""桥台外形、站前标线收拢、地形条纹修正与落地核对。由 seal_city.py、road_walls.py 调用。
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
