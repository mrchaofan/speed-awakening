"""浮雕：把细化法线图积分成高度，再真实位移到车身网格上。白模不带任何颜色贴图也能看出把手、油箱盖、棱线、轮眉、裙边。"""
import numpy as np, scipy.ndimage as nd
from scipy.fft import dctn,idctn
P=580.; VIEWS=((0,2760,0,1000),(0,2760,1000,2048),(2760,4096,0,1000),(2760,4096,1000,2048))
def poisson(gx,gy):
    """由梯度场恢复高度（DCT 解泊松方程，诺依曼边界）"""
    f=np.zeros_like(gx); f[:,1:]+=gx[:,1:]-gx[:,:-1]; f[:,0]+=gx[:,0]; f[1:]+=gy[1:]-gy[:-1]; f[0]+=gy[0]; h,w=f.shape; d=2*np.cos(np.pi*np.arange(w)/w)[None]+2*np.cos(np.pi*np.arange(h)/h)[:,None]-4; d[0,0]=1; q=dctn(f,norm="ortho")/d; q[0,0]=0; return idctn(q,norm="ortho")
def height(nm,mask,sig=30):
    """nm：0-255 切线法线图；mask：有效车身像素。返回 (细高度, 网格用高度)，单位米"""
    out=np.zeros(mask.shape,np.float32); geo=np.zeros(mask.shape,np.float32)
    for x0,x1,y0,y1 in VIEWS:
        S=(slice(y0,y1),slice(x0,x1)); n=nm[S].astype(float)/127.5-1; m=mask[S].astype(float); z=np.maximum(n[...,2],.25); gx,gy=-n[...,0]/z*m,n[...,1]/z*m; a_=np.hypot(gx,gy); a_=np.clip((nd.gaussian_filter(a_,1.2)-.018)/.05,0,1); gx,gy=gx*a_,gy*a_      # 微弱梯度是噪声，去掉才平整
        lo=lambda a:nd.gaussian_filter(a*m,sig)/np.maximum(nd.gaussian_filter(m,sig),.02); gx,gy=(gx-lo(gx))*m,(gy-lo(gy))*m
        h=poisson(gx,gy)/P; h=h-nd.gaussian_filter(h*m,sig)/np.maximum(nd.gaussian_filter(m,sig),.02); h=np.clip(h,-.006,.007)*m; out[S]=h
        c_=nd.grey_closing(h,(11,11)); g=nd.gaussian_filter(nd.grey_opening(c_,(5,5)),1.8); gr=nd.gaussian_filter(np.maximum(nd.grey_closing(h,(11,11))-h,0),.7); g=g-np.minimum(np.maximum(gr-.0002,0)*2.2,.0035); geo[S]=g      # 细凹槽加深到 2~3.5 mm，纯几何也看得清
        geo[S]=geo[S]*nd.gaussian_filter(nd.binary_erosion(m>0,iterations=4).astype(float),2.5)
    return out,geo
def split(V,N,F,flag,*attr):
    """标记面的三边对分，邻面按 1/2/3 条被分边套模板，不产生裂缝"""
    e=np.sort(np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1); code=e[:,0].astype(np.int64)*len(V)+e[:,1]; u,inv=np.unique(code,return_inverse=True); inv=inv.reshape(3,-1).T; s=np.zeros(len(u),bool); s[inv[flag]]=True; a,b=u//len(V),u%len(V); id_=np.full(len(u),-1); id_[s]=len(V)+np.arange(s.sum()); V2=np.vstack([V,(V[a[s]]+V[b[s]])/2]); n=N[a[s]]+N[b[s]]; N2=np.vstack([N,n/np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]]); E=id_[inv]; k=(E>=0).sum(1); T=[];I=[]; add=lambda i,*t:(T.append(np.stack(t,1)),I.append(i))
    i=np.where(k==0)[0]; add(i,*F[i].T); i=np.where(k==3)[0]; A,B,C=F[i].T; x,y,z=E[i].T; add(i,A,x,z); add(i,x,B,y); add(i,z,y,C); add(i,x,y,z)
    for r in range(3):
        q=[(r+j)%3 for j in range(3)]; Fr,Er=F[:,q],E[:,q]                    # 旋转到“第 0 条边被分”
        i=np.where((k==1)&(Er[:,0]>=0))[0]; A,B,C=Fr[i].T; x=Er[i,0]; add(i,A,x,C); add(i,x,B,C)
        i=np.where((k==2)&(Er[:,2]<0))[0]; A,B,C=Fr[i].T; x,y=Er[i,0],Er[i,1]; add(i,x,B,y); add(i,A,x,y); add(i,A,y,C)
    I=np.concatenate(I); return (V2,N2,np.vstack(T))+tuple(t[I] for t in attr)
def align(lab,edge,rng=(-150,60),blk=24):
    """侧视标签横向配准：每 blk 列求一个位移，动态规划保证平滑；edge 为照片/法线图的边强度"""
    b=np.zeros(lab.shape,bool); b[:,1:]|=lab[:,1:]!=lab[:,:-1]; b[1:]|=lab[1:]!=lab[:-1]; b=nd.gaussian_filter(b.astype(float),2.0); e=nd.gaussian_filter(edge,1.5); w=lab.shape[1]; sh=np.arange(rng[0],rng[1]+1,3); nb=w//blk; C=np.zeros((nb,len(sh)))
    for j,s in enumerate(sh): r=np.zeros(w); x=np.arange(w); xs=x+s; ok=(xs>=0)&(xs<w); r[ok]=(e[:,x[ok]]*b[:,xs[ok]]).sum(0); C[:,j]=r[:nb*blk].reshape(nb,blk).sum(1)
    C=nd.gaussian_filter1d(C,2.,axis=0); C/=C.max(1,keepdims=True)+C.mean(); D=C.copy(); B=np.zeros(C.shape,int); pen=(np.subtract.outer(sh,sh)/3.)**2*.02
    for i in range(1,nb): q=D[i-1][None]-pen; B[i]=q.argmax(1); D[i]+=q.max(1)
    p=[D[-1].argmax()]
    for i in range(nb-1,0,-1): p.append(B[i][p[-1]])
    s=nd.gaussian_filter1d(sh[p[::-1]].astype(float),1.5); return np.interp(np.arange(w),(np.arange(nb)+.5)*blk,s)

def fairedge(V,N,F,key,skip,tol=.0022,cap=.009):
    """分件边界：把逐顶点的折线串成曲线，在真实拐角处断开，每段拟合平滑 B 样条，再让顶点沿曲面切向落到曲线上"""
    from scipy.interpolate import splprep,splev
    e=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); k=np.tile(key,3); s_=np.sort(e,1); c=s_[:,0].astype(np.int64)*len(V)+s_[:,1]; o=np.argsort(c,kind="stable"); c,k,s_=c[o],k[o],s_[o]; d=(c[1:]==c[:-1])&(k[1:]!=k[:-1]); b=s_[1:][d]; bk=~(np.isin(k[1:][d],skip)|np.isin(k[:-1][d],skip)); fix=set(b[~bk].ravel().tolist()); b=b[bk]
    nb={}; [ (nb.setdefault(i,[]).append(j),nb.setdefault(j,[]).append(i)) for i,j in b.tolist()]; node={v for v,q in nb.items() if len(q)!=2 or v in fix}; seen=set(); CH=[]
    def walk(a,j):
        L=[a,j]; seen.add((a,j)); seen.add((j,a))
        while j not in node:
            q=nb[j]; t=q[0] if q[1]==L[-2] else q[1]
            if (j,t) in seen: break
            seen.add((j,t)); seen.add((t,j)); L.append(t); j=t
        return L
    for a in sorted(node):
        for j in nb[a]:
            if (a,j) not in seen: CH.append(walk(a,j))
    for a in nb:
        if a not in node and (a,nb[a][0]) not in seen: CH.append(walk(a,nb[a][0]))
    D=np.zeros_like(V); m_=0
    for L in CH:
        L=np.array(L); p=V[L]; g=np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-6]; L,p=L[g],p[g]
        if len(L)<6: continue
        u=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; at=lambda t:np.stack([np.interp(t,u,p[:,q]) for q in range(3)],1); w=.028; A,B=p-at(np.maximum(u-w,0)),at(np.minimum(u+w,u[-1]))-p; cs=(A*B).sum(1)/np.maximum(np.linalg.norm(A,axis=1)*np.linalg.norm(B,axis=1),1e-9); cs[(u<w*.7)|(u>u[-1]-w*.7)]=1
        cut=[0]; [cut.append(i) for i in range(1,len(L)-1) if cs[i]<.72 and cs[i]==cs[np.abs(u-u[i])<w].min()]; cut.append(len(L)-1)
        for i,j in zip(cut,cut[1:]):
            if j-i<6: continue
            q=p[i:j+1]; t=u[i:j+1]-u[i]; wt=np.ones(len(q)); wt[[0,-1]]=40
            try: tck=splprep(q.T,u=t,w=wt/tol,s=len(q)*1.,k=3)[0]
            except Exception: continue
            r=np.stack(splev(t,tck),1)-q; n=N[L[i:j+1]]; r-=n*(r*n).sum(1)[:,None]; l=np.linalg.norm(r,axis=1); r*=(np.minimum(l,cap)/np.maximum(l,1e-9))[:,None]; D[L[i+1:j]]=r[1:-1]; m_+=j-i
    print("边界曲线",len(CH),"段，顶点",m_,"最大修正 mm",round(float(np.linalg.norm(D,axis=1).max()*1000),1)); return V+D
def relax(V,N,F,key,fn,it=30,ring=.035):
    """边界曲线附近的内部顶点跟着松弛（切向拉普拉斯），再回投到曲面函数上：消除被边界顶点越过而折叠的三角"""
    from scipy.sparse import coo_matrix; from scipy.spatial import cKDTree; from shell import grad
    e=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); k=np.tile(key,3); s_=np.sort(e,1); c=s_[:,0].astype(np.int64)*len(V)+s_[:,1]; o=np.argsort(c,kind="stable"); c,k,s_=c[o],k[o],s_[o]; u,i0,ct=np.unique(c,return_index=True,return_counts=True); sm=np.ones(len(u),bool); two=ct==2; sm[two]=k[i0[two]]!=k[i0[two]+1]; se=s_[i0]; fix=np.zeros(len(V),bool); fix[se[sm].ravel()]=True
    b=np.where(fix)[0]; mv=np.where(~fix)[0]; mv=mv[cKDTree(V[b]).query(V[mv],distance_upper_bound=ring)[0]<ring]; E=np.r_[se,se[:,::-1]]; W=coo_matrix((np.ones(len(E)),(E[:,0],E[:,1])),(len(V),)*2).tocsr()[mv]; dg=np.maximum(np.asarray(W.sum(1)).ravel(),1)[:,None]; V=V.copy()
    for t in range(it):
        d=(W@V)/dg-V[mv]; n=N[mv]; V[mv]+=.6*(d-n*(d*n).sum(1)[:,None])
        if t%6==5: f,g=grad(fn,V[mv]); g2=(g**2).sum(1); V[mv]-=np.clip(f/np.maximum(g2,.15),-.004,.004)[:,None]*g; g/=np.sqrt(np.maximum(g2,1e-9))[:,None]; N[mv]=np.where((g*N[mv]).sum(1)[:,None]>.5,g,N[mv])
    return V
def settle(V0,D,N,F,key,fn,rounds=5):
    """边界修正量＋邻域松弛；仍折叠的尖角处把修正量逐步退回"""
    from scipy.spatial import cKDTree; D=D.copy(); mv=np.where(np.linalg.norm(D,axis=1)>1e-6)[0]; T=cKDTree(V0[mv])
    for r in range(rounds):
        V=relax(V0+D,N,F,key,fn); P=V[F]; n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-15)[:,None]; b=(n*N[F].mean(1)).sum(1)<.3; c=int(b.sum())
        if c<20 or r==rounds-1: break
        q=np.unique(F[b]); h=T.query_ball_point(V0[q],.018); h=np.unique(np.concatenate([np.asarray(x,int) for x in h])) if len(h) else []; D[mv[h]]*=.35
    print("折叠面",c,"轮",r+1); return V
def unfold(V,N,F,key):
    """基础网格里残留的折叠面：只在其一圈邻域内并边修掉"""
    import decim; I=np.arange(len(F)); L=[]
    for r in range(8):
        P=V[F]; n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-15)[:,None]; b=(n*N[F].mean(1)).sum(1)<.66; L.append(int(b.sum()))
        if L[-1]==0: break
        t=np.full(len(V),1e-7); q=np.zeros(len(V),bool); q[F[b]]=True
        if r%2: q[F[q[F].any(1)]]=True
        t[q]=.004*(1+min(r,3)); F,i=decim.run(V,N,F,key[I],t,.001,ang=60.); I=I[i]
    print("折叠修复",L); return V,N,F,I
def onto(V,N,fn,i0):
    """第 i0 个以后的顶点回投到曲面函数上，法线取函数梯度"""
    from shell import grad
    if i0>=len(V): return V,N
    V,N=V.copy(),N.copy(); q=V[i0:]
    for _ in range(2): f,g=grad(fn,q); g2=(g**2).sum(1); q=q-np.clip(f/np.maximum(g2,.15),-.006,.006)[:,None]*g
    g=grad(fn,q)[1]; g/=np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]; ok=(g*N[i0:]).sum(1)>.5; V[i0:]=q; N[i0:]=np.where(ok[:,None],g,N[i0:]); return V,N
def islands(V,F,lab,ok,amin,it=3):
    """面积小于 amin 的孤立碎块并入接触边最长的邻居零件"""
    from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    lab=lab.copy(); n=len(F); e=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); fi=np.tile(np.arange(n),3); q=np.sort(e,1); c=q[:,0].astype(np.int64)*len(V)+q[:,1]; o=np.argsort(c,kind="stable"); d=np.where(c[o][1:]==c[o][:-1])[0]; a,b=fi[o][d],fi[o][d+1]; ln=np.linalg.norm(V[q[o][d,0]]-V[q[o][d,1]],axis=1); ar=np.linalg.norm(np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]),axis=1)/2; t=0
    for _ in range(it):
        same=lab[a]==lab[b]; l=connected_components(coo_matrix((np.ones(same.sum()),(a[same],b[same])),(n,n)),False)[1]; A=np.bincount(l,ar); sm=(A<amin)[l]&np.isin(lab,ok); 
        if not sm.any(): break
        x=np.r_[a[~same],b[~same]]; y=np.r_[b[~same],a[~same]]; w=np.r_[ln[~same],ln[~same]]; m=sm[x]&np.isin(lab[y],ok)&~sm[y]; S=coo_matrix((w[m],(l[x[m]],lab[y[m]])),(l.max()+1,64)).tocsr(); has=np.asarray(S.sum(1)).ravel()>0; best=np.asarray(S.argmax(1)).ravel(); f=sm&has[l]; lab[f]=best[l[f]]; t+=f.sum()
    print("并回碎块面",t); return lab
