"""曲面与冗余面工具：沿样条按弦高误差采样、平滑分组法线、无损合并顶点、去重复与零面积三角形、误差驱动地形网格。
只减少表达同一形状所需的面，不改构件外形。"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import Delaunay,cKDTree
from scipy.interpolate import LinearNDInterpolator

def adaptive(fn,a,b,tol,sub=4,longest=10,keep=()):
    """fn(参数)→(n,k) 坐标。在 [a,b] 上取最少参数，使折线到稠密曲线的弦高不超过 tol（米），单段不超过 longest 个原站距"""
    q=np.linspace(a,b,max(int(round((b-a)*sub)),1)+1); P=fn(q); on=np.zeros(len(q),bool); on[[0,-1]]=True
    for k in keep: on[np.argmin(abs(q-k))]=True
    st=[(i,j) for i,j in zip(np.nonzero(on)[0],np.nonzero(on)[0][1:])]
    while st:
        i,j=st.pop()
        if j-i<2: continue
        t=((q[i+1:j]-q[i])/(q[j]-q[i]))[:,None]; d=P[j]-P[i]; e=P[i+1:j]-P[i]; dd=d@d
        s=(e@d/dd)[:,None] if dd>1e-12 else t; r=np.linalg.norm(e-s*d,axis=1); m=int(r.argmax())+i+1
        if r.max()<=tol and q[j]-q[i]<=longest: continue
        if r.max()<=tol: m=(i+j)//2
        on[m]=True; st+=[(i,m),(m,j)]
    return q[on]

def spline(A,closed=False):
    """以站点序号为参数的三次样条；闭合线用周期边界"""
    A=np.asarray(A,float); A=A[:,None] if A.ndim==1 else A; n=len(A)
    if closed: s=CubicSpline(np.arange(n+1),np.vstack([A,A[:1]]),bc_type="periodic"); return lambda q:s(np.mod(q,n))
    s=CubicSpline(np.arange(n),A,bc_type="natural"); return lambda q:s(q)

def polyline(A,closed=False):
    A=np.asarray(A,float); A=A[:,None] if A.ndim==1 else A; n=len(A); B=np.vstack([A,A[:1]]) if closed else A
    def f(q):
        q=np.mod(q,n) if closed else np.asarray(q,float); i=np.clip(np.floor(q).astype(int),0,len(B)-2); t=(q-i)[:,None]; return B[i]*(1-t)+B[i+1]*t
    return f

def clean(L):
    """[(V,N,UV,C,F)…] → 去零面积、完全重复三角形，合并逐位相同的顶点。返回一组 (V,N,UV,C,F)"""
    o=np.cumsum([0]+[len(x[0]) for x in L[:-1]]); V,N,U,C=[np.vstack([x[i] for x in L]) for i in range(4)]; F=np.vstack([x[4]+k for x,k in zip(L,o)])
    K=np.ascontiguousarray(np.c_[np.round(V*1e4),np.round(N*2e3),np.round(U*1e5),np.round(np.clip(C,0,1)*255)].astype(np.int64)); w=K.view([("",K.dtype)]*K.shape[1]).ravel()
    h=np.zeros(len(K),np.uint64)
    for j in range(K.shape[1]): h=(h^K[:,j].astype(np.uint64))*np.uint64(0x9E3779B97F4A7C15); h^=h>>np.uint64(29)
    _,ix,iv=np.unique(h,return_index=True,return_inverse=True); iv=iv.ravel()
    if not (w[ix][iv]==w).all(): _,ix,iv=np.unique(w,return_index=True,return_inverse=True); iv=iv.ravel()
    r=np.argsort(ix); rk=np.empty_like(r); rk[r]=np.arange(len(r)); ix=ix[r]; F=rk[iv][F]; V,N,U,C=V[ix],N[ix],U[ix],C[ix]
    t=V[F]; F=F[np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1)>2e-8]
    m=F.argmin(1); q=np.stack([F[np.arange(len(F)),(m+i)%3] for i in range(3)],1)                    # 保留绕序：正反面不算重复
    if len(q): _,j=np.unique(q,axis=0,return_index=True); F=F[np.sort(j)]
    us=np.zeros(len(V),bool); us[F]=True; m=np.cumsum(us)-1; return V[us],N[us],U[us],C[us],m[F]

def smooth(L,deg=32.):
    """同一位置、夹角小于 deg 的面共用法线：沿弯道的分段平面按连续曲面着色，硬棱保留"""
    o=np.cumsum([0]+[len(x[0]) for x in L[:-1]]); V,N,U,C=[np.vstack([x[i] for x in L]) for i in range(4)]; F=np.vstack([x[4]+k for x,k in zip(L,o)])
    t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); ar=np.linalg.norm(fn,axis=1); c=F.ravel(); n0=np.repeat(fn/np.maximum(ar,1e-12)[:,None],3,0); a=np.repeat(ar,3)
    k=np.unique(np.round(V[c],3),axis=0,return_inverse=True)[1].ravel(); r=np.argsort(k,kind="stable"); st=np.r_[0,np.nonzero(np.diff(k[r]))[0]+1,len(r)]; out=n0.copy(); cs=np.cos(np.radians(deg)); sz=np.diff(st)
    for m in np.unique(sz):
        if m<2 or m>64: continue
        I=r[st[:-1][sz==m][:,None]+np.arange(m)]; q=n0[I]; w=(np.einsum("ijk,ilk->ijl",q,q)>cs)*a[I][:,None,:]; s=np.einsum("ijl,ilk->ijk",w,q); out[I]=s/np.maximum(np.linalg.norm(s,axis=2),1e-12)[...,None]
    return [(V[c],out,U[c],C[c],np.arange(len(c)).reshape(-1,3))]

def terrain(gx,gy,H,tol,rounds=26,keep=None):
    """规则高程 → 误差驱动三角网。tol(每点) 为该处允许的竖向误差。顶点取自高程面，法线取连续梯度"""
    ny,nx=H.shape; X,Y=np.meshgrid(gx,gy); Q=np.c_[X.ravel(),Y.ravel()]; h=H.ravel(); T=tol.ravel(); on=np.zeros(len(Q),bool); g=on.reshape(ny,nx); g[::12,::12]=True; g[0,::6]=g[-1,::6]=True; g[::6,0]=g[::6,-1]=True; g[[0,0,-1,-1],[0,-1,0,-1]]=True
    if keep is not None: on|=keep.ravel()                                     # 近景格点全部保留
    jit=np.random.default_rng(3).uniform(-1e-4,1e-4,Q.shape)
    for r in range(rounds):
        ix=np.nonzero(on)[0]; D=Delaunay(Q[ix]+jit[ix]); s=D.find_simplex(Q,tol=1e-3); s=np.maximum(s,0); A=D.transform[s]; b=np.einsum("ijk,ik->ij",A[:,:2],Q-A[:,2]); b=np.c_[b,1-b.sum(1)]; e=abs((h[ix][D.simplices[s]]*b).sum(1)-h)/T; e[on]=0
        bad=np.nonzero(e>1)[0]
        if not len(bad): break
        # 每个三角形插入误差最大的一点；大三角形再按 4×4 分区各取一点
        cell=s[bad].astype(np.int64)*4096+(bad//nx//6%64)*64+(bad%nx//6%64); r_=np.lexsort((-e[bad],cell)); c=cell[r_]; first=np.r_[True,c[1:]!=c[:-1]]; on[bad[r_[first]]]=True
    ix=np.nonzero(on)[0]; F=D.simplices if len(D.points)==len(ix) else Delaunay(Q[ix]+jit[ix]).simplices; V=np.c_[Q[ix],h[ix]]; t=V[F]; z=(t[:,1,0]-t[:,0,0])*(t[:,2,1]-t[:,0,1])-(t[:,1,1]-t[:,0,1])*(t[:,2,0]-t[:,0,0]); F=np.where((z>0)[:,None],F,F[:,::-1])[abs(z)>1e-3]
    dy,dx=np.gradient(H,gy,gx); N=np.c_[-dx.ravel()[ix],-dy.ravel()[ix],np.ones(len(ix))]; return V,N/np.linalg.norm(N,axis=1)[:,None],F,float(e.max())
