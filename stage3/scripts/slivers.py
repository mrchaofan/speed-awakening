"""碰撞面压平细长三角：slivers.fix(顶点 厘米, 三角) → 新顶点, 新三角, (原有, 剔除, 剩余, 动过的顶点)。
又长又细、几乎没有面积的三角形，中间那个顶点只要比长边高低几毫米，法线就成了“竖直”，物理引擎会把它当成一堵墙（撞点甚至高出路面几十厘米）。
不能直接丢，会漏针眼大的洞；翻边也会在接缝处漏。做法：只改高度，把中间顶点落到长边上（累计不超过 1 cm）；平面位置不动。
平面宽度不到 0.5 mm 的，换成缝下 3 mm、宽 2 cm 的平整窄带：车轮用一条线探地，再细的缝也不能留。"""
import numpy as np
def shape(X):
    X=np.asarray(X,float); c=np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); a=np.linalg.norm(c,axis=1); L=np.stack([np.linalg.norm(X[:,(i+1)%3]-X[:,i],axis=1) for i in range(3)],1); return c[:,2]/np.maximum(a,1e-12),a/np.maximum(L.max(1),1e-12),L
def thin(X):
    """平面宽度不到 0.5 mm 的：离原点一公里处单精度坐标的末位就有 0.08 mm，这种三角的朝向只是误差，不管算出来多平都不可信"""
    X=np.asarray(X,float); _,h,L=shape(X); return (h<1.)&(width(X,L)<.05)
def width(X,L): return abs((X[:,1]-X[:,0])[:,0]*(X[:,2]-X[:,0])[:,1]-(X[:,1]-X[:,0])[:,1]*(X[:,2]-X[:,0])[:,0])/np.maximum(L.max(1),1e-9)
def bad(X): n,h,L=shape(X); return (h<1.)&((abs(n)<.9)|(width(np.asarray(X,float),L)<.05))   # 曾用 .5：压到刚过线就停，车底照样撞上
def under(V,X,F):
    """沿每个被剔除三角的长边垫一条窄带，正面朝上"""
    if not len(X): return V,F
    L=shape(X)[2]; e=L.argmax(1); j=np.arange(len(X)); p,q=X[j,e].copy(),X[j,(e+1)%3].copy(); d=(q-p)[:,:2]; d/=np.maximum(np.hypot(*d.T),1e-9)[:,None]; n=np.c_[-d[:,1],d[:,0]]; p[:,2]-=.3; q[:,2]-=.3; p[:,:2]-=d*.5; q[:,:2]+=d*.5
    c=lambda a,s:np.c_[a[:,:2]+n*s,a[:,2]]; W=np.stack([c(p,-1),c(p,1),c(q,1),c(q,-1)],1).reshape(-1,3); i=len(V)+np.arange(len(X))[:,None]*4; return np.vstack([V,W]),np.vstack([F,np.hstack([i,i+1,i+2]),np.hstack([i,i+2,i+3])]).astype(F.dtype)
def fix(V,F,rounds=60,cap=1.,neigh=None):
    """neigh：不处理、原样保留在返回值之外的其余三角（只给碎三角调用时用，见 split_col.py）；顶点一起动，仍连着"""
    V=np.asarray(V,float).copy(); z0=V[:,2].copy(); F=np.asarray(F); s0=int(bad(V[F]).sum())
    for _ in range(rounds):
        b=np.flatnonzero(bad(V[F]))
        if not len(b): break
        X=V[F[b]]; L=shape(X)[2]; e=L.argmax(1); j=np.arange(len(b)); p,q,r=F[b][j,e],F[b][j,(e+1)%3],F[b][j,(e+2)%3]; d=V[q]-V[p]; hh=(d[:,:2]**2).sum(1); t=np.clip(((V[r]-V[p])[:,:2]*d[:,:2]).sum(1)/np.maximum(hh,1e-9),0,1); dz=V[p,2]+t*d[:,2]-V[r,2]; ok=(hh>1)&(abs(dz)<2*cap)
        s=np.zeros(len(V)); c=np.zeros(len(V))
        for v,w in((r,.7),(p,-.15),(q,-.15)): np.add.at(s,v[ok],w*dz[ok]); np.add.at(c,v[ok],1)
        V[:,2]=np.clip(V[:,2]+s/np.maximum(c,1),z0-cap,z0+cap)
    V=V.astype("<f4").astype(float); X=V[F]; k=~(thin(X)|bad(X))                                       # 压不平的也换：高不到 1 cm，2 cm 宽的窄带盖得住
    s1=int((~k).sum()); V,F=under(V,X[~k],F[k])
    return V,F,(s0,s1,int(bad(V[F]).sum()),int((abs(V[:len(z0),2]-z0)>.02).sum()))
