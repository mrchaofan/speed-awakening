"""自适应离散接口：decim.run(V,N,F,组,容差m,...) → (新 F, 保留的面序号)。顶点数组不变（只挑原采样点）。"""
import numpy as np, ctypes, os, subprocess
D_=os.path.dirname(os.path.abspath(__file__)); SO="/tmp/sa_decim.dylib"; SRC=D_+"/decim.cpp"
def lib():
    if not os.path.exists(SO) or os.path.getmtime(SO)<os.path.getmtime(SRC): t=SO+str(os.getpid()); subprocess.run(["clang++","-O3","-std=c++17","-shared","-fPIC",SRC,"-o",t],check=True); os.replace(t,SO)
    l=ctypes.CDLL(SO); l.decimate.restype=ctypes.c_long; return l
def run(V,N,F,G=None,tol=.0003,lam=.012,ang=22.,maxlen=.35,lock=None,target=0):
    """tol 可为标量或逐顶点；lam：1 弧度法线误差折合的米数"""
    V=np.ascontiguousarray(V,np.float64); N=np.ascontiguousarray(N,np.float64); F=np.array(F,np.int32,order="C"); nv,nf=len(V),len(F); G=np.zeros(nf,np.int32) if G is None else np.ascontiguousarray(G,np.int32); lock=np.zeros(nv,np.uint8) if lock is None else np.ascontiguousarray(lock,np.uint8); T=np.ascontiguousarray(np.broadcast_to(tol,(nv,)),np.float32); al=np.zeros(nf,np.uint8); p=lambda a:a.ctypes.data_as(ctypes.c_void_p); d=ctypes.c_double; L=ctypes.c_long
    lib().decimate(L(nv),p(V),p(N),L(nf),p(F),p(G),p(lock),p(T),d(lam),d(np.cos(np.radians(ang))),d(maxlen),L(target),p(al)); i=np.where(al>0)[0]; return F[i],i
def piece(x,tol,lam=.03,ang=40.,lock=None):
    """降面只选原有点。材质交界线要让两侧保留完全相同的采样，避免随距离开裂。"""
    m,V,N,U,F,c=x
    if len(F)<80:return x
    V,N,U,F,c=map(np.asarray,(V,N,U,F,c))
    key=np.round(np.c_[V*1.e4,N*20,U*400,c*100]).astype(np.int64)
    if lock is not None and np.any(lock):
        # 锁边顶点不能在焊接阶段被收缩进 0.1 mm 的同一格。
        key=np.c_[key,lock,np.where(lock[:,None],np.round(V*1.e7),0).astype(np.int64)]
    _,a,b=np.unique(key,axis=0,return_index=True,return_inverse=True)
    V,N,U,c=V[a],N[a],U[a],c[a]
    if lock is not None:lock=lock[a]
    if np.ndim(tol):tol=np.asarray(tol)[a]
    F=b.ravel()[F]
    F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,2]!=F[:,0])]
    if not len(F):return x
    g=np.unique(np.round(c[F].mean(1)*40),axis=0,return_inverse=True)[1].ravel()
    F,_=run(V,N,F,g,tol,lam,ang=ang,lock=lock)
    u,b=np.unique(F,return_inverse=True)
    return m,V[u],N[u],U[u],b.reshape(-1,3),c[u]
