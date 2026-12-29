# 试算：路带沿中线规则网格（曲线坐标），路口规则方格并向外多铺一格；高度取现有修顺后的路面。只写 /tmp
import sys,time; sys.path[:0]=['stage3/scripts']; import numpy as np, citybin as cb, seal_road as sr
from scipy.interpolate import PchipInterpolator; from scipy.spatial import cKDTree
import shapely; from shapely.ops import unary_union
t0=time.time(); B='stage3/基准城市/raw/city_mesh.bin'; M=cb.read_mesh(B); N=cb.read_mesh('SpeedAwakening/Content/Data/city_mesh.bin')
T=np.concatenate([m.tri() for k,m in N.items() if k.startswith('C_drive')]).astype(float)/100; Pts=[];Tri=[];Z0=[];kind=[]; o=0
for k,m in M.items():
    if not k.startswith('W_road'): continue
    for q in m.S:
        V=q[1].astype(float)/100; n=len(V)//2
        if len(V)%2 or len(q[5])<2*(n-1): print('不是条带',k,len(V)); continue
        l,r=V[:n],V[n:]; c=(l+r)/2; s=np.r_[0,np.cumsum(np.maximum(np.linalg.norm(np.diff(c,axis=0),axis=1),1e-6))]; closed=np.linalg.norm(c[0]-c[-1])<.05 or len(q[5])==2*n
        if closed and np.linalg.norm(c[0]-c[-1])>.05: l,r=np.vstack([l,l[:1]]),np.vstack([r,r[:1]]); c=(l+r)/2; s=np.r_[0,np.cumsum(np.maximum(np.linalg.norm(np.diff(c,axis=0),axis=1),1e-6))]
        u=np.linspace(0,s[-1],max(2,int(np.ceil(s[-1]/1.))+1)); L,Rr=PchipInterpolator(s,l)(u),PchipInterpolator(s,r)(u); w=np.linalg.norm(l-r,axis=1).max(); nt=max(2,int(np.ceil(w/1.5))+1); a=np.linspace(0,1,nt)[None,:,None]; G=L[:,None]*(1-a)+Rr[:,None]*a; i=np.arange(len(u)*nt).reshape(len(u),nt)+o; A,b,C,d=i[:-1,:-1].ravel(),i[1:,:-1].ravel(),i[1:,1:].ravel(),i[:-1,1:].ravel()
        Tri.append(np.r_[np.c_[A,b,C],np.c_[A,C,d]]); Pts.append(G.reshape(-1,3)); o+=nt*len(u)
nr=o; J=M['W_junction']; g=.5
X=J.tri().astype(float)/100; from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
key=np.unique(np.round(X.reshape(-1,3),2),axis=0,return_inverse=True)[1].reshape(-1,3); n=key.max()+1; cc=connected_components(coo_matrix((np.ones(2*len(key)),(np.r_[key[:,0],key[:,1]],np.r_[key[:,1],key[:,2]])),(n,n)))[1][key[:,0]]
for j in np.unique(cc):
    Y=X[cc==j]; pg=unary_union(shapely.polygons(Y[:,:,:2]).tolist()).buffer(0); x0,y0,x1,y1=pg.bounds; ax=np.arange(np.floor(x0/g),np.ceil(x1/g)); ay=np.arange(np.floor(y0/g),np.ceil(y1/g)); cx,cy=[q.ravel() for q in np.meshgrid(ax,ay,indexing='ij')]; ok=shapely.intersects(pg,shapely.box(cx*g,cy*g,cx*g+g,cy*g+g)); cx,cy=cx[ok],cy[ok]
    q=np.stack([np.c_[cx,cy],np.c_[cx+1,cy],np.c_[cx+1,cy+1],np.c_[cx,cy+1]],1); u,iv=np.unique(q.reshape(-1,2),axis=0,return_inverse=True); iv=iv.reshape(-1,4)+o; p=u*g; z=Y.reshape(-1,3); z=z[cKDTree(z[:,:2]).query(p)[1],2]; Pts.append(np.c_[p,z]); Tri.append(np.r_[iv[:,[0,1,2]],iv[:,[0,2,3]]]); o+=len(p)
P=np.vstack(Pts); F=np.vstack(Tri); I,Z=sr.heights(T,P[:,:2]); ok=abs(Z-P[I,2])<1.25; I,Z=I[ok],Z[ok]; top=np.full(len(P),-1e9); np.maximum.at(top,I,Z); h=top>-1e8; print('节点',len(P),'路带',nr,'没落在现有路面上',int((~h).sum()),'(路口外扩',int((~h[nr:]).sum()),')')
# 边缘节点取最近的有值节点的高度
bad=np.flatnonzero(~h); gd=np.flatnonzero(h); kt=cKDTree(P[gd]*[1,1,3]); dd,ii=kt.query(P[bad]*[1,1,3],k=3); w=1/(dd+.05)**2; top[bad]=(top[gd[ii]]*w).sum(1)/w.sum(1); P[:,2]=top; X=P[F]*100
nz=np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); L=np.linalg.norm(X-np.roll(X,1,1),axis=2).max(1); hh=np.linalg.norm(nz,axis=1)/np.maximum(L,1e-9); print('三角',len(F),'高<1cm',int((hh<1).sum()),'最小高 %.1f cm'%hh.min(),'法线翻折',int((np.sign(nz[:nr and len(Tri[0]),2])!=np.sign(np.median(nz[:,2]))).sum())); X.tofile('/tmp/sa/rs2/surf.bin'); print('%.0f s'%(time.time()-t0))
