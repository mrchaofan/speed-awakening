"""护栏与路面的贴合（只读，不用跑车）：guard_check.py 数据目录。沿护栏骨架每 0.5 m 一点，量离路面外沿的水平距离、墙脚与路面的高差、自身折角"""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, shapely, citybin as cb, seal_road as sr
from scipy.spatial import cKDTree; from scipy.sparse.csgraph import connected_components
D=sys.argv[1].rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); T=np.concatenate([m.tri() for k,m in M.items() if k.startswith("C_drive")]).astype(float)/100
_,iv=np.unique(np.round(T*1000).astype(np.int64).reshape(-1,3),axis=0,return_inverse=True); F=iv.reshape(-1,3); E=np.sort(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1); key=E[:,0]*(E.max()+1)+E[:,1]; _,i,c=np.unique(key,return_index=True,return_counts=True); i=i[c==1]; f,s=i%len(F),i//len(F); A,B=T[f,s],T[f,(s+1)%3]; tr=shapely.STRtree(shapely.linestrings(np.stack([A,B],1)[:,:,:2])); zm=(A+B)[:,2]/2
P=[];N=[];K=[];name=[];ns=0
for nm,L in cb.read_guards(D+"guards.bin"):
    for q in L:
        ns+=1; p=q[:,[0,1,4]].astype(float)/100; d=q[:,2:4].astype(float); d=d/np.maximum(np.linalg.norm(d,axis=1),1e-9)[:,None]; s=np.r_[0,np.cumsum(np.hypot(*np.diff(p[:,:2],axis=0).T))]
        if s[-1]<.3: continue
        u=np.arange(0,s[-1],.5); P.append(np.c_[[np.interp(u,s,p[:,k]) for k in range(3)]].T); N.append(np.c_[[np.interp(u,s,d[:,k]) for k in range(2)]].T); name+=[nm]*len(u)
        t=np.diff(p,axis=0); h=np.hypot(t[:,0],t[:,1]); ok=(h[1:]>.05)&(h[:-1]>.05); a=np.degrees(np.arctan2(t[:,1],t[:,0])); K.append(np.c_[abs((np.diff(a)+180)%360-180),abs(np.diff(t[:,2]/np.maximum(h,.05)))*100,p[1:-1]][ok]) if len(p)>2 else 0
P,N,K=np.vstack(P),np.vstack(N),np.vstack(K); name=np.array(name); print("护栏段",ns,"取点",len(P),"约 %.1f km"%(len(P)*.5/1000))
a,b=tr.query(shapely.points(P[:,:2]),predicate="dwithin",distance=3.); k=abs(zm[b]-P[a,2])<1.5; a,b=a[k],b[k]; dist=shapely.distance(shapely.points(P[a,:2]),tr.geometries[b]); e=np.full(len(P),np.inf); np.minimum.at(e,a,dist)
print("离路面外沿：3 cm 内 %.1f%%  10 cm 内 %.1f%%  50 cm 内 %.1f%%  3 m 内没有路沿 %.1f%%"%(*[(e<w).mean()*100 for w in(.03,.1,.5)],np.isinf(e).mean()*100))
def z(off): I,Z=sr.heights(T,P[:,:2]-N*off); d=Z-P[I,2]; k=abs(d)<1.2; o=np.full(len(P),np.nan); j=np.argsort(-abs(d[k])); o[I[k][j]]=d[k][j]; return o
g=z(.06); ok=np.isfinite(g); x=g[ok]*100; print("墙前 6 cm 有路面 %.1f%%；路面相对护栏基准线(cm) 中位 %.1f，5%%~95%% %.1f~%.1f，最低 %.1f 最高 %.1f；相差超过 3 cm %.2f%%"%(ok.mean()*100,np.median(x),*np.percentile(x,[5,95]),x.min(),x.max(),(abs(x)>3).mean()*100))
def show(t,m,v):
    q=P[m]
    if not len(q): print(t,0); return
    tr=cKDTree(q); c,l=connected_components(tr.sparse_distance_matrix(tr,2.)); v=v[m]; o=sorted(range(c),key=lambda i:-abs(v[l==i]).max())[:8]; print(t,"约 %.0f m"%(m.sum()*.5),"处",c,[(q[l==i].mean(0).round(1).tolist(),round(float(v[l==i][abs(v[l==i]).argmax()]),1),str(name[m][l==i][0])) for i in o])
G=np.nan_to_num(g)*100; show("墙脚露空（路面低于基准线 10 cm 以上，内侧墙脚只埋 10 cm）",ok&(G<-10),G); show("路面淹上墙脚 5 cm 以上",ok&(G>5),G)
w=z(.8); inn=np.isfinite(z(-.8))&np.isfinite(w); show("护栏立在路面中间（两侧 0.8 m 都有路面）",inn,np.ones(len(P)))
print("护栏自身：平面折角 >5° %d >15° %d；坡度突变 >3%% %d >10%% %d"%((K[:,0]>5).sum(),(K[:,0]>15).sum(),(K[:,1]>3).sum(),(K[:,1]>10).sum())); [print("  ",n,[(K[i,2:].round(1).tolist(),round(float(K[i,c]),1)) for i in np.argsort(-K[:,c])[:6]]) for n,c in(("折角最大",0),("坡度突变最大 %",1))]
