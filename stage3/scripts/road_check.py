"""换路面后的静态核对，不用跑车。用法 road_check.py 新数据目录 旧数据目录
  1 画面路面与碰撞路面是否同一张面   2 有没有别的东西从路面里冒出来（与旧数据比）   3 路边与人行道、桥侧之间有没有露缝（与旧数据比）   4 五条赛道与支路行车线全程有路面"""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, citybin as cb, seal_road as sr, smooth_all as sa
from scipy.spatial import cKDTree; from scipy.sparse.csgraph import connected_components
Dn,Do=[x.rstrip("/")+"/" for x in sys.argv[1:3]]; up=lambda T:(lambda n:T[n[:,2]>.5*np.linalg.norm(n,axis=1)+1e-9])(-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]))
def load(D):
    M=cb.read_mesh(D+"city_mesh.bin"); g=lambda f:np.concatenate([np.zeros((0,3,3))]+[m.tri() for k,m in M.items() if f(k,m)]).astype(float)/100
    return M,g(lambda k,m:k.startswith(("W_road","W_junction"))),g(lambda k,m:k.startswith("C_drive")),up(g(lambda k,m:k[:2]=="W_" and not k.startswith(("W_road","W_junction","W_water","W_mural"))))
N=load(Dn); O=load(Do); rng=np.random.default_rng(5)
def sample(T,n): a=np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1); i=rng.choice(len(T),n,p=a/a.sum()); return (T[i]*rng.dirichlet([1,1,1],n)[:,:,None]).sum(1)
def top(T,P,lo,hi):
    I,Z=sr.heights(T,P[:,:2]); d=Z-P[I,2]; k=(d>lo)&(d<hi); o=np.full(len(P),np.nan); j=np.argsort(d[k]); o[I[k][j]]=d[k][j]; return o
def show(n,P): 
    if len(P): t=cKDTree(P); c,l=connected_components(t.sparse_distance_matrix(t,2.)); b=np.bincount(l); print("  ",n,"点",len(P),"处",c,[(P[l==i].mean(0).round(1).tolist(),int(b[i])) for i in np.argsort(-b)[:10]])
    else: print("  ",n,0)
P=sample(N[1],400000); d=top(N[2],P,-.5,.5); print("画面与碰撞高差 最大 %.2f cm，缺碰撞 %d 点"%(np.nanmax(abs(d))*100,np.isnan(d).sum()))
a=top(N[3],P,.004,.25); f=~np.isnan(a); Po=P[f]; b=top(O[1],Po,-2,2); Q=Po.copy(); Q[:,2]+=np.nan_to_num(b); was=~np.isnan(top(O[3],Q,.004,.25)); print("路面上冒出别的面(0.4~25 cm)"); show("新旧都有",Po[was]); show("新出现",Po[~was])
def rim(M):
    F=[];V=[];o=0
    T=np.round(M*1000).astype(np.int64).reshape(-1,3); _,iv=np.unique(T,axis=0,return_inverse=True); F=iv.reshape(-1,3); E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); u,i,c=np.unique(np.sort(E,1),axis=0,return_index=True,return_counts=True); i=i[c==1]; X=M.reshape(-1,3); fi=i%len(F); s=i//len(F); A,B=M[fi,s],M[fi,(s+1)%3]; C=M[fi,(s+2)%3]; m=(A+B)/2; n=B[:,:2]-A[:,:2]; n=np.c_[-n[:,1],n[:,0]]/np.maximum(np.hypot(*n.T),1e-9)[:,None]; n*=-np.sign((n*(C-m)[:,:2]).sum(1))[:,None]; return m,n
m,n=rim(N[1]); al=np.concatenate([N[1],N[3]]); ao=np.concatenate([O[1],O[3]]); 
for w in(.03,.12):
    q=np.c_[m[:,:2]+n*w,m[:,2]]; g=np.isnan(top(al,q,-.35,1.2)); go=np.isnan(top(ao,q,-.45,1.3)); print("路边往外 %.0f cm 处没有面（低 35 cm 以上）：新 %d 旧 %d / %d"%(w*100,g.sum(),go.sum(),len(q))); show("只有新的缺",q[g&~go])
L=sr.lines(Dn,lat=(-1.2,0,1.2)); T=sr.road_tris({k:m for k,m in N[0].items() if k.startswith("C_drive")}) if 0 else up(N[2]); R=sa.profile(T,L); print("赛道",{r:"缺 %d 坡折 %.1f%% 台阶 %.1f cm"%(sum(int(np.isnan(z).sum()) for q,o,u,X,z in R if q==r),max(sr.kinks(z,X)[0].max() for q,o,u,X,z in R if q==r)*100,max(sr.kinks(z,X)[1].max() for q,o,u,X,z in R if q==r)*100) for r in(1,3,7,9,10)})
L=sa.lines(Dn); R=sa.profile(T,L); sr._kinks=sr.kinks; print("全部行车线",len(L),"缺面点",sum(int(np.isnan(z).sum()) for *_,z in R),"坡折最大 %.1f%%"%(max(sa.open_kinks(z,X)[0].max() for r,o,u,X,z in R)*100),"台阶最大 %.1f cm"%(max(sa.open_kinks(z,X)[1].max() for r,o,u,X,z in R)*100))
