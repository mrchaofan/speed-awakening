"""道路几何验证（不开车，逐条边、逐个面，不靠碰运气）：road_proof.py 数据目录。任何一条不成立就退出 1。
  1 碰撞路面与画面路面是同一组三角形，所以看到什么就碰到什么
  2 除外沿以外，每条边恰好属于两个三角形：路面没有洞、没有缝、没有叠层台阶
  3 相邻三角形夹角都在限值内：路面处处平顺，车轮不会撞上棱
  4 每一段外沿上都立着护墙（或封路设施），墙脚就在外沿上：开不出去，也没有空气墙
  5 所有碰撞面（墙、楼、桥、地形、街具凸包）按 8 cm 取点，没有一个点落在路面上方车身高度内：路上没有看不见的东西
  6 看得见但没有碰撞的网格（灯带、装饰）同样不许伸进路面上方"""
import sys,os,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); from pathlib import Path; import numpy as np, shapely, citybin as cb, reach_audit as ra; from fast_heights import heights
from scipy.spatial import cKDTree; from scipy.sparse.csgraph import connected_components
D=sys.argv[1].rstrip("/")+"/"; T0=time.time(); bad=[]; ANG=8.; IN=.04
def rep(n,ok,*a): print("[%4.0fs]"%(time.time()-T0),"成立" if ok else "不成立",n,*a,flush=True); bad.append(n) if not ok else None
def spots(P,v=None,k=12):
    if not len(P): return []
    t=cKDTree(P); c,l=connected_components(t.sparse_distance_matrix(t,2.)); n=np.bincount(l); return c,[(P[l==i].mean(0).round(1).tolist(),int(n[i]),None if v is None else round(float(v[l==i].max()),2)) for i in np.argsort(-n)[:k]]
M=cb.read_mesh(D+"city_mesh.bin"); g=lambda f:np.concatenate([np.zeros((0,3,3))]+[m.tri() for k,m in M.items() if f(k,m)]).astype(float)/100
V=g(lambda k,m:k.startswith(("W_road","W_junction"))); T=g(lambda k,m:k.startswith("C_drive"))
def lone(A,B):
    """A 中在 B 里找不到同一个三角形（重心相差 3 mm 以上）的面积"""
    d=cKDTree(B.mean(1)).query(A.mean(1),distance_upper_bound=.01)[0]>.003; return np.linalg.norm(np.cross(A[:,1]-A[:,0],A[:,2]-A[:,0]),axis=1)[d].sum()/2
x,y=lone(V,T),lone(T,V); rep("画面与碰撞是同一张面",x<.5 and y<.5,"三角",len(V),len(T),"只在一边的面积 m² %.3f %.3f"%(x,y))
_,ix,iv=np.unique(np.round(T*500).astype(np.int64).reshape(-1,3),axis=0,return_index=True,return_inverse=True); X=T.reshape(-1,3)[ix]; F=iv.reshape(-1,3); F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,2]!=F[:,0])]
E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); S=np.sort(E,1); _,inv,c=np.unique(S[:,0]*len(X)+S[:,1],return_inverse=True,return_counts=True); inv=inv.ravel(); many=np.flatnonzero(c>2); one=E[c[inv]==1]; deg=np.bincount(one.ravel(),minlength=len(X)); B=X[one]; L=np.linalg.norm(B[:,1]-B[:,0],axis=1)
rep("每条内部边恰好两个三角形",len(many)==0,"多于两个的边",len(many),"内部边",int((c==2).sum())); odd=np.flatnonzero(deg%2)
comp=connected_components(__import__("scipy.sparse",fromlist=["coo_matrix"]).coo_matrix((np.ones(len(one)),(one[:,0],one[:,1])),(len(X),len(X))),False)[1]; per=np.bincount(comp[one[:,0]],L); per=per[per>0]
rep("外沿全部闭合",len(odd)==0,"外沿环",len(per),"最短 %.2f m"%per.min(),"总长 %.1f km"%(per.sum()/1000),"端点单出",X[odd][:5].round(1).tolist())
rep("路面里没有小洞",(per>6).all(),"周长 6 m 以内的环",int((per<=6).sum()))
o=np.argsort(inv,kind="stable"); n=-np.cross(X[F[:,1]]-X[F[:,0]],X[F[:,2]]-X[F[:,0]]); ar=np.linalg.norm(n,axis=1)/2; n/=np.maximum(np.linalg.norm(n,axis=1),1e-12)[:,None]; f=np.tile(np.arange(len(F)),3)[o]; i=inv[o]; j=np.flatnonzero((i[1:]==i[:-1])&(c[i[1:]]==2)); p,q=f[j],f[j+1]; mid=X[E[o][j]].mean(1); ang=np.degrees(np.arccos(np.clip((n[p]*n[q]).sum(1),-1,1))); w=(ar[p]>2e-4)&(ar[q]>2e-4)
rep("相邻面夹角不超过 %g°"%ANG,not (ang[w]>ANG).any(),"最大 %.1f°"%ang[w].max(),"大于 3° 的边",int((ang[w]>3).sum()),"大于 5° 的边",int((ang[w]>5).sum()),spots(mid[w][ang[w]>ANG],ang[w][ang[w]>ANG]))
up=n[:,2]; rep("路面全部朝上",(up[ar>2e-4]>.8).all(),"最陡 %.1f°"%np.degrees(np.arccos(up[ar>2e-4].min())))
# ---- 外沿与护墙
G=cb.read_guards(D+"guards.bin"); gs=np.vstack([np.stack([q[:-1,[0,1,4]],q[1:,[0,1,4]]],1) for _,L_ in G for q in L_]).astype(float)/100; Q=B.mean(1); m=max(2,1); Pt=np.vstack([B[:,0]+(B[:,1]-B[:,0])*u for u in(.1,.5,.9)]); tr=shapely.STRtree(shapely.linestrings(gs[:,:,:2])); a,b=tr.query(shapely.points(Pt[:,:2]),predicate="dwithin",distance=1.); u=gs[b]; d=u[:,1]-u[:,0]; t=np.clip(((Pt[a]-u[:,0])[:,:2]*d[:,:2]).sum(1)/np.maximum((d[:,:2]**2).sum(1),1e-12),0,1); r=Pt[a]-(u[:,0]+d*t[:,None]); h=np.hypot(r[:,0],r[:,1]); k=abs(r[:,2])<.4; best=np.full(len(Pt),9.); np.minimum.at(best,a[k],h[k]); dz=np.full(len(Pt),9.); np.minimum.at(dz,a[h<.1],abs(r[h<.1,2]))
wc=M["W_close"].tri().mean(1)/100 if "W_close" in M else np.zeros((1,3))+1e6; far=best>.06; far&=cKDTree(wc).query(Pt)[0]>9; rep("每段外沿都有护墙",not far.any(),"外沿取点",len(Pt),"离墙脚最远 %.3f m"%best.max(),"墙脚与路面高差最大 %.1f cm"%(dz[dz<9].max()*100),spots(Pt[far],best[far]))
# ---- 碰撞面取点
W=ra.World(Path(D),broken=False,Pr={k:v for k,v in ra.props(Path(D)/'props.bin').items() if not k.startswith('J_')})      # J_：断头路上看得见的封路套件，原本就立在路上
C=W.T.reshape(-1,3,3).astype(float); C=C/100 if abs(C).max()>1e4 else C; K=W.K; keep=~np.isin(K,[ra.KIND[k] for k in("road","g2","g3")]); q=np.concatenate([np.stack([gs[:,0],gs[:,1],gs[:,1]+[0,0,1.07]],1),np.stack([gs[:,0],gs[:,1]+[0,0,1.07],gs[:,0]+[0,0,1.07]],1)]); C=np.concatenate([C[keep],q]); K=np.r_[K[keep],np.full(len(q),ra.KIND["g3"],K.dtype)]; TL=2.; lo=X[:,:2].min(0)-4; sh=np.ceil((X[:,:2].max(0)+4-lo)/TL).astype(int); zl=np.full(sh,1e9); zh=np.full(sh,-1e9)
rt=X[F]
for u in np.random.default_rng(0).dirichlet([1,1,1],12): z=(rt*u[None,:,None]).sum(1); ij=((z[:,:2]-lo)/TL).astype(int); np.minimum.at(zl,(ij[:,0],ij[:,1]),z[:,2]); np.maximum.at(zh,(ij[:,0],ij[:,1]),z[:,2])
from scipy.ndimage import minimum_filter,maximum_filter; zl=minimum_filter(zl,3); zh=maximum_filter(zh,3)
bt=shapely.STRtree(shapely.linestrings(B[:,:,:2])); bz=B[:,:,2].mean(1)
def cand(C):
    a=np.clip(((C[:,:,:2].min(1)-lo)/TL).astype(int),0,sh-1); b=np.clip(((C[:,:,:2].max(1)-lo)/TL).astype(int),0,sh-1); r=np.zeros(len(C),bool)
    for i in range(int((b-a)[:,0].max())+1):
        for j in range(int((b-a)[:,1].max())+1): x=np.minimum(a[:,0]+i,b[:,0]); y=np.minimum(a[:,1]+j,b[:,1]); r|=(C[:,:,2].max(1)>zl[x,y]+.03)&(C[:,:,2].min(1)<zh[x,y]+1.6)
    return r
src=np.arange(len(C))
while True:                                                                # 大三角一分为四，直到都小于 6 m，中途筛掉挨不着路面的
    k=np.zeros(len(C),bool); e=np.ptp(C[:,:,:2],axis=1).max(1); k[e>60]=True
    for u,v in((-1,2),(2,6),(6,16),(16,60)): s_=(e>u)&(e<=v); k[s_]=cand(C[s_]) if s_.any() else False
    C,src=C[k],src[k]; b=np.ptp(C,axis=1).max(1)>6
    print('  切细',len(C),int(b.sum()),'%.0fs'%(time.time()-T0),flush=True)
    if not b.any(): break
    q=C[b]; m=(q+np.roll(q,-1,1))/2; C=np.concatenate([C[~b],np.stack([q[:,0],m[:,0],m[:,2]],1),np.stack([m[:,0],q[:,1],m[:,1]],1),np.stack([m[:,2],m[:,1],q[:,2]],1),m]); src=np.r_[src[~b],np.tile(src[b],4)]
K=K[src]; ok=np.arange(len(C)); print("[%4.0fs]"%(time.time()-T0),"挨着路面的碰撞面",len(C),flush=True);
from fast_over import over; oi,ov,tot=over(T,C,B,IN,.08,.03,1.5); n=len(oi); P=ov[:n,:3].copy(); v=ov[:n,3].copy(); k=K[oi[:n]]; print("[%4.0fs]"%(time.time()-T0),"取点",tot,"在路面上方",n,flush=True)
u=np.unique(np.c_[np.round(P*2).astype(int),k],axis=0,return_index=True)[1]; P,k,v=P[u],k[u],v[u]      # 半米一格留一个，方便列出位置
I_=cb.read_inst(D+"city_inst.bin"); vis=[(k,s_[0],s_[1][s_[5]].astype(float)/100) for k,m in M.items() if k not in I_ and not k.startswith(("W_road","W_junction","W_mark","C_","W_close","J_")) for s_ in m.S if len(s_[5])]; vk=np.repeat(np.arange(len(vis)),[len(x[2]) for x in vis]); o1,o2,_=over(T,np.concatenate([x[2] for x in vis]),B,IN,.12,.03,1.8); rep("路面上方没有伸进来的画面网格",len(o1)==0,"网格",len(vis),{vis[i][0]+"/"+vis[i][1]:o2[vk[o1]==i,:3].mean(0).round(1).tolist() for i in np.unique(vk[o1])[:12]})
nm={b:a for a,b in ra.KIND.items()}; near=cKDTree(wc).query(P)[0]<9 if len(P) else np.zeros(0,bool); P,k,v=P[~near],k[~near],v[~near]
rep("路面上方没有任何碰撞体",len(P)==0,"检查点",tot,"落在路上的点",len(P)); [print("      ",nm.get(x,x),spots(P[k==x],v[k==x])) for x in np.unique(k)]
np.savez("/tmp/sa/road_proof_hits.npz",P=P,k=k,v=v)
sys.exit(len(bad)>0)
