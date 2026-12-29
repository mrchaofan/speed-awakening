"""悬边封口：挡墙护坡（W_wall*/Ground 薄片）外沿本该落到地面，后来铺的楼前平台或地形比它低，外沿悬空、下面露黑缝。
由 seal_city.py 在补反向面之后调用；单独运行 seal_lips.py 输入Data目录 输出Data目录 [-n 只列不写]。已处理的边会被判为封闭，重复运行不再添加。
1 找：朝上的 Ground 面的敞开边，外侧下方 18 cm 以上才有落脚面，且从外朝里看没有东西挡住，且从路面、人行道、广场、楼前平台 60 m 内看得进去。
2 修：一律只加不删。挡土墙——沿边砌混凝土面接到地面以下 35 cm；悬空 1.15 m 以上、后面看得见店面窗户行人街具的做挑檐——20~30 cm 厚的板边、板底和立柱，不堵店面。"""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_audit as sa, seal_shape as sh, collections
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
STEP=.8
def slabs(M):
    """朝上的 Ground 三角形（网格名, n×3×3 米）"""
    for k,m in M.items():
        if k[:2]!="W_" or k=="W_water": continue
        X=np.vstack([s[1][s[5]] for s in m.S if s[0]=="Ground"] or [np.zeros((0,3,3))]).astype(float)/100; n=-np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); L=np.linalg.norm(n,axis=1); X=X[(n[:,2]>.35*L)&(L>1e-6)]
        if len(X): yield k,X
def edges(M):
    K=[];R=[]
    for k,X in slabs(M):
        id=np.unique(np.round(X.reshape(-1,3)*50).astype(int),axis=0,return_inverse=True)[1].reshape(-1,3); e=np.stack([id[:,[0,1]],id[:,[1,2]],id[:,[2,0]]],1).reshape(-1,2); _,iv,ct=np.unique(np.sort(e,1),axis=0,return_inverse=True,return_counts=True); b=np.flatnonzero((ct[iv.ravel()]==1)&(e[:,0]!=e[:,1])); t,q=b//3,b%3; A,B,O=X[t,q],X[t,(q+1)%3],X[t,(q+2)%3]; h=np.hypot(*(B-A)[:,:2].T); g=h>.05; A,B,O,h=A[g],B[g],O[g],h[g]; u=(B-A)[:,:2]/h[:,None]; nn=np.c_[u[:,1],-u[:,0]]; nn*=np.where(((O-A)[:,:2]*nn).sum(1)>0,-1,1)[:,None]; K+=[k]*len(A); R.append(np.c_[A,B,nn])
    R=np.vstack(R); return np.array(K),R[:,:3],R[:,3:6],R[:,6:]
def find(M,I,D="",log=print,seed=5):
    """返回敞开悬边的小段：a b 端点、n 朝外、z 三处落脚面高度(a,b,中)、看得见的次数、成处编号、源网格"""
    K,A,B,N=edges(M); m=np.maximum(1,np.ceil(np.linalg.norm(B-A,axis=1)/STEP)).astype(int); r=np.repeat(np.arange(len(A)),m); i=np.concatenate([np.arange(x) for x in m]); d=(B-A)[r]; a=A[r]+d*(i/m[r])[:,None]; b=A[r]+d*((i+1)/m[r])[:,None]; n=N[r]; c=(a+b)/2
    sc=sa.Scene(D,M,I,skip=("H_","T_","C_","Z_","F_","V_","B_","P_","J_","R_")); Z=[]
    for p in(a,b,c):
        q=sc.cast(2,np.c_[p[:,:2]+n*.06,p[:,2]-.03,np.tile([0,0,-1.],(len(p),1))]); Z.append(np.where(q["tf"]<=q["tb"]+.01,p[:,2]-.03-q["tf"],np.nan))
    Z=np.array(Z).T; gap=c[:,2]-Z[:,2]; j=np.flatnonzero((gap>.18)&(gap<14)); op=np.zeros(len(j),int)
    for f in(.25,.5,.75): q=sc.cast(2,np.c_[c[j,:2]+n[j]*.05,c[j,2]-gap[j]*f,-n[j],np.zeros(len(j))]); op+=(np.minimum(q["tf"],q["tb"])>.45)|(q["tb"]<q["tf"]-.01)
    q=sc.cast(2,np.c_[c[j,:2]+n[j]*.05,c[j,2]-.1,-n[j],np.zeros(len(j))]); op[(q["tf"]<.06)&(q["tf"]<=q["tb"])]=0      # 紧贴边沿已有朝外的板边：处理过了
    j=j[op>=2]; a,b,c,n,Z,gap,K=a[j],b[j],c[j],n[j],Z[j],gap[j],K[r[j]]
    # 视点：可驾驶路面与楼前平台
    sc=sa.Scene(D,M,I); P=np.vstack([sa.views(M,seed=seed),sa.views({"W_plaza_"+k:cb.Mesh(k,1,0,[s for s in m.S if s[0]=="Paver"]) for k,m in M.items() if k[:2]=="S_" and m.col},seed=seed+1)]); up=sc.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); V=P[(np.minimum(up["tf"],up["tb"])>2)&~(up["tb"]<up["tf"]-.01)]+[0,0,1.5]
    q=c-np.c_[np.zeros((len(c),2)),gap*.5]; q[:,:2]+=n*.02; g=np.random.default_rng(3); R=[];o=[]
    for i,L in enumerate(cKDTree(V).query_ball_point(q,60)):
        w=np.array(sorted(L),int); w=w[((V[w,0]-q[i,0])*n[i,0]+(V[w,1]-q[i,1])*n[i,1])>.5] if len(w) else w
        if not len(w): continue
        w=w[np.argsort(np.linalg.norm(V[w]-q[i],axis=1),kind="stable")]; w=np.r_[w[:14],g.choice(w[14:],min(len(w)-14,18),False)] if len(w)>14 else w; z=q[i]+[0,0,1]*((g.random((len(w),1))-.5)*.8*gap[i]); v=z-V[w]; l=np.linalg.norm(v,axis=1); R.append(np.c_[V[w],v/l[:,None]]); o+=[(i,x) for x in l]
    R=np.vstack(R); o=np.array(o); h=sc.cast(2,R); s=np.minimum(h["tf"],h["tb"])>o[:,1]-.03; see=np.bincount(o[s,0].astype(int),minlength=len(c)); v=np.flatnonzero(see>=2)
    if not len(v): log("悬边：看得见的 0 处"); return None
    # 看得见的段沿同一条悬边再延 8 m，端头不留口
    dn,_=cKDTree(c[v]).query(c); p=cKDTree(c).query_pairs(1.7,output_type="ndarray"); p=p[K[p[:,0]]==K[p[:,1]]]; w=dn<8; p=p[w[p].all(1)]; g=connected_components(coo_matrix((np.ones(len(p)),(p[:,0],p[:,1])),(len(c),len(c))),False)[1]; k=np.isin(g,np.unique(g[v]))&w; _,g=np.unique(g[k],return_inverse=True)
    # 从车内看进去，后面是店面、窗户、人和街具的比例与距离
    V=V[:]; f=np.isin(o[:,0],np.flatnonzero(k))&s; da,na,_,_=sh.seen(sc,R[f]); oi=o[f]; x=np.full(len(c),-1); x[k]=g; gi=x[oi[:,0].astype(int)]; det=np.array([str(e)[:2] in("H_","F_","P_","B_") for e in na])&(da<1e8); det&=da-oi[:,1]<15; tot=np.bincount(gi,minlength=g.max()+1); dd=np.bincount(gi[det],minlength=g.max()+1)
    return dict(a=a[k],b=b[k],n=n[k],Z=Z[k],gap=gap[k],see=see[k],g=g,K=K[k],share=dd/np.maximum(tot,1),bin=np.isin(np.flatnonzero(k),v))
def box(S,c,u,l,w,z0,z1):
    """竖直方柱：中心、方向、边长"""
    v=np.array([-u[1],u[0]]); p=[c+u*l/2*i+v*w/2*j for i,j in((-1,-1),(1,-1),(1,1),(-1,1))]; V=np.array([[*q,z] for z in(z0,z1) for q in p]); F=[]
    for i in range(4): j=(i+1)%4; F+=[[i,j,j+4],[i,j+4,i+4]]
    F=np.array(F); f=cb.face(V,F); o=((V[F].mean(1)[:,:2]-c)*f[:,:2]).sum(1); F[o<0]=F[o<0][:,::-1]; S.add("Concrete",V,F)
def close(M,I,S,D="",log=print):
    """补面写进收集器 S（seal_city.Seal）；返回每处的记录"""
    d=find(M,I,D,log); R=[]
    if d is None: return R
    X=[(k,x) for k,x in slabs(M)]; O=np.vstack([A[:,:3] for k,A in I.items() if k[:2] in("H_","F_","T_") and k not in("F_drain","F_manhole","F_bulbs") and len(A)]).astype(float)/100; ot=cKDTree(O[:,:2])
    # 做法：净空够、后面看得见店面窗户行人街具的做挑檐；同一块板 8 m 内相邻、净空也够的跟着做，不让半边墙挡住店面
    G=range(d["g"].max()+1); med_=np.array([np.median(d["gap"][(d["g"]==g)&d["bin"]]) for g in G]); eave=(med_>=1.6)&(d["share"]>=.10)|(med_>=1.15)&(d["share"]>=.25); cc=(d["a"]+d["b"])/2; kk=np.array([d["K"][d["g"]==g][0] for g in G])
    while True:
        add=[g for g in G if not eave[g] and med_[g]>=1.2 and any(eave[h] and kk[h]==kk[g] and cKDTree(cc[d["g"]==h]).query(cc[d["g"]==g])[0].min()<8 for h in G)]
        if not add: break
        eave[add]=True
    for g in G:
        i=np.flatnonzero(d["g"]==g); a,b,n,Z,gap=[d[x][i] for x in("a","b","n","Z","gap")]; L=np.linalg.norm(b-a,axis=1); vis=d["bin"][i]; med=float(np.median(gap[vis])); sh_=float(d["share"][g]); can=bool(eave[g]); lo=np.nanmin(Z,1); ok=np.isfinite(lo); a,b,n,L,lo,gp,vs=a[ok],b[ok],n[ok],L[ok],lo[ok],gap[ok],vis[ok]
        V=np.stack([a,b,np.c_[b[:,:2],lo-.35],np.c_[a[:,:2],lo-.35]],1); np_=0
        if can:
            TH=.30 if med>=1.6 else .20; V[:,2,2],V[:,3,2]=b[:,2]-TH,a[:,2]-TH; T=dict(X)[d["K"][i[0]]]; t=T[cKDTree(np.vstack([a,b])).query(T.reshape(-1,3))[0].reshape(-1,3).min(1)<7]-[0,0,TH]; S.add("Concrete",t.reshape(-1,3),np.arange(len(t)*3).reshape(-1,3)[:,::-1]); used=np.zeros((0,2))
            for q in np.argsort(-gp,kind="stable"):                                # 立柱：每 3.6 m 左右一根，缩进 25 cm，避开人和街具
                if gp[q]<1.2: break
                p=(a[q]+b[q])[:2]/2-n[q]*.25
                if len(used) and np.hypot(*(used-p).T).min()<3.6: continue
                z=(a[q,2]+b[q,2])/2; w=ot.query_ball_point(p,.65)
                if any(abs(O[x,2]-lo[q])<2 for x in w): continue
                box(S,p,np.array([-n[q,1],n[q,0]]),.3,.3,lo[q]-.3,z-TH+.02); used=np.vstack([used,p]); np_+=1
        V[:,:,:2]+=n[:,None]*.004; F=np.arange(len(V))[:,None,None]*4+np.array([[0,1,2],[0,2,3]]); r=(cb.face(V.reshape(-1,3),F[:,0])[:,:2]*n).sum(1)<0; F[r]=F[r][:,:,::-1]; S.add("Concrete",V.reshape(-1,3),F.reshape(-1,3)); c=(a+b)/2
        R.append(dict(做法="挑檐" if can else "挡土墙",源=d["K"][i[0]],位置=(c[vs].mean(0)*[1,-1,1]).round(1).tolist(),可见长=round(float(L[vs].sum()),1),面积=round(float((L*gp)[vs].sum()),1),悬空=round(med,2),最高=round(float(gp[vs].max()),2),封长=round(float(L.sum()),1),景物=round(sh_,2),柱=np_))
    R.sort(key=lambda x:-x["面积"]); log("悬边",len(R),"处 可见长 %.0f m 面积 %.0f m²，挡土墙 %d 处，挑檐 %d 处，封口总长 %.0f m"%(sum(x["可见长"] for x in R),sum(x["面积"] for x in R),sum(x["做法"]=="挡土墙" for x in R),sum(x["做法"]=="挑檐" for x in R),sum(x["封长"] for x in R))); return R
def main(D,O,dry=False):
    import seal_city as sc,shutil; D,O=[x.rstrip("/")+"/" for x in(D,O)]; M=cb.read_mesh(D+"city_mesh.bin"); I=cb.read_inst(D+"city_inst.bin"); S=sc.Seal(); S.d={k:m for k,m in M.items() if k.startswith("W_seal_")}; n0={k:sum(len(s[5]) for s in m.S) for k,m in M.items()}; R=close(M,I,S,D); [print(*[f"{k}{v}" for k,v in x.items()]) for x in R]
    if dry: return
    os.makedirs(O,exist_ok=True); [shutil.copy2(D+f,O+f) for f in os.listdir(D) if f!="city_mesh.bin" and os.path.realpath(D)!=os.path.realpath(O)]; M.update(S.d); sh.nanite(M,n0); ch=[k for k,m in S.d.items() if sum(len(s[5]) for s in m.S)!=n0.get(k,0)]; cb.write_mesh(O+"city_mesh.bin",M); L=[l for l in open(D+"city_static.txt").read().split("\n") if l and not l.startswith("W_seal_")]+[f"{k} 1" for k in M if k.startswith("W_seal_")]; open(O+"city_static.txt","w").write("\n".join(L)); print("要重烘的网格",len(ch),*ch,"新增三角形",sum(len(s[5]) for k in ch for s in M[k].S)-sum(n0.get(k,0) for k in ch))
if __name__=="__main__": A=[x for x in sys.argv[1:] if x[0]!="-"]; main(A[0],A[1] if len(A)>1 else A[0],"-n" in sys.argv)
