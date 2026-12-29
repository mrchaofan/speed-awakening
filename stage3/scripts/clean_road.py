"""把立在车道里的东西清出去：伸进路口铺面的护栏段（连同立柱、背面补片）、长在路面上的行道树与街具、锚在路口车道上的斜拉索。
用法 clean_road.py 数据目录。改 city_mesh / city_inst / guards / city_path；可重复执行（第二次没有可清的）。"""
import sys,os,struct; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_road as sr
from scipy.spatial import cKDTree
PR=np.array([(0,-.1),(0,.5),(.06,.58),(.29,.58),(.35,.5),(.35,-1.2)])
def main(D):
    D=D.rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); I=cb.read_inst(D+"city_inst.bin"); RT=sr.road_tris(M); raw=open(D+"guards.bin","rb").read(); G=cb.read_guards(D+"guards.bin"); ns=sum(len(L) for _,L in G); cut=raw.rfind(b"SAGC"); cls=np.frombuffer(raw,"u1",ns,cut+4)
    # ---- 护栏：骨架两侧都是同一层路面（高差 < 20 cm）的段 ----
    A=[];N=[];K=[]
    for g,(nm,L) in enumerate(G):
        for s,q in enumerate(L): c=q.astype(float)/100; l=np.r_[0,np.cumsum(np.hypot(*np.diff(c[:,:2],axis=0).T))]; u=np.linspace(0,l[-1],9); A.append(np.c_[[np.interp(u,l,c[:,k]) for k in(0,1,4)]].T); n=np.c_[[np.interp(u,l,c[:,k]) for k in(2,3)]].T; N.append(n/np.maximum(np.hypot(*n.T),1e-9)[:,None]); K+=[(g,s)]
    A=np.array(A);N=np.array(N); m=len(A); z=[]
    for sd in(-.6,1.0): J,Z=sr.heights(RT,(A[...,:2]+N*sd).reshape(-1,2)); h=np.full(m*9,np.nan); r=A[...,2].reshape(-1); g=np.abs(Z-r[J])<.8; np.fmax.at(h,J[g],Z[g]); z.append(h.reshape(m,9))
    ok=(np.abs(z[0]-z[1])<.20).mean(1)>=.6; C=(A[...,:2]+N*.17).reshape(-1,2); w=np.arange(8)*np.pi/4; Q=(C[:,None]+.75*np.c_[np.cos(w),np.sin(w)]).reshape(-1,2); J,Z=sr.heights(RT,Q); r=A[...,2].reshape(-1); g=(Z-r[J//8]>-.5)&(Z-r[J//8]<1.7); h=np.zeros(len(Q),bool); h[J[g]]=True; ok|=h.reshape(m,9,8).all(2).mean(1)>=.5   # 四周 0.75 m 全是同层路面：弯角交叉残留的断头（含半埋在路面下的）
    z=[np.where(np.isfinite(z[0]),z[0],A[...,2]),z[1]]; bad={K[i] for i in np.flatnonzero(ok)}; base={K[i]:np.nanmean(z[0][i]) for i in np.flatnonzero(ok)}; print("清掉护栏段",len(bad),"/",m)
    BP=A[ok].reshape(-1,3); bt=cKDTree(BP[:,:2]) if len(BP) else None; keepc=[]; i=0; G2=[]
    for g,(nm,L) in enumerate(G):
        k=[(g,s) not in bad for s in range(len(L))]; keepc+=list(cls[i:i+len(L)][k]); i+=len(L); q=M[nm]
        if not all(k):
            R=np.vstack([np.c_[x[:,[0,1,4]],x[:,2:4],np.full(len(x),s)] for s,x in enumerate(L)]).astype(float); mid=np.vstack([(R[1:]+R[:-1])/2])[np.diff(R[:,5])==0]; sg=R[1:,5][np.diff(R[:,5])==0]; t=cKDTree(np.c_[mid[:,:2]+mid[:,3:5]*.17,mid[:,2]])
            for s in q.S: c=s[1][s[5]].mean(1); own=sg[t.query(c*[1,1,1])[1]].astype(int); s[5]=s[5][np.array(k)[own]]
            for s in range(len(L)):                                # 断口封端
                if not k[s]: continue
                for e,nb in((0,s-1),(-1,s+1)):
                    if not(0<=nb<len(L)) or k[nb] or np.linalg.norm(L[nb][-1 if e==0 else 0][:2]-L[s][e][:2])>20: continue
                    r=L[s][e].astype(float); d=r[2:4]/max(np.hypot(*r[2:4]),1e-9); V=np.array([[*(r[:2]+d*x*100),r[4]+y*100] for x,y in PR]); F=np.array([[0,1,4],[0,4,5],[1,2,3],[1,3,4]]); q.add("Concrete",V,np.vstack([F,F[:,::-1]]))
                    for hh in(.80,1.02): c=np.array([*(r[:2]+d*17),r[4]+hh*100]); w=np.arange(6)*np.pi/3; V=np.vstack([c,c+np.c_[np.outer(np.cos(w),d)*5,np.sin(w)*5]]); F=np.array([[0,1+x,1+(x+1)%6] for x in range(6)]); q.add("Metal",V,np.vstack([F,F[:,::-1]]),C=(140,148,153,107))
            for s in q.S: us,f=np.unique(s[5],return_inverse=True); s[1],s[2],s[3],s[4]=[x[us] for x in s[1:5]]; s[5]=f.reshape(-1,3).astype("i4")
            q.S=[s for s in q.S if len(s[5])]
        L=[x for x,y in zip(L,k) if y]
        if L and q.S: G2.append((nm,L))
        else: M.pop(nm,None); assert not L
    dl=0
    if bt is not None:
        for nm,q in M.items():
            if not nm.startswith("W_seal"): continue
            for s in q.S:
                if s[0] not in("Concrete","Metal"): continue
                T=s[1][s[5]].astype(float)/100; d,j=bt.query(T.mean(1)[:,:2]); x=(d<.45)&(T[...,2].max(1)>BP[j,2]+.03)&(T[...,2].max(1)<BP[j,2]+1.4); dl+=int(x.sum()); s[5]=s[5][~x]
            q.S=[s for s in q.S if len(s[5])]
        P=I["F_post"][:,:3]/100; d,j=bt.query(P[:,:2]); x=(d<.45)&(np.abs(P[:,2]-BP[j,2]-.5)<1); I["F_post"]=I["F_post"][~x]; print("护栏背面补片",dl,"立柱",int(x.sum()))
        for nm in [n for n in M if n.startswith("W_seal") and not M[n].S]: del M[nm]
    # ---- 车站平台压进护栏内侧的一条、戳出路面的地形 ----
    import shapely; from shapely.geometry import Polygon; q=M["W_plaza"]; X=q.tri()/100; lo,hi=X.min((0,1))-3,X.max((0,1))+3; near=RT[(RT[...,:2].max(1)>lo[:2]).all(1)&(RT[...,:2].min(1)<hi[:2]).all(1)&(np.abs(RT[...,2].mean(1)-42.82)<2.5)]; U=shapely.unary_union([Polygon(t[:,:2]) for t in near]).buffer(.36); ct=0
    for nm in ["W_plaza"]+[n for n in M if n.startswith("W_seal")]:
        for s in M[nm].S:
            if s[0]!="Paver" or not len(s[5]): continue
            T=s[1][s[5]].astype(float)/100; f=cb.face(s[1],s[5]); f=f/np.maximum(np.linalg.norm(f,axis=1),1e-9)[:,None]; c=(np.abs(f[:,2])>.9)&(np.abs(T[...,2]-42.82).max(1)<.03)&(T[...,:2].max(1)>lo[:2]).all(1)&(T[...,:2].min(1)<hi[:2]).all(1); out=[]; drop=[]
            for i in np.flatnonzero(c):
                P=Polygon(T[i,:,:2])
                if not P.intersects(U) or P.intersection(U).area<.02: continue
                drop.append(i); ct+=1
                for g in getattr(P.difference(U),"geoms",[P.difference(U)]):
                    if g.geom_type!="Polygon" or g.area<.01: continue
                    for t in shapely.get_parts(shapely.constrained_delaunay_triangles(g)) if hasattr(shapely,"constrained_delaunay_triangles") else [t for t in shapely.get_parts(shapely.delaunay_triangles(g)) if g.contains(t.representative_point())]:
                        v=np.array(t.exterior.coords)[:3]; v=v if ((v[1]-v[0])[0]*(v[2]-v[0])[1]-(v[1]-v[0])[1]*(v[2]-v[0])[0]>0)==(f[i,2]<0) else v[::-1]; out.append((v,i))
            if not drop: continue
            uv=[np.linalg.solve(np.c_[T[i,:,:2],np.ones(3)],s[3][s[5][i]].astype(float)) for _,i in out]; col=s[4][s[5][drop[0],0]]; s[5]=np.delete(s[5],drop,0); V=np.vstack([np.c_[v,np.full(3,42.82)] for v,_ in out])*100; UV=np.vstack([np.c_[v,np.ones(3)]@a for (v,_),a in zip(out,uv)]); F=np.arange(len(V)).reshape(-1,3); fz=cb.face(V,F)[:,2]; bad_=np.sign(fz)!=np.sign([f[i,2] for _,i in out]); F[bad_]=F[bad_][:,::-1]; M[nm].add("Paver",V,F,U=UV,C=col)
        M[nm].S=[s for s in M[nm].S if len(s[5])]
    print("平台裁掉压路部分的三角形",ct)
    t=sr.sec(M["W_terrain"],"Ground") if hasattr(sr,"sec") else next(x for x in M["W_terrain"].S if x[0]=="Ground"); low=0
    for _ in range(4):                                             # 路面点上方 2 m 内还有地形：压低所在三角形的顶点
        TT=t[1][t[5]].astype(float)/100; c=RT.mean(1); e=np.vstack([c,(RT[:,0]+RT[:,1])/2,(RT[:,1]+RT[:,2])/2]); near_=TT; J,Z=sr.heights(near_,e[:,:2]); d=Z-e[J,2]; g=(d>-.02)&(d<2.); 
        if not g.any(): break
        P=e[J[g]]; V=t[1].astype(float).copy(); a,b=TT[...,:2].min(1),TT[...,:2].max(1); o=0
        for p,x in zip(P,d[g]):
            i=np.flatnonzero((a<=p[:2]).all(1)&(b>=p[:2]).all(1)); i=i[np.abs(TT[i,:,2].mean(1)-p[2])<6]; v=np.unique(t[5][i]); v=v[np.hypot(*(V[v,:2]/100-p[:2]).T)<9]; k=V[v,2]>(p[2]-.35)*100; V[v[k],2]=np.minimum(V[v[k],2],(p[2]-.35)*100); o+=1
        t[1]=V.astype("f4"); low+=o
    print("压低戳出路面的地形，处理点",low)
    # ---- 护栏脚下两片铺面之间露出下层的细缝：沿缝取两侧路面高度，补一条斜面 ----
    g=next(x for x in M["W_junction"].S if x[0]=="Asphalt"); up=np.sign(np.median(cb.face(g[1],g[5])[:,2]))
    def at(p,z0,r=.09):
        J,Z=sr.heights(RT[np.abs(RT[...,2].mean(1)-z0)<1.5],np.array([p])); return Z[np.abs(Z-z0)<.75].max() if len(Z) and (np.abs(Z-z0)<.75).any() else np.nan
    for x0,x1,ya,yb,zf in((-1231.4,-1228.2,-959.6,-958.05,lambda x:24.15+.137*(x+1230.8)),(-407.4,-398.,None,None,lambda x:39.5)):
        L=[]
        for x in np.arange(x0,x1+.01,.2):
            z=zf(x)
            if ya is not None: L.append((x,ya,z,yb,z)); continue
            Y=np.arange(207.5,211.5,.05); H=np.array([at((x,y),z) for y in Y]); n=np.flatnonzero(~np.isfinite(H)); n=n[(n>2)&(n<len(Y)-3)]
            if not len(n): break                                   # 缝到头了
            a,b=n.min()-1,n.max()+1
            if b-a>25 or not np.isfinite(H[a]*H[b]): continue
            L.append((x,Y[a]-.06,H[a],Y[b]+.06,H[b]))
        if ya is not None:                                         # 2 cm 细网格里没有落到下层的点：已经补过
            X,Y=np.meshgrid(np.arange(-1230.2,-1229.,.02),np.arange(-959.4,-958.5,.02)); J,Z=sr.heights(RT[np.abs(RT[...,2].mean(1)-24)<3],np.c_[X.ravel(),Y.ravel()]); h=np.full(X.size,-99.); np.maximum.at(h,J,Z); print("支路口漏点",int((h<23.9).sum()))
            if not (h<23.9).any(): continue
        if len(L)<2: continue
        A=np.array(L); V=np.vstack([A[:,[0,1,2]],A[:,[0,3,4]]])*100; m=len(A); k=np.arange(m-1); F=np.vstack([np.c_[k,k+1,k+m],np.c_[k+1,k+m+1,k+m]]); f=cb.face(V,F)[:,2]; b=np.sign(f)!=up; F[b]=F[b][:,::-1]; M["W_junction"].add("Asphalt",V,F); print("补细缝",A[0].round(2),A[-1].round(2),"宽",(A[:,3]-A[:,1]).max().round(2))
    # ---- 长在路面上的树与街具 ----
    w=np.arange(8)*np.pi/4
    for nm in("V_tree0","V_tree1","V_tree2","V_bush","H_stand0","H_stand1","H_stand2","H_stand3","H_stand4","H_stand5","F_bin","F_cabinet","F_lamp","F_pole","F_bike","F_scoot","F_planter"):
        B=I.get(nm)
        if B is None or not len(B): continue
        P=B[:,:3].astype(float)/100; Q=np.vstack([P[:,:2]]+[P[:,:2]+[.35*np.cos(a),.35*np.sin(a)] for a in w]); J,Z=sr.heights(RT,Q); k=J%len(P); g=(P[k,2]-Z<1.)&(P[k,2]-Z>-1.2); c=np.zeros((len(P),9),bool); c[k[g],J[g]//len(P)]=True; x=c.all(1)
        if x.any(): print(nm,"移出路面",int(x.sum()),P[x].round(0).tolist()[:7]); I[nm]=B[~x]
        if nm=="F_lamp" and x.any():
            b=open(D+"city_path.bin","rb").read(); n,=struct.unpack_from("<i",b,4); a=np.frombuffer(b,"<f4",n*3,12).reshape(-1,3); d=np.array([np.hypot(*(a[:,:2]/100-p[:2]).T).argmin() for p in P[x]]); a2=np.delete(a,d,0); open(D+"city_path.bin","wb").write(b[:4]+struct.pack("<i",len(a2))+b[8:12]+a2.tobytes()+b[12+12*n:])
    # ---- 拉索下锚点落在路口铺面、离地不足 4.5 m：锚点沿水平方向挪到最近的路缘外 ----
    from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    JT=np.vstack([M["W_junction"].tri()]).astype(float)/100; mv=0
    for nm in("W_bridge52","W_bridge53"):
        for s in M[nm].S:
            if s[0]!="Metal": continue
            V=s[1].astype(float)/100; id=np.unique(np.round(V*200).astype(int),axis=0,return_inverse=True)[1].ravel(); f=id[s[5]]; k=id.max()+1; l=connected_components(coo_matrix((np.ones(len(f)*2),(np.r_[f[:,0],f[:,1]],np.r_[f[:,1],f[:,2]])),(k,k)),False)[1][id]; W=s[1].copy()
            for c in np.unique(l):
                i=np.flatnonzero(l==c); lo=i[V[i,2]<V[i,2].min()+.6]; p=V[lo].mean(0); J,Z=sr.heights(JT,p[None,:2])
                if not len(J) or not(-1.5<p[2]-Z.max()<4.5): continue
                r=np.arange(.5,14,.25)[:,None]; a=np.arange(48)*np.pi/24; C=(p[None,None,:2]+r[...,None]*np.c_[np.cos(a),np.sin(a)][None]).reshape(-1,2); J,Z=sr.heights(RT,C); on=np.zeros(len(C),bool); on[J[np.abs(Z-p[2])<3]]=True; T=cKDTree(C[on]); fr=np.flatnonzero(~on); fr=fr[T.query(C[fr])[0]>.45]; e=C[fr[np.hypot(*(C[fr]-p[:2]).T).argmin()]]; W[lo,:2]+=((e-p[:2])*100).astype("f4"); mv+=1; print("拉索锚点",p.round(1),"→",e.round(1))
            s[1]=W
    print("挪动拉索",mv); cb.write_guards(D+"guards.bin",G2); open(D+"guards.bin","ab").write(b"SAGC"+np.array(keepc,"u1").tobytes()); cb.write_mesh(D+"city_mesh.bin",M); cb.write_inst(D+"city_inst.bin",I); cb.write_static(D,M)
if __name__=="__main__": main(sys.argv[1])
