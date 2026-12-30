"""路面上方净空：road_clip.py 数据目录。在 plinth.py 之后、road_marks.py 之前跑。
封闭实体与地形伸进路面的部分压到路面以下 25 cm（埋在桥板里），边线外 5~17 cm 过渡，过渡段藏在护墙墙体里：只移动顶点，物体保持封闭。
灯带、隐藏碰撞这类单片沿护墙中线裁掉。只动伸进来的那一块，其余三角形原样保留。"""
import sys,os,shapely.affinity; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, shapely, citybin as cb, road_walls as rw, seal_road as sr
from fast_heights import heights
from fast_over import over
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
def piers(M,T):
    """跨路门架的立柱：离修圆后的路边不足 20 cm 的往外挪到够（横梁两端各多出 80 cm，挪动量在梁宽以内）"""
    n=0
    for s in M["L_portal"].S if "L_portal" in M else []:
        V,F=s[1].astype(float)/100,s[5]; _,g,iv=np.unique(np.round(V,2),axis=0,return_index=True,return_inverse=True); iv=iv.ravel(); f=iv[F]; lab=connected_components(coo_matrix((np.ones(2*len(f)),(np.r_[f[:,0],f[:,1]],np.r_[f[:,1],f[:,2]])),(len(g),)*2),False)[1][iv]
        for c in range(lab.max()+1):
            v=np.flatnonzero(lab==c); p=V[v]
            if np.ptp(p[:,2])<3 or np.ptp(p[:,:2],axis=0).max()>2.2: continue                    # 横梁
            h=shapely.convex_hull(shapely.multipoints(p[:,:2])); m=p[:,:2].mean(0); t=T[(abs(T[:,:,:2].mean(1)-m).max(1)<12)&(T[:,:,2].min(1)<p[:,2].max()-1)&(T[:,:,2].max(1)>p[:,2].min())]
            if not len(t): continue
            U=shapely.union_all(shapely.polygons(t[:,:,:2]))
            if U.distance(h)>=.2: continue
            for r in np.arange(.05,1.01,.05):
                w=[(U.distance(shapely.affinity.translate(h,r*np.cos(a),r*np.sin(a))),a) for a in np.arange(0,2*np.pi,np.pi/12)]; b=max(w)
                if b[0]>=.2: break
            assert b[0]>=.2,("立柱挪不开",m,b); s[1]=s[1].copy(); s[1][v,:2]+=(100*r*np.array([np.cos(b[1]),np.sin(b[1])])).astype(s[1].dtype); n+=1; print("  立柱外移",m.round(1).tolist(),"%.2f m"%r)
    return n
def tag(P):
    """按位置给顶点编号（毫米取整后散列），新旧顶点通用"""
    q=np.round(P*1000).astype(np.int64); h=q[...,0]*np.int64(73856093)+q[...,1]*np.int64(1900813139947)+q[...,2]*np.int64(83492791000003); h^=h>>29; return h*np.int64(-7046029254386353131)
def ekey(P): h=tag(P); g=np.roll(h,-1,1); return h*g+(h^g)
def refine(P,A,S,hit,pick):
    """pick 从 hit 里挑要切的三角形，切平面上最长的边；共用这条边的三角形一起切开，不留裂缝。P 角点 n×3×3，A 角点属性 n×3×m，S 段号"""
    flat=lambda P:np.hypot(*(P-np.roll(P,-1,1))[...,:2].transpose(2,0,1))
    for _ in range(80):
        k=np.flatnonzero(hit); k=k[pick(P[k],flat(P[k]).max(1))]
        if not len(k): return P,A,S,hit
        cut=np.unique(ekey(P[k])[np.arange(len(k)),flat(P[k]).argmax(1)])
        while True:                                                 # 一个三角形上有几条要切的边就依次切几次
            m=np.isin(ekey(P),cut); t=np.flatnonzero(m.any(1))
            if not len(t): break
            o=(np.where(m[t],flat(P[t]),-1).argmax(1)[:,None]+np.arange(3))%3; q,a=[np.take_along_axis(x[t],o[...,None],1) for x in(P,A)]; mp,ma=(q[:,0]+q[:,1])/2,(a[:,0]+a[:,1])/2; new=lambda x,y,z:np.stack([x,y,z],1); keep=np.ones(len(P),bool); keep[t]=False
            P=np.concatenate([P[keep],new(q[:,0],mp,q[:,2]),new(mp,q[:,1],q[:,2])]); A=np.concatenate([A[keep],new(a[:,0],ma,a[:,2]),new(ma,a[:,1],a[:,2])]); S=np.r_[S[keep],S[t],S[t]]; hit=np.r_[hit[keep],hit[t],hit[t]]
    raise SystemExit("细分没有收敛")
def press(m,H,T,B,bt,lo=.05,hi=.17,down=.25,top=3.5):
    """把一个物体伸进路面的部分压下去。H 为各段里伸进路面的三角形"""
    P=np.concatenate([s[1][s[5]] for s in m.S]).astype(float)/100; A=np.concatenate([np.concatenate([s[k][s[5]].astype(float) for k in(2,3,4)],2) for s in m.S]); S=np.repeat(np.arange(len(m.S)),[len(s[5]) for s in m.S]); hit=np.concatenate(H); h=tag(P)
    for _ in range(2): hit=np.isin(h,h[hit]).any(1)      # 连着的面一起处理：高出路面 2.2 m 以上的顶面也要跟着下去
    box=lambda q:shapely.box(*(q[...,:2].min(1)-.01).T,*(q[...,:2].max(1)+.01).T); near=np.zeros(len(P),bool); near[np.unique(shapely.STRtree(box(P)).query(box(P[hit]))[1])]=True; bz=B[:,:,2]
    rest,P,A,S,hit=(P[~near],A[~near],S[~near]),P[near],A[near],S[near],hit[near]
    def pick(P,L):
        o=np.zeros(len(P),bool); k=np.flatnonzero(L>.12); g=shapely.convex_hull(shapely.multipoints(P[k,:,:2].reshape(-1,2),indices=np.repeat(np.arange(len(k)),3))); a,b=bt.query(g,predicate="dwithin",distance=hi); z=P[k[a],:,2]; x=(z.min(1)-bz[b].max(1)<top+.05)&(z.max(1)-bz[b].min(1)>-.3); o[k[a[x]]]=True
        k=np.flatnonzero(~o&(L>2.)); J,Z=heights(T,P[k].mean(1)[:,:2]); d=P[k[J]].mean(1)[:,2]-Z; o[k[J[(d>-.3)&(d<top)]]]=True; return o
    P,A,S,hit=refine(P,A,S,hit,pick); h=tag(P); mv=np.isin(h,np.unique(h[hit])); V=P[mv]
    if m.name.startswith("W_wall"):                                  # 立着的挡墙：往下压会切出缺口，整面水平往路外挪到边线外 17 cm，上下各点挪动相同
        g=T[(abs(T.mean(1)[:,None,:2]-V[::max(1,len(V)//400)][None,:,:2]).max(2)<6).any(1)&(T[:,:,2].min(1)<V[:,2].max())&(T[:,:,2].max(1)>V[:,2].min())]; U=shapely.union_all(shapely.polygons(g[:,:,:2]),grid_size=.001); q=shapely.points(V[:,:2]); e=shapely.distance(q,U); j=np.flatnonzero(e<hi); b=shapely.get_coordinates(shapely.shortest_line(U.boundary,q[j])).reshape(-1,2,2); d=(b[:,1]-b[:,0])*np.where(e[j]>0,1,-1)[:,None]; l=np.linalg.norm(d,axis=1); ok=l>1e-4; V[j[ok],:2]=b[ok,0]+d[ok]/l[ok][:,None]*hi; print("  挡墙外移",m.name,"最多 %.2f m"%np.where(e[j]>0,hi-l,hi+l).max()); n=len(j); P=P.copy(); P[mv]=V
    else: n=drop(P,mv,V,T,B,bt,lo,hi,down,top)
    P,A,S=[np.concatenate([x,y]) for x,y in zip(rest,(P,A,S))]; out=[]
    for i,s in enumerate(m.S):
        k=S==i; q=np.hstack([P[k].reshape(-1,3)*100,A[k].reshape(-1,A.shape[2])]); u,iv=np.unique(np.round(q,3),axis=0,return_inverse=True); f=iv.reshape(-1,3).astype("i4"); f=f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,0]!=f[:,2])]; out.append([s[0],u[:,:3].astype("f4"),u[:,3:6].astype("f4"),u[:,6:8].astype("f4"),u[:,8:12].round().astype("u1"),f])
    m.S=out; return n
def drop(P,mv,V,T,B,bt,lo,hi,down,top):
    """路面以上的点压到路面以下 down，边线外 lo~hi 渐变；直接改 P"""
    z=V[:,2].copy(); J,Z=heights(T,V[:,:2]); d=V[J,2]-Z; k=(d>-down)&(d<top); np.minimum.at(z,J[k],Z[k]-down)
    a,b=bt.query(shapely.points(V[:,:2]),predicate="dwithin",distance=hi); e=shapely.distance(shapely.points(V[a,:2]),bt.geometries[b]); w=B[b,1]-B[b,0]; u=np.clip(((V[a,:2]-B[b,0,:2])*w[:,:2]).sum(1)/np.maximum((w[:,:2]**2).sum(1),1e-12),0,1); zb=B[b,0,2]+u*w[:,2]; d=V[a,2]-zb; k=(d>-down)&(d<top); np.minimum.at(z,a[k],(zb-down+np.maximum(e-lo,0)/(hi-lo)*(top+down))[k]); n=int((z<V[:,2]-1e-4).sum()); V[:,2]=z; P[mv]=V; return n
def main(D):
    D=D.rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); T,X,nx=rw.boundary(M); T=T.astype(float); B=np.array([(X[a],X[b]) for a,L in nx.items() for b in L]); bt=shapely.STRtree(shapely.linestrings(B[:,:,:2])); R={}; piers(M,T)
    def gone(P):
        """这些点是否在路面净空里（含边线外 17 cm）"""
        o=np.zeros(len(P),bool); J,Z=heights(T,P[:,:2]); d=P[J,2]-Z; o[J[(d>-.02)&(d<2.2)]]=True; a,b=bt.query(shapely.points(P[:,:2]),predicate="dwithin",distance=.17); e=P[a,2]-B[b,:,2].mean(1); o[a[(e>-.02)&(e<2.2)]]=True; return o
    lo,hi=X.min(0),X.max(0)
    skip=lambda k:k[:2] not in("W_","S_","L_","C_") or k.startswith(("W_mark","W_road","W_junction","C_drive","C_W_","C_S_","C_L_","W_guard","W_deck","W_wing","W_led","W_water","W_close","W_bridge","L_","C_close"))
    todo=[(k,s) for k,m in M.items() if not skip(k) for s in m.S if len(s[5])]; n0=np.cumsum([0]+[len(s[5]) for _,s in todo]); H=np.zeros(n0[-1],bool); H[over(T,np.concatenate([s[1][s[5]].astype(float)/100 for _,s in todo]),B,.04,.1,0.,2.)[0]]=True; H={id(s):H[a:b] for (_,s),a,b in zip(todo,n0,n0[1:])}      # 每 10 cm 取一点；全部网格一次查完，不必每个网格重建一遍路面索引
    Q={}
    for k,m in M.items():                                            # 实体与地形：压低
        if skip(k) or k.startswith(("C_","W_trim")) or not any(H[id(s)].any() for s in m.S if len(s[5])): continue
        m.S=[s for s in m.S if len(s[5])]; h=[H[id(s)] for s in m.S]; n=sum(len(s[5]) for s in m.S); Q[k]=(int(sum(x.sum() for x in h)),press(m,h,T,B,bt),sum(len(s[5]) for s in m.S)-n)
    print("压到路面以下的物体（伸进路面的三角, 压低的角点, 多出的三角）",Q)
    for k,m in list(M.items()):                                      # 单片：裁掉
        if skip(k) or not k.startswith(("C_","W_trim")): continue
        for s in m.S:
            C=s[1][s[5]].astype(float)/100
            if not len(C): continue
            hit=H[id(s)]; i=np.flatnonzero(hit)
            if not len(i): continue
            c=C[i]; W=np.tile(np.eye(3),(len(i),1,1)); src=i.copy(); keep=[]; ks=[]
            for it in range(12):
                q=np.einsum("nvk,nkd->nvd",W,C[src]); P=np.concatenate([q,q.mean(1)[:,None],(q+np.roll(q,-1,1))/2],1); g=gone(P.reshape(-1,3)).reshape(-1,7); size=np.linalg.norm(q-np.roll(q,-1,1),axis=2).max(1); allin=g.all(1); small=size<.12; r=size/1.7; far=np.ones(len(q),bool); a,b=bt.query(shapely.points(q.mean(1)[:,:2]),predicate="dwithin",distance=float(r.max())+.2); z=shapely.distance(shapely.points(q[a].mean(1)[:,:2]),bt.geometries[b])<r[a]+.18; far[a[z]]=False
                out=~g.any(1)&(far|small); keep.append(W[out]); ks.append(src[out]); go=~out&~(allin&(far|small))&~(small&g.any(1)); W,src=W[go],src[go]
                if not len(W): break
                h=(W+np.roll(W,-1,1))/2; W=np.concatenate([np.stack([W[:,0],h[:,0],h[:,2]],1),np.stack([h[:,0],W[:,1],h[:,1]],1),np.stack([h[:,2],h[:,1],W[:,2]],1),h]); src=np.tile(src,4)
            W=np.concatenate(keep); src=np.concatenate(ks); F=s[5]; o=len(s[1]); at=[np.einsum("nvk,nkd->nvd",W,x[F[src]].astype(float)).reshape(-1,x.shape[1]) for x in s[1:5]]; u,iv=np.unique(np.round(np.hstack(at),3),axis=0,return_inverse=True) if len(W) else (np.zeros((0,12)),np.zeros(0,int)); c=np.cumsum([0]+[x.shape[1] for x in s[1:5]]); F2=np.vstack([F[~hit],iv.reshape(-1,3)+o]).astype("i4")
            for n in range(4): y=u[:,c[n]:c[n+1]]; s[n+1]=np.vstack([s[n+1],(y.round() if n==3 else y).astype(s[n+1].dtype)])
            v,iv=np.unique(F2,return_inverse=True); s[5]=iv.reshape(-1,3).astype("i4")
            for n in range(1,5): s[n]=s[n][v]
            R[k]=R.get(k,0)+len(i)
        m.S=[s for s in m.S if len(s[5])]
        if not m.S: del M[k]
    cb.write_mesh(D+"city_mesh.bin",M); cb.write_static(D,M); print("裁掉伸进路面的部分：网格",len(R),"三角",sum(R.values()),dict(sorted(R.items(),key=lambda x:-x[1])[:25]))
if __name__=="__main__": main(sys.argv[1])
