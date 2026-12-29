"""路面上方净空：road_clip.py 数据目录。在 plinth.py 之后、road_marks.py 之前跑。
地形、人行道、平台、旧补片里伸进路面的部分沿护墙中线裁掉（边线外 17 cm，断口藏在墙体里），只裁伸进来的那一块，其余三角形原样保留。"""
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
def main(D):
    D=D.rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); T,X,nx=rw.boundary(M); T=T.astype(float); B=np.array([(X[a],X[b]) for a,L in nx.items() for b in L]); bt=shapely.STRtree(shapely.linestrings(B[:,:,:2])); R={}; piers(M,T)
    def gone(P):
        """这些点是否在路面净空里（含边线外 17 cm）"""
        o=np.zeros(len(P),bool); J,Z=heights(T,P[:,:2]); d=P[J,2]-Z; o[J[(d>-.02)&(d<2.2)]]=True; a,b=bt.query(shapely.points(P[:,:2]),predicate="dwithin",distance=.17); e=P[a,2]-B[b,:,2].mean(1); o[a[(e>-.02)&(e<2.2)]]=True; return o
    lo,hi=X.min(0),X.max(0)
    for k,m in list(M.items()):
        if k[:2] not in("W_","S_","L_","C_") or k.startswith(("W_mark","W_road","W_junction","C_drive","C_W_","C_S_","C_L_","W_guard","W_deck","W_led","W_water","W_close","W_bridge","L_","C_close")): continue
        for s in m.S:
            C=s[1][s[5]].astype(float)/100
            if not len(C): continue
            hit=np.zeros(len(C),bool); hit[over(T,C,B,.04,.1,0.,2.)[0]]=True          # 每 10 cm 取一点
            i=np.flatnonzero(hit)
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
