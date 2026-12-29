"""全图可达路面上被楼体、平台侵入的位置（含不在路线上的支路）。用法 road_block.py Data目录 [-o 输出.json]
路面每 0.5 m 一格取点，离地 1 m 处向四周 12 个方向投线：第一面多半是楼体/站房的背面，说明该点在楼体里；另查楼前平台高出路面 5~100 cm。按路段网格与 6 m 邻域聚成处。"""
import sys,json; import numpy as np, citybin as cb, seal_road as sr, seal_audit as sa
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
def find(D,M=None,I=None):
    M=M or cb.read_mesh(D+"city_mesh.bin"); I=I if I is not None else cb.read_inst(D+"city_inst.bin"); P=[];nm=[]
    for k,m in M.items():
        if not sr.ROAD(k): continue
        T=m.tri(("Asphalt",)).astype(float)/100; n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); a=np.linalg.norm(n,axis=1)/2; g=n[:,2]>a; T,a=T[g],a[g]; c=np.maximum(1,np.ceil(a*8)).astype(int); i=np.repeat(np.arange(len(T)),c); r=np.random.default_rng(1).random((len(i),2)); r=np.where(r.sum(1)[:,None]>1,1-r,r); X=T[i,0]+r[:,:1]*(T[i,1]-T[i,0])+r[:,1:]*(T[i,2]-T[i,0]); _,u=np.unique(np.floor(X/[.5,.5,2]).astype(int),axis=0,return_index=True); P.append(X[u]); nm+=[k]*len(u)
    P=np.vstack(P); nm=np.array(nm); sc=sa.Scene(D,M,I); up=sc.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); top=np.minimum(up["tf"],up["tb"]); a_,_=sc.who(up); buried=(up["tb"]<up["tf"]-.01)&np.array([str(x)=="W_terrain" for x in a_])          # 头顶第一面是地形背面：埋在土里，不可达
    w=np.arange(12)*np.pi/6; H=np.c_[np.cos(w),np.sin(w),w*0]; n=len(P); q=sc.cast(2,np.c_[np.repeat(P+[0,0,1.],12,0),np.tile(H,(n,1))]); b=(q["tb"]<q["tf"]-.01); na,_=sc.who(q); s=np.array([str(x)[:2] in("S_","L_") for x in na]); ins=((b&s).reshape(n,12).sum(1)>=7)&~buried
    X=np.vstack([m.tri(("Paver","Concrete","Tile")) for k,m in M.items() if k[:2] in("S_","L_") and m.col]).astype(float)/100; f=-np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); X=X[f[:,2]>.7*np.linalg.norm(f,axis=1)+1e-9]; J,Z=sr.heights(X,P[:,:2]); e=Z-P[J,2]; plat=np.zeros(n); g=(e>.02)&(e<1.); np.maximum.at(plat,J[g],e[g]); plat[buried]=0
    Y=[m.tri(("Paver","Concrete")) for k,m in M.items() if k.startswith("W_seal_")]          # 已补人行道盖住的不算车道
    if Y: Y=np.vstack(Y).astype(float)/100; f=-np.cross(Y[:,1]-Y[:,0],Y[:,2]-Y[:,0]); Y=Y[f[:,2]>.7*np.linalg.norm(f,axis=1)+1e-9]; J,Z=sr.heights(Y,P[:,:2]); e=Z-P[J,2]; w=np.zeros(n,bool); w[J[(e>.05)&(e<.5)]]=True; ins&=~w; plat[w]=0
    R=[]
    for kind,m in(("楼体",ins),("平台",(plat>0)&~ins)):
        j=np.flatnonzero(m)
        if not len(j): continue
        pr=cKDTree(P[j]).query_pairs(3,output_type="ndarray"); c=connected_components(coo_matrix((np.ones(len(pr)),(pr[:,0],pr[:,1])),(len(j),len(j))),False)[1]
        for x in range(c.max()+1):
            y=j[c==x]
            if len(y)<4: continue
            v,ct=np.unique(nm[y],return_counts=True); o=[str(z) for z in np.unique(na.reshape(n,12)[y][(b&s).reshape(n,12)[y]])] if kind=="楼体" else []; R.append(dict(类=kind,路段=str(v[ct.argmax()]),面积=round(len(y)*.25,1),中心=P[y].mean(0).round(1).tolist(),范围=np.ptp(P[y,:2],axis=0).round(1).tolist(),物体=o[:4],平台高=round(float(plat[y].max()),2)))
    return sorted(R,key=lambda r:-r["面积"]),P,nm,ins,plat,buried,top
if __name__=="__main__":
    D=sys.argv[1].rstrip("/")+"/"; R,P,nm,ins,plat,bu,top=find(D); print("路面点",len(P),"埋在土里",int(bu.sum()),"楼体内",int(ins.sum()),"平台压路",int((plat>0).sum()),"处",len(R)); [print(*r.values()) for r in R]
    if "-o" in sys.argv: json.dump(R,open(sys.argv[sys.argv.index("-o")+1],"w"),ensure_ascii=False,indent=1)
