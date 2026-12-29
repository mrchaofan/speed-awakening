"""局部补洞：patch.py 数据目录。只对这次新加的三角形做射线审计，能从车道附近看到背面的补反向面。规则与 seal_city.back 完全相同，只是把范围收到改动处。
视点只取离改动 250 m 以内的；没有新增三角形时直接退出。"""
import sys,json,time; from pathlib import Path
H=Path(__file__).resolve().parent; sys.path[:0]=[str(H),str(H.parent/"scripts")]
import numpy as np, citybin as cb, seal_city as sc, seal_audit as sa, merge as mg
from scipy.spatial import cKDTree
def main(D,rounds=4):
    t=time.time(); D=D.rstrip("/")+"/"; rep=json.load(open(D+"../changed.json")); new=np.load(D+"../newtri.npy",allow_pickle=True).item()
    if not new: print("没有新增三角形，不用补洞"); return
    M,I=cb.read_mesh(D+"city_mesh.bin"),cb.read_inst(D+"city_inst.bin"); n0={k:sum(len(s[5]) for s in m.S) for k,m in M.items()}; P=np.load(D+"../newpos.npy"); kt=cKDTree(P); v0,l0=sa.views,sa.leaks
    def views(M,cell=4.,seed=7): V=v0(M,cell,seed); return V[kt.query(V*[1,1,1],distance_upper_bound=250)[0]<250]
    own={(k,mt):np.isin(mg.tris(q,True),new[k]) for k in new if k in M for q in M[k].S for mt in[q[0]]}
    def leaks(*a,**k):
        d=l0(*a,**k); K=d["keep"]
        for i in np.flatnonzero(K):
            o=own.get((d["nm"][i],d["mt"][i])); K[i]=o is not None and 0<=d["loc"][i]<len(o) and o[d["loc"][i]]
        return d
    sa.views,sa.leaks=views,leaks; S,_,n=sc.back(M,I,D,rounds=rounds); M.update(S.d); ch=[k for k,m in M.items() if sum(len(s[5]) for s in m.S)!=n0.get(k,0)]
    if n: cb.write_mesh(D+"city_mesh.bin",M); cb.write_static(D,M)
    rep["动过的网格"]=sorted({*rep["动过的网格"],*ch}); rep["补洞"]=n; json.dump(rep,open(D+"../changed.json","w"),ensure_ascii=False,indent=1); print("补反向面",n,"涉及网格",len(ch),"用时 %.0fs"%(time.time()-t))
if __name__=="__main__": main(sys.argv[1])
