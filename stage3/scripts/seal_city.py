"""路面、护墙做好之后的贴合：seal_city.py 输入Data目录 输出Data目录（可相同）。只移动顶点和路线，不加面、不翻面；物体各自在生成处封闭（closed_check.py 验证）。
1. 路线高程贴到新路面；车站楼前那段标线与车流线按收窄后的路宽收拢。
2. 地形里法线与朝向差太多、会拉出条纹的三角形改用自身法线。
3. 楼前平台压在可达路面上的部分收到路面以下；人、车、街具随之落地。"""
import sys,os,shutil,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_road as sr, seal_shape as sh
from scipy.spatial import cKDTree
def tuck(D,M,T,I):
    """楼前平台铺面压在可达路面上（高出 2~40 cm，含支路）的地方：局部细分，把压在路面上的部分收到路面以下 3 cm"""
    import road_block; _,Q,_,_,pl,_,_=road_block.find(D,M,I); R={}; P=Q[(pl>.0)&(pl<.42)]
    if not len(P): return R
    h=P[:,2]
    for nm,m in M.items():
        if nm[:2]!="S_" or not m.col: continue
        X=m.tri(("Paver",)).astype(float)/100
        if not len(X): continue
        I,Z=sr.heights(X,P[:,:2]); e=Z-h[I]; I=I[(e>.02)&(e<.42)]
        if not len(I): continue
        kt=cKDTree(P[I]); lo,hi=(P[I].min(0)-8)*100,(P[I].max(0)+8)*100
        for q in m.S:
            if q[0] not in("Paver","Concrete"): continue
            X=q[1][q[5]]; j=np.flatnonzero((X.max(1)>lo).all(1)&(X.min(1)<hi).all(1))
            if not len(j): continue
            use,fi=np.unique(q[5][j],return_inverse=True); V,N,U,C=[q[x][use].astype("f8") for x in(1,2,3,4)]; V,N,U,C,F=sr.refine(V,N,U,C,fi.reshape(-1,3),lambda Y:kt.query(Y/100)[0]<6,.4)
            i,z=sr.heights(sr.near(T,V[:,:2]/100,1),V[:,:2]/100); e=V[i,2]/100-z; w=(e>-.03)&(e<.42)&(kt.query(V[i]/100)[0]<6); V[i[w],2]=np.minimum(V[i[w],2],(z[w]-.03)*100); o=len(q[1]); keep=np.ones(len(q[5]),bool); keep[j]=False
            q[1]=np.vstack([q[1],V.astype("f4")]); q[2]=np.vstack([q[2],N.astype("f4")]); q[3]=np.vstack([q[3],U.astype("f4")]); q[4]=np.vstack([q[4],C.round().astype("u1")]); q[5]=np.vstack([q[5][keep],(F+o).astype("i4")]); R[nm]=R.get(nm,0)+int(w.sum())
    return R
def main(D,O,keep=""):
    t=time.time(); D,O=[x.rstrip("/")+"/" for x in(D,O)]; M=cb.read_mesh(D+"city_mesh.bin")
    os.makedirs(O,exist_ok=True)
    if os.path.realpath(D)!=os.path.realpath(O): [shutil.copy2(D+f,O+f) for f in os.listdir(D) if f!="city_mesh.bin"]
    n0={k:sum(len(s[5]) for s in m.S) for k,m in M.items()}; I=cb.read_inst(D+"city_inst.bin"); base={k:(m.col,[tuple(id(x) for x in q[1:]) for q in m.S]) for k,m in M.items()}; r0=sr.report(D,M); sr.REST.update(G=cb.read_guards(D+"guards.bin"),mv=cb.read_move(D+"city_move.bin"),path=open(D+"city_path.bin","rb").read()); T=sr.road_tris(M); print("车站楼前收窄",sh.pinch(M,None,T,sr.REST["mv"][0])); print("条纹地面改法线",sh.renormal(M))
    sr.save_rest(O)
    dr=sr.fit_routes(D,O,M); print('平台收到路面下的顶点',tuck(O,M,sr.road_tris(M),I)); print('改走 Nanite 的网格',len(sh.nanite(M,n0))); print('收尾落地',sh.settle(D,O,M,I)); cb.write_mesh(O+"city_mesh.bin",M); cb.write_inst(O+"city_inst.bin",I); r1=sr.report(O,M,T)
    mod=[k for k,m in M.items() if k not in base or base[k][1]!=[tuple(id(x) for x in q[1:]) for q in m.S]]; open(O+"seal_改动网格.txt","w").write("\n".join(mod)); print("路线高程最大改动 m",dr); [print("路线",r,"前",r0[r],"\n       后",r1[r]) for r in r0]; print("改动网格",len(mod),"用时 %.0fs"%(time.time()-t)); return 0
if __name__=="__main__": sys.exit(main(*sys.argv[1:4]))
