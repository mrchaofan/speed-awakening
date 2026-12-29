"""车流线贴到最终路面：每个点取上下 1.6 m 内最近的一层碰撞路面。只动车辆路线，行人路线和里程条目不碰。
road_surf / road_walls 里的“跟着动”把超过 25 cm 的升降当异常丢掉（护栏、摆设需要这样），车流线因此会留在旧高度，所以在路面全部定型后再贴一次。
在 split_col.py 之后跑。用法 drape_moves.py 数据目录 [-n 只算不写]。贴完仍差 1 cm 以上就报错退出。"""
import sys,os,struct; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_road as sr
def cars(tail,nt):
    o=0; S=set()
    for _ in range(nt):
        k=tail[o:o+48].split(b"\0")[0].decode(); n,=struct.unpack_from("<i",tail,o+48); o+=52
        if k.startswith("T_"): S|={struct.unpack_from("<i",tail,o+24*i)[0] for i in range(n)}
        o+=24*n
    return sorted(S)
def road(D):
    M=cb.read_mesh(D+"city_mesh.bin"); T=np.concatenate([m.tri() for k,m in M.items() if k.startswith("C_drive")]).astype(float)/100; n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); return T[n[:,2]>.5*np.linalg.norm(n,axis=1)+1e-9]
def gap(T,P,lim=1.6):
    """路面高 - 点高，取最近一层；没有路面为 nan"""
    I,Z=sr.heights(T,P[:,:2]); d=Z-P[I,2]; k=abs(d)<lim; i,d=I[k],d[k]; j=np.argsort(-abs(d)); o=np.full(len(P),np.nan); o[i[j]]=d[j]; return o
if __name__=="__main__":
    D=sys.argv[1].rstrip("/")+"/"; L,t,nt=cb.read_move(D+"city_move.bin"); T=road(D); C=cars(t,nt); P=np.vstack([L[i] for i in C]).astype(float)/100; g=gap(T,P); m=np.nan_to_num(g)
    print("车流线 %d 条 %d 点，离路面超过 5 cm 的点 %d，最大 %.1f cm，下面没有路面 %d 点（保持原高度）"%(len(C),len(P),(abs(m)>.05).sum(),abs(m).max()*100,np.isnan(g).sum()))
    o=0
    for i in C: q=L[i].astype(float); q[:,2]+=100*m[o:o+len(q)]; o+=len(q); L[i]=q.astype("f4")
    r=np.nan_to_num(gap(T,np.vstack([L[i] for i in C]).astype(float)/100)); print("贴完最大 %.2f cm"%(abs(r).max()*100))
    if abs(r).max()>.01: sys.exit("车流线没贴到路面")
    if "-n" not in sys.argv: cb.write_move(D+"city_move.bin",L,t,nt)
