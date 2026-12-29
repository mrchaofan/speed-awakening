"""局部落座：local.py 数据目录。在 merge / patch 之后跑：路线高程贴到新路面；只把改动处 40 m 内的车辆、街具重新落座，别处一件不动。"""
import sys,json,time,shutil,subprocess; from pathlib import Path
H=Path(__file__).resolve().parent; S=H.parent/"scripts"; sys.path[:0]=[str(S)]
import numpy as np, citybin as cb, seal_road as sr
from scipy.spatial import cKDTree
def main(D):
    t=time.time(); D=Path(D); rep=json.load(open(D/"../changed.json"))
    if rep["路线变了"] or any(k.startswith(("W_road","W_junction")) for k in rep["动过的网格"]): print("路线高程最大改动 m",sr.fit_routes(str(D)+"/",str(D)+"/",cb.read_mesh(str(D/"city_mesh.bin"))))
    P=np.load(D/"../changed.npy")
    if not rep["重新落座"] or not len(P): print("没有要落座的，用时 %.0fs"%(time.time()-t)); return
    I=cb.read_inst(str(D/"city_inst.bin")); kt=cKDTree(P[:,:2]); near={k:kt.query(A[:,:2]/100,distance_upper_bound=40)[0]<40 for k,A in I.items()}; Q=D.parent/"near"; shutil.rmtree(Q,ignore_errors=True); subprocess.run(["cp","-Rc",str(D),str(Q)],check=True); cb.write_inst(str(Q/"city_inst.bin"),{k:A[near[k]] for k,A in I.items() if near[k].any()}); print("改动处附近的实例",sum(int(v.sum()) for v in near.values()),"/",sum(len(v) for v in near.values()))
    for n in("settle_cars","settle_props"): subprocess.run([sys.executable,"-W","ignore",str(S/f"{n}.py"),str(Q)],check=True)
    J=cb.read_inst(str(Q/"city_inst.bin")); R={}
    for k in dict.fromkeys([*I,*J]):
        a=I[k][~near[k]] if k in I else np.zeros((0,11),"f4"); b=J.get(k,np.zeros((0,11),"f4")); q=np.vstack([a,b])
        if len(q): R[k]=I[k] if k in I and len(b)==near[k].sum() and np.array_equal(b,I[k][near[k]]) else q
    for f in Q.iterdir():                                                # 落座时可能补了垫块等网格
        if f.name=="city_mesh.bin" and f.stat().st_mtime>t: shutil.copy2(f,D/f.name)
    cb.write_inst(str(D/"city_inst.bin"),R); shutil.rmtree(Q); print("用时 %.0fs"%(time.time()-t))
if __name__=="__main__": main(sys.argv[1])
