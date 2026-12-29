"""两份成品对比：compare.py 甲目录 乙目录。逐网格比三角形（只看位置）与面积、逐实例比，列出差在哪、差多少。"""
import sys,collections; from pathlib import Path
H=Path(__file__).resolve().parent; sys.path[:0]=[str(H),str(H.parent/"scripts")]
import numpy as np, citybin as cb, merge as mg
from scipy.spatial import cKDTree
def main(a,b):
    a,b=a.rstrip("/")+"/",b.rstrip("/")+"/"; A,B=cb.read_mesh(a+"city_mesh.bin"),cb.read_mesh(b+"city_mesh.bin"); area=lambda m:sum(float(np.linalg.norm(np.cross(q[1][q[5][:,1]]-q[1][q[5][:,0]],q[1][q[5][:,2]]-q[1][q[5][:,0]]).astype(float),axis=1).sum()/2e4) for q in m.S)
    print("网格数",len(A),len(B),"只在甲",[k for k in A if k not in B][:20],"只在乙",[k for k in B if k not in A][:20]); fam=collections.defaultdict(lambda:[0,0,0,0,0.]); same=0; bad=[]
    for k in A:
        if k not in B: continue
        if mg.same(A[k],B[k]): same+=1; continue
        x,y=[np.concatenate([mg.tris(q,True) for q in m.S]) if m.S else np.zeros(0,"V8") for m in(A[k],B[k])]; p,q=int(mg.minus(x,y).sum()),int(mg.minus(y,x).sum()); d=area(A[k])-area(B[k]); f=fam[k.split("_")[0]+"_"+"".join(c for c in k.split("_")[1] if not c.isdigit())]; f[0]+=1; f[1]+=len(y); f[2]+=p; f[3]+=q; f[4]+=d; bad.append((abs(d),k,p,q,round(d,2),A[k].col==B[k].col))
    print("逐字节相同的网格",same); [print("  %-12s 网格 %d 三角形 %d 甲多 %d 乙多 %d 面积差 %.1f m²"%(k,*v)) for k,v in sorted(fam.items())]; print("面积差最大",[x[1:] for x in sorted(bad,reverse=True)[:8]])
    I,J=cb.read_inst(a+"city_inst.bin"),cb.read_inst(b+"city_inst.bin"); n=m=0
    for k in dict.fromkeys([*I,*J]):
        x,y=I.get(k,np.zeros((0,11),"f4")),J.get(k,np.zeros((0,11),"f4")); p,q=x[mg.minus(mg.key(x),mg.key(y))],y[mg.minus(mg.key(y),mg.key(x))]; n+=len(y)
        if len(p) or len(q): d=cKDTree(q[:,:3]).query(p[:,:3])[0]/100 if len(p) and len(q) else np.zeros(0); m+=max(len(p),len(q)); print("  实例",k,len(x),len(y),"不同",len(p),len(q),"位置差中位 %.3f 最大 %.2f m"%(np.median(d),d.max()) if len(d) else "")
    print("实例",n,"不同",m)
    for f in("guards.bin","props.bin","city_path.bin","city_move.bin","map.bin","roadnet.bin","zones.bin","spots.txt",*[f"route{i}.bin" for i in(1,3,7,9,10)]): print("  ",f,"相同" if open(a+f,"rb").read()==open(b+f,"rb").read() else "不同")
if __name__=="__main__": main(*sys.argv[1:3])
