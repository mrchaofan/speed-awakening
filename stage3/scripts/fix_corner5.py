"""支路 5 弯内侧护栏脚（-407,210）约 7 cm 的起伏：路边往支路 19 下去的斜边把锯齿三角带进了路面。
只改碰撞块 C_drive_*：用周围好路面拟合二次面，圆内顶点落到面上，边缘渐变；画面不动（抬画面会在护栏脚裂出缝）。
在 cut_roads.py cut 之后跑，用法 fix_corner5.py 数据目录 [-n 只统计]。重跑结果不变。"""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, citybin as cb; from scipy.spatial import cKDTree; np.seterr(all='ignore')
D=sys.argv[1].rstrip("/")+"/"; C=np.array([-40735.,21000.]); R0,R1=170.,300.; Z0=3960.
M=cb.read_mesh(D+"city_mesh.bin"); K=[k for k in M if k.startswith(("W_road5_t","C_drive_")) or k=="W_road5"]
near=lambda V,r:(np.hypot(*(V[:,:2]-C).T)<r)&(abs(V[:,2]-Z0)<45)
P=np.vstack([V[near(V,700)] for k in K if k.startswith("W_road5") for m,V,*_ in M[k].S]).astype(float); tr=cKDTree(P); P=np.unique(P.round(1),axis=0); d=np.hypot(*(P[:,:2]-C).T)
B=lambda X:(lambda u,v:np.c_[np.ones(len(u)),u,v,u*u,u*v,v*v])(*((X[:,:2]-C).T/300)); F=P[d>120]; w=np.ones(len(F))
for _ in range(30): c=np.linalg.lstsq(B(F)*w[:,None],F[:,2]*w,rcond=None)[0]; e=F[:,2]-B(F)@c; w=1/np.maximum(abs(e),.4)**.5
print("路面点",len(P),"圆内",(d<R0).sum(),"拟合残差中位 %.1f 95%% %.1f cm"%(np.median(abs(e)),np.percentile(abs(e),95)))
for k in [k for k in K if k.startswith('C_')]:
    for s in M[k].S:
        V=s[1]; i=np.flatnonzero(near(V,R1)); i=i[tr.query(V[i])[0]<.2] if len(i) else i   # 碰撞块里还有支路 19 的面，只动与支路 5 重合的顶点
        if not len(i): continue
        q=V[i].astype(float); r=np.hypot(*(q[:,:2]-C).T); t=np.clip((R1-r)/(R1-R0),0,1); t=t*t*(3-2*t); dz=(B(q)@c-q[:,2])*t; print(k,s[0],len(i),"改动 %.1f…%.1f cm"%(dz.min(),dz.max())); s[1]=V.copy(); s[1][i,2]+=dz
if "-n" not in sys.argv: cb.write_mesh(D+"city_mesh.bin",M); print("已写")
