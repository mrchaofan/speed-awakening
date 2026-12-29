"""停放车辆落地：settle_cars.py 数据目录 [-n 只算不写] [-m 只量不改]。在 close_city.py 之后运行，可重复执行，结果确定。
只改 city_inst.bin 里 T_car_* 的位置、高度、朝向、俯仰；数量、车型、颜色和其他实例逐字节不变。
原地能放平的只调高度和俯仰；放不平或压着别的东西的，就近挪到四轮与车身轮廓都在铺装内的位置。
实例没有侧倾（引擎按 FRotator(俯仰,朝向,0) 读），所以沿车身方向贴坡，横坡由选点限制。
轮位用 physics.txt 里各车型的真实轴距、轮距。单位米，x、y 朝北、z 向上，角度为逆时针弧度。"""
import sys,collections
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0,str(Path(__file__).parent)); import make_spots as ms, citybin as cb
HL,HW=2.42,.98; PAVE=(2,3,5)                                       # 车位盒半长半宽；可停的面：人行道、广场、楼前铺装
TOL=.03; REACH=(12,25,50,100,200,400)                                    # 四轮允许误差；逐圈放大的搜索半径
def ang(a): return (a+np.pi)%(2*np.pi)-np.pi
class Lot:
    def __init__(s,D):
        s.D=D; s.C=C=ms.City(D); s.I=cb.read_inst(D/"city_inst.bin"); s.keys=[k for k in s.I if k.startswith("T_car_")]
        W=collections.defaultdict(dict)
        for l in open(D/"physics.txt",encoding="utf-8"):
            t=l.split()
            if len(t)>3 and t[1] in("wheelF","wheelR"): W[t[0]][t[1]]=(float(t[2]),float(t[3]))
        W["taxi"]=W["santana"]; s.W={k:np.array([(W[k[6:]][q][0],e*W[k[6:]][q][1]) for q in("wheelF","wheelR") for e in(1,-1)]) for k in s.keys}
        s.id=[(k,i) for k in s.keys for i in range(len(s.I[k]))]; A=np.vstack([s.I[k] for k in s.keys]).astype(float); s.P=np.c_[A[:,0]/100,-A[:,1]/100,A[:,2]/100,np.radians(-A[:,3]),np.radians(A[:,4])]; s.w=np.array([s.W[k] for k,_ in s.id])
        # 除停放车以外的障碍：平面圆 + 高度范围（按网格包围盒；树只算树干，灯杆只算立柱）
        BB={}
        for nm,c,S in ms.meshes((D/"city_mesh.bin").read_bytes()):
            V=[v for _,v,f in S if len(v)]
            if V: V=np.vstack(V); BB[nm]=(V.min(0)/100,V.max(0)/100)
        O=[]
        for nm,A in s.I.items():
            if nm.startswith(("T_car_","F_drain","F_manhole","B_","R_","S_","V_vine")) or not len(A): continue
            A=A.astype(float); lo,hi=[v.copy() for v in BB.get(nm,(np.array([-.25,-.25,0]),np.array([.25,.25,1])))]; y=np.radians(-A[:,3]); x0,y0,z0=A[:,0]/100,-A[:,1]/100,A[:,2]/100; sx,sy,sz=A[:,5:8].T; r=None
            if nm.startswith("V_tree"): r=.45
            elif nm.startswith("V_bush"): r=.6
            elif nm.startswith("H_"): r=.4
            elif nm.startswith(("F_guide","F_lamp","F_pole")): r=.25
            if r: O.append(np.c_[x0,y0,np.full(len(A),r)*(sx if nm[0]=="V" else 1),z0+lo[2]*sz,z0+hi[2]*sz]); continue
            if nm=="F_bulbs": lo[:2]=(-1.5,-.4);hi[:2]=(1.5,.1)
            w,h=hi[0]-lo[0],hi[1]-lo[1]; r=max(min(w,h)/2,.1); n=max(int(np.ceil(max(w,h)/(2*r)))*2-1,1); m=(lo+hi)/2
            for k in np.linspace(-1,1,n)*(max(w,h)/2-r):
                lx=(m[0]+(k if w>h else 0))*sx; ly=-(m[1]+(0 if w>h else k))*sy; O.append(np.c_[x0+np.cos(y)*lx-np.sin(y)*ly,y0+np.sin(y)*lx+np.cos(y)*ly,np.full(len(A),r)*np.maximum(sx,sy),z0+lo[2]*sz,z0+hi[2]*sz])
        s.O=np.vstack(O); s.OT=cKDTree(s.O[:,:2]); s.R=s.O[:,2].max(); f=D/"spots.txt"
        s.S=np.array([[*map(float,l.split()[1:5])] for l in open(f,encoding="utf-8") if l.strip()]) if f.exists() else np.zeros((0,4)); s.S[:,3]=np.radians(s.S[:,3])
    def down(s,x,y,zt,zb):
        q=np.ascontiguousarray(np.stack(np.broadcast_arrays(x,y,zt,zb),-1).reshape(-1,4),np.float32); o=np.zeros((len(q),4),np.float32); s.C.L.sp_down(s.C.h,len(q),q.ctypes.data,o.ctypes.data); return o.reshape(*np.shape(x),4)
    def wheels(s,P,w):
        """P: n×5 → 四轮接地点 n×4×2 与该处车身底面高度（含俯仰）"""
        c,n,cp,sp=np.cos(P[:,3:4]),np.sin(P[:,3:4]),np.cos(P[:,4:5]),np.sin(P[:,4:5]); u,v=w[:,:,0],w[:,:,1]; return P[:,0:1]+c*u*cp-n*v,P[:,1:2]+n*u*cp+c*v,P[:,2:3]+u*sp
    def gap(s,P,w,up=.8,dn=6.):
        """四轮离地（正悬空、负埋地），与主代理的核查同一口径，另计入俯仰"""
        x,y,z=s.wheels(P,w); o=s.down(x,y,z+up,z-dn); return np.where(o[...,0]>0,z-o[...,1],dn)
    def fit(s,P,w,up=1.,dn=1.):
        """按四轮实际高度求车高与俯仰，返回新位姿与四轮残差"""
        P=P.copy()
        for _ in range(3):
            x,y,_z=s.wheels(P,w); o=s.down(x,y,P[:,2:3]+up,P[:,2:3]-dn); ok=(o[...,0]>0).all(1); h=o[...,1]; u=w[:,:,0]*np.cos(P[:,4:5]); f,r=h[:,:2],h[:,2:]; mf,mr=(f.max(1)+f.min(1))/2,(r.max(1)+r.min(1))/2; t=(mf-mr)/(u[:,0]-u[:,2]); z=mf-t*u[:,0]; P[:,2]=np.where(ok,z,P[:,2]); P[:,4]=np.where(ok,np.arctan(t),0); up=dn=1.
        return P,np.where(ok,abs(s.gap(P,w,1.,1.)).max(1),9.)
    def rim(s,P,m=0.): return ms.rim(P[:,0],P[:,1],P[:,3],np.full(len(P),HL+m),np.full(len(P),HW+m))
    def clear(s,P,box=None):
        """车位外廓到障碍物的净距（只算与车身高度重叠的）"""
        R=s.rim(P); c,n=np.cos(P[:,3]),np.sin(P[:,3]); d=np.full(len(P),9.)
        for i,js in enumerate(s.OT.query_ball_point(P[:,:2],HL+HW+s.R+.6)):
            if not js: continue
            o=s.O[js]; o=o[(o[:,4]>P[i,2]+.12)&(o[:,3]<P[i,2]+1.9)]
            if len(o): dx,dy=o[:,0]-P[i,0],o[:,1]-P[i,1]; a=np.maximum(abs(dx*c[i]+dy*n[i])-HL,0); b=np.maximum(abs(-dx*n[i]+dy*c[i])-HW,0); d[i]=(np.hypot(a,b)-o[:,2]).min()
        return d
    def lines(s,P):
        """到车流线、行人线、赛道边缘（路宽一半以外为正）的距离"""
        R=s.rim(P); z=P[:,2]; C=s.C; k=lambda A,r:np.c_[A[:,:3],r]; A=C.route
        return C.near(C.CT,k(C.car,0*C.car[:,0]),R,z,6),C.near(C.WT,k(C.walk,0*C.walk[:,0]),R,z,4),C.near(C.RT,k(A,A[:,3]/2),R,z,16,True)
    def kinds(s,P,m=0.):
        """轮廓外扩 m 后 5×5 个点：全部有朝上面、在同一车身平面 ±tol 内，返回最大偏差与面类型"""
        a,b=np.meshgrid(np.linspace(-1,1,7)*(HL+m),np.linspace(-1,1,5)*(HW+m)); a,b=a.ravel(),b.ravel(); c,n=np.cos(P[:,3:4]),np.sin(P[:,3:4]); h=P[:,2:3]+a*np.tan(P[:,4:5]); o=s.down(P[:,0:1]+c*a-n*b,P[:,1:2]+n*a+c*b,h+.9,h-.9); e=np.where(o[...,0]>0,o[...,1]-h,9.); return abs(e).max(1),np.where(o[...,0]>0,o[...,3],-1).astype(int)
    def box(s,P,pad=0.):
        """车身盒是否插进碰撞面（离地 18 cm 以上，含车顶净空）"""
        q=np.ascontiguousarray(np.c_[P[:,:4],np.full(len(P),HL-.12+pad),np.full(len(P),HW-.12+pad)],np.float32); o=np.zeros((len(q),11),np.float32); s.C.L.sp_pose(s.C.h,len(q),q.ctypes.data,o.ctypes.data); return o
def obb(p,Q,m=0.):
    """车位 p 与各车位 Q 的净距是否小于 m（分离轴）"""
    if not len(Q): return False
    Q=Q[(np.hypot(Q[:,0]-p[0],Q[:,1]-p[1])<2*np.hypot(HL,HW)+m)&(abs(Q[:,2]-p[2])<3)]
    if not len(Q): return False
    hit=np.ones(len(Q),bool); d=Q[:,:2]-p[:2]
    for A in(np.full(len(Q),p[3]),Q[:,3]):
        for t in(0,np.pi/2):
            e=np.c_[np.cos(A+t),np.sin(A+t)]; r=sum(HL*abs(np.cos(A+t-B))+HW*abs(np.sin(A+t-B)) for B in(p[3],Q[:,3])); hit&=abs((d*e).sum(1))<r+m
    return bool(hit.any())
# 合格条件（米）：四轮误差、坡、外扩轮廓不平、街具净距、车流线、行人线、赛道边缘、停车点间隔、车间距
LIM=dict(轮=TOL,坡=.12,面=.07,街具=.30,车流=1.6,行人=.6,赛道=.3,停车点=1.5,车距=.5); PAD=.25
def check(L,P,w,first=False):
    """逐项判断，返回 {条件: 掩码}；first=True 时前面不合格的后面不再细算"""
    n=len(P); R={}; live=np.ones(n,bool)
    def put(k,f):
        i=np.flatnonzero(live) if first else np.arange(n); m=np.zeros(n,bool)
        if len(i): m[i]=f(i)
        R[k]=m; live[:]=live&m
    def lines(i):
        a,b,c=L.lines(P[i]); return (a>=LIM["车流"])&(b>=LIM["行人"])&(c>=LIM["赛道"])
    def surf(i):
        d,k=L.kinds(P[i],PAD); return (d<=LIM["面"])&np.isin(k,PAVE).all(1)
    def box(i): o=L.box(P[i]); return (o[:,0]>0)&(o[:,7]==0)&(o[:,8]==0)
    put("轮",lambda i:abs(L.gap(P[i],w[i],1.,1.)).max(1)<=LIM["轮"]+1e-4); put("坡",lambda i:abs(np.tan(P[i,4]))<=LIM["坡"]+1e-4); put("铺装",surf); put("插墙",box); put("车流行人赛道",lines)
    put("停车点",lambda i:np.array([not obb(p,L.S,LIM["停车点"]) for p in P[i]])); put("街具",lambda i:L.clear(P[i])>=LIM["街具"]); return R
def f32(P):
    """经过文件的 float32 厘米、度再读回，保证判断用的就是写进去的值"""
    q=np.c_[P[:,0]*100,-P[:,1]*100,P[:,2]*100,-np.degrees(P[:,3]),np.degrees(P[:,4])].astype("f4"); d=q.astype(float); return q,np.c_[d[:,0]/100,-d[:,1]/100,d[:,2]/100,np.radians(-d[:,3]),np.radians(d[:,4])]
def search(L,p,w,taken):
    """由近及远找最近的合格车位。代价：挪动距离为主，其次少转向、与最近道路平行或垂直、坡小、不掉头"""
    C=L.C; best=None; r0=0; T=np.array([0,.12,-.12,.25,-.25,np.pi/2,-np.pi/2,np.pi])
    for R in REACH:
        if best is not None and best[1]<=r0: break
        st=.3 if R<=12 else .5 if R<=25 else 1. if R<=100 else 2.; g=np.arange(-R,R+.01,st); X,Y=np.meshgrid(g,g,indexing="ij"); d=np.hypot(X,Y); m=(d<=R)&(d>=r0); X,Y,d=X[m],Y[m],d[m]; r0=R
        if R==REACH[0]: X,Y,d=np.r_[0,X],np.r_[0,Y],np.r_[0,d]
        h=1.2+.10*d; o=L.down(p[0]+X,p[1]+Y,p[2]+h,p[2]-h); k=(o[:,0]>0)&np.isin(o[:,3].astype(int),PAVE)&(o[:,2]>.985); X,Y,d,z=X[k],Y[k],d[k],o[k,1]
        if not len(X): continue
        a0=C.head[C.CT.query(np.c_[p[0]+X,p[1]+Y])[1]]; A=np.c_[p[3]+np.repeat(T[None],len(X),0) if R<=50 else np.zeros((len(X),0)),a0[:,None]+np.arange(4)*np.pi/2]; n=A.shape[1]
        Q=np.c_[np.repeat(p[0]+X,n),np.repeat(p[1]+Y,n),np.repeat(z,n),ang(A.ravel()),np.zeros(n*len(X))]; d=np.repeat(d,n); a0=np.repeat(a0,n); t=abs(ang(Q[:,3]-p[3])); c=d+3*np.minimum(t,np.pi-t)/(np.pi/2)+.6*(t>np.pi/2+.01)+4*abs((Q[:,3]-a0+np.pi/4)%(np.pi/2)-np.pi/4); s=np.argsort(np.round(c,4),kind="stable")
        for u in range(0,len(s),20000):                            # 按代价从低到高分批细查，找到就停
            i=s[u:u+20000]
            if best is not None and c[i[0]]>=best[1]: break
            q,e=L.fit(Q[i],np.repeat(w[None],len(i),0)); k=e<=LIM["轮"]-.004; q,cc=q[k],c[i][k]
            if not len(q): continue
            q=f32(q)[1]; k=np.all(list(check(L,q,np.repeat(w[None],len(q),0),True).values()),0); q,cc=q[k],cc[k]+12*abs(np.tan(q[k,4])); j=np.argsort(np.round(cc,4),kind="stable")
            for v in j:
                if best is not None and cc[v]>=best[1]: break
                if not obb(q[v],taken,LIM["车距"]): best=(q[v],cc[v]); break
    return best
def stats(L,P):
    g=abs(L.gap(P,L.w)).max(1); return "四轮离地或埋地 最大 %.3f m，超 4 cm %d 辆，超 12 cm %d 辆"%(g.max(),(g>.04).sum(),(g>.12).sum())
def main():
    D=Path(next(a for a in sys.argv[1:] if a[0]!="-")); L=Lot(D); C=L.C; n=len(L.P)
    C.head=np.concatenate([np.arctan2(*np.gradient(l[:,:2],axis=0).T[::-1]) for l in C.loops])
    def report(P,t):
        R=check(L,P,L.w); print(t,stats(L,P)); print("   不合格 "," ".join("%s %d"%(k,(~v).sum()) for k,v in R.items()),"| 车距不足",sum(obb(p,np.delete(P,i,0),LIM["车距"]-.01) for i,p in enumerate(P)),"| 全部合格",int(np.all(list(R.values()),0).sum()),"/",n); return np.all(list(R.values()),0)
    P=L.P.copy(); ok0=report(P,"修前"); 
    if "-m" in sys.argv: return
    T=np.array([obb(p,np.delete(P,i,0),LIM["车距"]-.01) for i,p in enumerate(P)]); keep=ok0&~T; F,e=L.fit(P,L.w); F=np.where(keep[:,None],P,f32(F)[1]); c1=np.all(list(check(L,F,L.w).values()),0); st=["不动" if k else "" for k in keep]; done=[F[i] for i in np.flatnonzero(keep)]
    for i in np.flatnonzero(~keep&c1):                              # 只差高度和俯仰的，位置不动
        if not obb(F[i],np.array(done).reshape(-1,5),LIM["车距"]): P[i]=F[i]; st[i]="原位落地"; done.append(F[i])
    todo=[i for i in range(n) if not st[i]]; p0=lambda i:F[i] if abs(F[i,2]-P[i,2])<.6 else P[i]; fix=np.array(done).reshape(-1,5)
    B={i:search(L,p0(i),L.w[i],fix) for i in todo}                  # 先各自求最近位置；难找的先占，被占了再重找
    for i in sorted(todo,key=lambda i:(-round(B[i][1],3) if B[i] else -1e9,i)):
        r=B[i]; T=np.array(done).reshape(-1,5)
        if r and obb(r[0],T,LIM["车距"]): r=search(L,p0(i),L.w[i],T)
        if r is None: print("没有找到位置",L.id[i],P[i].round(2)); st[i]="失败"; done.append(P[i]); continue
        q,_=r; print("%-8s%2d (%7.1f,%7.1f,%5.1f)→(%7.1f,%7.1f,%5.1f) 挪 %5.1f m 转 %4.0f° 坡 %4.1f%%"%(L.id[i][0][6:],L.id[i][1],*P[i,:3],*q[:3],np.hypot(*(q-P[i])[:2]),np.degrees(ang(q[3]-P[i,3])),np.tan(q[4])*100)); P[i]=q; st[i]="挪位"; done.append(q)
    print(collections.Counter(st),"挪动距离 中位 %.1f 最大 %.1f m"%(np.median(m:=np.hypot(*(P-L.P)[:,:2].T)[[x=="挪位" for x in st]]) if "挪位" in st else 0,m.max() if "挪位" in st else 0)); ok=report(P,"修后"); q,_=f32(P); o=0
    for k in L.keys:
        A=L.I[k]; m=len(A); ch=[x not in("不动","失败") for x in st[o:o+m]]; A[ch,:5]=q[o:o+m][ch]; o+=m
    if "-n" not in sys.argv: t=D/"city_inst.tmp"; cb.write_inst(t,L.I); t.replace(D/"city_inst.bin")
    sys.exit(0 if ok.all() else 1)
if __name__=="__main__": main()
