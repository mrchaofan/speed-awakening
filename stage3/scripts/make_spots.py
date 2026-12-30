"""停车点（用户决定第 79 条）。用法：make_spots.py scan [数据目录 [输出目录]] ｜ write [数据目录 [spots.txt]]
scan：沿全部车流路线两侧，对真实碰撞三角逐个试车位（平整、坡度、净空、街具、行人、车流、五条路线、可达性），写 spots_cand.npz 与俯视清单。
write：按下面 PICK 的人工选点（只给大致位置），在 1.5 m 内取最优车位，重算高度并逐项复核，写 Content/Data/spots.txt（车型id x y z yaw 名称，米、z 向上、yaw 为逆时针角度）。
场景改动（封路、补面）后重跑 write 即可，任何一点不合格会报错退出。"""
import sys,struct,ctypes as ct,subprocess,tempfile,hashlib,json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
D=Path("SpeedAwakening/Content/Data")
# 车型: x, y, 参考高度, 大致朝向(度), 名称
PICK={"golf2":(84.945,178.12,22.17,.773,"李子坝站下·滨江匝道口"),"p993":(168.3,365.13,22,-2.42,"嘉陵江岸观景带"),"ae86":(162.76,-68.81,125.2,-.43,"山腰发卡弯"),"e30m3":(357.44,-55.42,138.4,-2.07,"健康路夜市"),"evo9":(549.91,253.06,88.87,3.592,"体育路夜市"),
"e46gtr":(266.9,434.2,44.5,-2.07,"正街叠层桥头"),"santana":(100.65,933.8,95.3,1.7,"中华路北口"),"supra":(299.43,-428.99,132,2.61,"长江一路东端"),"v60":(-517.67,-514.22,163,.54,"鹅岭公园路口"),"p406":(-811.8,-304.56,39,-1.36,"正街西尽头"),
"fd3s":(-386.8,-133.55,21.97,.74,"滨江路西段"),"r34":(-567.83,406,23,-2.93,"洪崖洞江边"),"nsx":(-1204.6,1029.2,23,1.44,"朝天门长江岸"),"r35":(-583.04,655.35,86.8,-1.25,"民族路口"),"f40":(-385.63,1207.64,113.1,-.37,"解放碑邹容路")}
def lib():
    c=Path(__file__).with_name("spots_scan.cpp"); f=Path(tempfile.gettempdir())/("sa_spots_"+hashlib.sha256(c.read_bytes()).hexdigest()[:12]+".dylib")
    if not f.exists(): subprocess.run(["clang++","-O3","-std=c++17","-fPIC","-shared",str(c),"-o",str(f)],check=True)
    l=ct.CDLL(str(f)); P=ct.c_void_p; n=ct.c_int; l.sp_new.restype=P; l.sp_new.argtypes=[n,P,P]; l.sp_down.argtypes=[P,n,P,P]; l.sp_pose.argtypes=[P,n,P,P]; l.sp_path.restype=n; l.sp_path.argtypes=[P]+[ct.c_float]*3+[n,P,n,P,ct.c_float,P,n]; return l
def meshes(b):
    n=struct.unpack_from("<i",b,4)[0]; o=8
    for _ in range(n):
        nm=b[o:o+48].split(b"\0")[0].decode(); c,_n,ns=struct.unpack_from("<iii",b,o+48); o+=60; S=[]
        for _ in range(ns):
            mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; S.append((mt,np.frombuffer(b,"<f4",nv*3,o).reshape(-1,3),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3))); o+=36*nv+12*nt
        yield nm,c,S
class City:
    """城市碰撞与活动体。全部换成米、y 朝北"""
    def __init__(s,D):
        s.L=lib(); T=[];K=[];BB={}
        for nm,c,S in meshes((D/"city_mesh.bin").read_bytes()):
            V=[v for _,v,f in S if len(v)]
            if V: V=np.vstack(V); BB[nm]=(V.min(0)/100,V.max(0)/100)
            if c!=1 or nm=="W_water": continue
            if nm[:4] in("C_W_","C_S_","C_L_"): nm=nm[2:]                 # 独立碰撞面按原来的名字认种类
            for mt,v,f in S:
                if len(f): t=(v[f]*np.float32([.01,-.01,.01])).reshape(-1,9); T.append(t); K.append(np.full(len(t),1 if nm.startswith(("W_road","W_junction","C_drive")) else 2 if nm.startswith("W_side") else 3 if nm=="W_plaza" else 4 if nm=="W_terrain" else 5 if mt=="Paver" else 0,np.uint8))
        s.T=np.ascontiguousarray(np.vstack(T)); s.K=np.concatenate(K); s.h=s.L.sp_new(len(s.T),s.T.ctypes.data,s.K.ctypes.data)
        # 街具、树、灯杆、站着的人、停放车：平面圆近似（按网格包围盒，树只算树干）
        O=[]; s.inst={}; b=(D/"city_inst.bin").read_bytes(); o=8
        for _ in range(struct.unpack_from("<i",b,4)[0]):
            nm=b[o:o+48].split(b"\0")[0].decode(); c=struct.unpack_from("<i",b,o+48)[0]; A=np.frombuffer(b,"<f4",c*11,o+52).reshape(-1,11).astype(float); o+=52+44*c; P=np.c_[A[:,0]/100,-A[:,1]/100,A[:,2]/100,np.radians(-A[:,3])]; s.inst[nm]=P
            if nm.startswith(("F_drain","F_manhole","B_","R_","S_","V_vine","P_")): continue
            if nm.startswith("V_tree"): O.append(np.c_[P[:,:3],np.full(c,.45)]); continue
            if nm.startswith("V_bush"): O.append(np.c_[P[:,:3],np.full(c,.6)]); continue
            if nm.startswith("H_"): O.append(np.c_[P[:,:3],np.full(c,.9)]); continue
            if nm.startswith("T_"): u=np.c_[np.cos(P[:,3]),np.sin(P[:,3])]; [O.append(np.c_[P[:,:2]+u*k,P[:,2],np.full(c,1.05)]) for k in(-1.6,-.55,.55,1.6)]; continue
            lo,hi=BB.get(nm,(np.zeros(3),np.ones(3)*.5)); lo=lo.copy();hi=hi.copy()
            if nm.startswith(("F_guide","F_lamp")): lo[:2]=-.25;hi[:2]=.25          # 只算立杆，横臂在车顶以上
            if nm=="F_bulbs": lo[:2]=(-1.5,-.4);hi[:2]=(1.5,.1)
            r=max(min(hi[0]-lo[0],hi[1]-lo[1])/2,.1); n=max(int(np.ceil((max(hi[0]-lo[0],hi[1]-lo[1]))/(2*r))),1); lx=hi[0]-lo[0]>hi[1]-lo[1]; m=(lo+hi)/2; h=max(hi[0]-lo[0],hi[1]-lo[1])/2-r
            for k in np.linspace(-1,1,n)*h: l=np.array([m[0]+(k if lx else 0),-m[1]-(0 if lx else k)]); O.append(np.c_[P[:,0]+np.cos(P[:,3])*l[0]-np.sin(P[:,3])*l[1],P[:,1]+np.sin(P[:,3])*l[0]+np.cos(P[:,3])*l[1],P[:,2],np.full(c,r)])
        s.O=np.vstack(O); s.OT=cKDTree(s.O[:,:2])
        b=(D/"city_move.bin").read_bytes(); nl,nf=struct.unpack_from("<ii",b,4); o=12; Lp=[]
        for _ in range(nl): c=struct.unpack_from("<i",b,o)[0]; Lp.append(np.frombuffer(b,"<f4",c*3,o+4).reshape(-1,3)*[.01,-.01,.01]); o+=4+12*c
        car=set()
        for _ in range(nf):
            nm=b[o:o+48].split(b"\0")[0]; c=struct.unpack_from("<i",b,o+48)[0]; i=np.frombuffer(b,"<i4",c*6,o+52).reshape(-1,6)[:,0]; o+=52+24*c
            if nm[:1]==b"T": car|=set(i.tolist())
        s.loops=[dense(Lp[i],.5) for i in sorted(car)]; s.car=np.vstack(s.loops); s.walk=np.vstack([dense(Lp[i],.5) for i in range(nl) if i not in car]); s.CT=cKDTree(s.car[:,:2]); s.WT=cKDTree(s.walk[:,:2])
        R=[]; s.start={}
        for r in(1,3,7,9,10):
            b=(D/f"route{r}.bin").read_bytes(); A=np.frombuffer(b,"<f4",struct.unpack_from("<i",b,4)[0]*5,8).reshape(-1,5)*[.01,-.01,.01,.01,1]; B=np.vstack([A,A[:1]]); d=dense(B[:,:4],.5); R.append(np.c_[d,np.full(len(d),r)]); s.start[r]=A[-14,:3]
        s.route=np.vstack(R); s.RT=cKDTree(s.route[:,:2])
        # 护栏刚体之外的断段、残桩不计；市政名字用规划路网
    def pose(s,Q):
        Q=np.ascontiguousarray(Q,np.float32); o=np.zeros((len(Q),11),np.float32); s.L.sp_pose(s.h,len(Q),Q.ctypes.data,o.ctypes.data); return o
    def near(s,T,A,P,z,pad,rad=None):
        """每个车位外廓点到点集的最小水平距离（同层 2.5 m 内）。P: n×m×2"""
        n,m=P.shape[:2]; d,j=T.query(P.reshape(-1,2),k=24,distance_upper_bound=pad,workers=-1); f=j<len(A); j=np.where(f,j,0); f&=abs(A[j,2]-np.repeat(z,m)[:,None])<2.5; d=np.where(f,d-(A[j,3] if rad else 0),99.); return d.min(1).reshape(n,m).min(1)
    def path(s,p,R=60):
        """从车位旁开到最近车流路线：返回路径（米）"""
        k=[i for i in s.CT.query_ball_point(p[:2],R)]; g=np.ascontiguousarray(s.car[k],np.float32); j=s.OT.query_ball_point(p[:2],R+5); ob=np.ascontiguousarray(s.O[j],np.float32); o=np.zeros((4000,3),np.float32)
        n=s.L.sp_path(s.h,*map(float,p),len(g),g.ctypes.data,len(ob),ob.ctypes.data,R,o.ctypes.data,4000); return o[:n] if n>0 else None
def dense(P,st):
    d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P[:,:3],axis=0),axis=1))]; t=np.arange(0,d[-1],st); return np.c_[tuple(np.interp(t,d,P[:,k]) for k in range(P.shape[1]))]
def rim(x,y,yaw,hl,hw):
    u=np.array([(a,b) for a in(-1,-.5,0,.5,1) for b in(-1,1)]+[(-1,0),(1,0)]); u=np.stack([np.outer(hl,u[:,0]),np.outer(hw,u[:,1])],2); c,s=np.cos(yaw)[:,None],np.sin(yaw)[:,None]; return np.stack([x[:,None]+c*u[:,:,0]-s*u[:,:,1],y[:,None]+s*u[:,:,0]+c*u[:,:,1]],2)
def judge(C,Q):
    """Q: x y z yaw 半长 半宽。返回合格掩码与指标表"""
    o=C.pose(Q); ok=(o[:,0]>0)&(o[:,4]<.045)&(o[:,5]>.985)&(o[:,7]==0)&(o[:,8]==0)&(o[:,10]<.085)&np.isin(o[:,6],(1,2,3,5)); M=np.full((len(Q),5),99.); i=np.flatnonzero(ok)
    if len(i):
        P=rim(Q[i,0],Q[i,1],Q[i,3],Q[i,4],Q[i,5]); z=o[i,1]; ob=C.near(C.OT,C.O,P,z,2.2,True); j=ob>.35; ok[i[~j]]=False; i,P,z=i[j],P[j],z[j]; M[i,0]=ob[j]
        if len(i):
            M[i,1]=C.near(C.CT,np.c_[C.car,np.zeros(len(C.car))],P,z,6); j=M[i,1]>1.75; ok[i[~j]]=False; i,P,z=i[j],P[j],z[j]; M[i,2]=C.near(C.WT,np.c_[C.walk,np.zeros(len(C.walk))],P,z,4); j=M[i,2]>.75; ok[i[~j]]=False; i,P,z=i[j],P[j],z[j]
            if len(i): M[i,3]=C.near(C.RT,C.route[:,:4],P,z,9)
            if len(i): A=C.route.copy(); A[:,3]/=2; M[i,4]=C.near(C.RT,A[:,:4],P,z,16,True)          # 离赛道路面边缘（宽度一半以外为正）
            ok&=M[:,4]>-1.2                                            # 压进赛道宽度不超过路肩
    return ok,o,M
def scan(C,out):
    A=C.car; _,u=np.unique((A/[4,4,3]).round().astype(int),axis=0,return_index=True); S=[]
    for L in C.loops:
        g=np.gradient(L[:,:2],axis=0); S.append(np.c_[L,np.arctan2(g[:,1],g[:,0])])
    S=np.vstack(S)[u]; Q=[]
    for off in np.r_[-16:-2.4:.5,2.6:16:.5]:
        for dy in(0,np.pi/2,-np.pi/2): Q.append(np.c_[S[:,0]-np.sin(S[:,3])*off,S[:,1]+np.cos(S[:,3])*off,S[:,2],S[:,3]+dy,np.full(len(S),2.42),np.full(len(S),.98)])
    Q=np.vstack(Q); print("试车位",len(Q)); ok,o,M=judge(C,Q); i=np.flatnonzero(ok); print("合格",len(i)); np.savez(out/"spots_cand.npz",Q=Q[i],o=o[i],M=M[i])
def refine(C,x,y,z,yaw,R=3.,Y=.36):
    """在 (x,y) 周围 R 米、朝向 ±Y 弧度内找贴边最齐的车位：车右侧前后两端离护栏或墙的空隙都接近 0.45 m，且离车流最远"""
    g=np.arange(-R,R+.01,.25); a=np.arange(-Y,Y+.01,.06); X,YY,A=[v.ravel() for v in np.meshgrid(g,g,a,indexing="ij")]; Q=np.c_[x+X,y+YY,np.full(len(X),z),yaw+A,np.full(len(X),2.42),np.full(len(X),.98)]
    ok,o,M=judge(C,Q); Q=Q[ok];M=M[ok];o=o[ok]; Q[:,2]=o[:,1]
    if not len(Q): return None
    def gap(f):                                                     # 右侧小盒逐步外推到碰上为止
        r=np.full(len(Q),1.5); live=np.ones(len(Q),bool); c,s_=np.cos(Q[:,3]),np.sin(Q[:,3])
        for d in np.arange(.15,1.5,.1):
            u,v=f,-(.98+d-.2); t=np.c_[Q[:,0]+c*u-s_*v,Q[:,1]+s_*u+c*v,Q[:,2],Q[:,3],np.full(len(Q),.18),np.full(len(Q),.08)]; k=C.pose(t); h=(k[:,0]==0)|(k[:,7]!=0); r[live&h]=d; live&=~h
        return r
    F,B=gap(2.1),gap(-2.1); sc=-2*abs(F-B)-1.2*abs(F-.45)-1.2*abs(B-.45)+.35*np.minimum(M[:,1],4.5)+.3*np.minimum(M[:,0],1)+.25*np.minimum(M[:,4],3)-8*o[:,10]; i=np.argmax(sc)
    return Q[i],M[i],o[i],F[i],B[i],sc[i]
def lane(C,q):
    """从车位左侧开到最近的车流路线"""
    for u,v in((0,2.4),(3,2.),(0,3.2),(-3,2.2)):
        t=C.path((q[0]+np.cos(q[3])*u-np.sin(q[3])*v,q[1]+np.sin(q[3])*u+np.cos(q[3])*v,q[2]),70)
        if t is not None: return t
if __name__=="__main__":
    mode=sys.argv[1] if len(sys.argv)>1 else "write"; D=Path(sys.argv[2]) if len(sys.argv)>2 else D; C=City(D); print("碰撞三角",len(C.T),"障碍",len(C.O),"车流点",len(C.car))
    if mode=="write":
        out=Path(sys.argv[3]) if len(sys.argv)>3 else D/"spots.txt"; L=[];bad=0; ids=[c["id"] for c in json.load(open(D/"cars.json"))]
        old={l.split()[0]:list(map(float,l.split()[1:5])) for l in (D/"spots.txt").read_text(encoding="utf-8").splitlines() if l.strip()} if (D/"spots.txt").exists() else {}
        def one(k):
            x,y,z,a,nm=PICK[k]; b=None
            if k in old and np.hypot(old[k][0]-x,old[k][1]-y)<1.6:              # 现有车位复核通过就原位保留，只更新高度；护墙动了放不下才就近重找
                q=np.array([[*old[k][:3],np.radians(old[k][3]),2.42,.98]]); ok,o,M=judge(C,q)
                if ok[0]: b=(q[0],M[0],o[0],0.,0.,0.); how="原位"
            if b is None: b=refine(C,x,y,z,a,1.,.18); how="重找"
            if b is None: return k,None,"不合格 %s %s 附近没有可用车位"%(k,nm)
            q,M,o,F,B,_=b; q[3]=(q[3]+np.pi)%(2*np.pi)-np.pi; p=lane(C,q); far=[]
            for r in(1,3,7,9,10):                                     # 从车位旁开到每条路线：2 m 宽的车身空间、台阶 ≤14 cm 的真实路面洪泛
                g=np.ascontiguousarray(C.route[C.route[:,4]==r][::2,:3],np.float32); s0=p[len(p)-1] if p is not None else q[:3]; f=np.zeros((60000,3),np.float32); n=C.L.sp_path(C.h,*map(float,s0),len(g),g.ctypes.data,0,None,4000.,f.ctypes.data,60000); far.append(int(np.linalg.norm(np.diff(f[:n],axis=0),axis=1).sum()) if n>0 else -1)
            ok=p is not None and min(far)>=0 and o[10]<.085 and F<.9 and B<.9
            return k,(f"{k} {q[0]:.3f} {q[1]:.3f} {o[1]:.3f} {np.degrees(q[3]):.2f} {nm}" if ok else None)," ".join(map(str,("合格" if ok else "不合格",how,k,nm,q[:3].round(2),"坡%.1f%% 不平%.0fmm"%(o[10]*100,o[4]*1000),"离街具%.1f 车流%.1f 行人%.1f 赛道边%.1f"%tuple(M[i] for i in(0,1,2,4)),"右隙%.2f/%.2f"%(F,B),"到车流%.0fm"%(0 if p is None else len(p)*.55),"到路线1/3/7/9/10",far)))
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(6) as E: R=list(E.map(one,ids))        # C 库只读，可以并行
        for _,l,m in R: print(m,flush=True); bad+=l is None; L+=[l] if l else []
        P=np.array([list(map(float,l.split()[1:4])) for l in L]); G=np.linalg.norm(P[:,None]-P[None],axis=2)+np.eye(len(P))*1e9; print("最近两点相距 %.0f m"%G.min(),"不合格",bad)
        if not bad: out.write_text("\n".join(L)+"\n",encoding="utf-8")
        sys.exit(bad>0)
    if mode=="scan": scan(C,Path(sys.argv[3]) if len(sys.argv)>3 else Path("out"))
