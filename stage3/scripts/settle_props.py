"""街具与行人落地：settle_props.py 数据目录 [-n 只算不写] [-m 只量]。在 settle_cars.py 之后运行，可重复执行，结果确定。
只改 city_inst.bin 里 F_scoot F_bike F_table F_bin F_planter F_bus H_stand H_sit 的位置、高度、朝向（桌子、花箱、站亭必要时加不超过 4.6° 的俯仰）；数量、款式、颜色、序号不变。
props.bin 只按款式存凸包与质量，没有位置和序号，碰撞随实例变换走，不需要改。
桌、凳（在桌子网格里）、食客是一组，整组平移、转向、升降；桌子顺坡微倾时，食客身体保持直立，高度跟着自己那只凳子。单位米，x、y 朝北、z 向上，角度逆时针弧度。"""
import sys,struct,zlib,collections,subprocess,tempfile,hashlib,ctypes as ct
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0,str(Path(__file__).parent)); import make_spots as ms, citybin as cb
from settle_cars import Lot,obb,ang
KIND=("F_scoot","F_bike","F_table","F_bin","F_planter","F_bus","H_stand"); NAME=dict(F_scoot="电动车",F_bike="单车",F_table="桌凳",F_bin="垃圾桶",F_planter="花箱",F_bus="公交站亭",H_stand="站姿行人",H_sit="坐姿行人")
WIDE=dict(F_table=25,F_bus=40,F_scoot=15,F_planter=15,F_bike=15,F_bin=15,H_stand=15); PAVED=(2,3,5); CEN,COR=.03,.08; HYS=.004                                          # 中心、四角误差上限；求解时再严 4 mm，避免存盘取整后越线
CPP='''#include "%s"
extern "C" void sp_box(void* h,int n,const float* q,int* o){ const Idx& I=*(Idx*)h; for(int i=0;i<n;++i,q+=9){ float c=std::cos(q[3]),s=std::sin(q[3]),a=std::cos(q[8]),b=std::sin(q[8]),m=(q[6]+q[7])/2; o[i]=hit(I,{q[0]-c*b*m,q[1]-s*b*m,q[2]+a*m},{c*a,s*a,b},{-s,c,0},{-c*b,-s*b,a},{q[4],q[5],(q[7]-q[6])/2}); } }'''
def boxlib():
    p=Path(__file__).with_name("spots_scan.cpp").resolve(); t=CPP%p; f=Path(tempfile.gettempdir())/("sa_props_"+hashlib.sha256(p.read_bytes()+t.encode()).hexdigest()[:12]); so=f.with_suffix(".dylib")
    if not so.exists(): f.with_suffix(".cpp").write_text(t); subprocess.run(["clang++","-O3","-std=c++17","-fPIC","-shared",str(f.with_suffix(".cpp")),"-o",str(so)],check=True)
    l=ct.CDLL(str(so)); P=ct.c_void_p; l.sp_new.restype=P; l.sp_new.argtypes=[ct.c_int,P,P]; l.sp_box.argtypes=[P,ct.c_int,P,P]; return l
class Shape:
    """一种款式：底面接触点、外框四角、碰撞圆、净空盒。局部系 x 前、y 左"""
    def __init__(s,nm,V):
        V=V*[.01,-.01,.01]; b=V[V[:,2]<V[:,2].min()+.06][:,:2]; s.z0=float(V[:,2].min()) if V[:,2].min()>-.02 else 0.; lo,hi=b.min(0),b.max(0); s.m=(lo+hi)/2; h=(hi-lo)/2; s.box4=s.m+np.array([(1,1),(1,-1),(-1,1),(-1,-1)])*h*.9
        k=[int(np.argmax(b[:,0]+b[:,1]*1e-3))]; d=np.linalg.norm(b-b[k[0]],axis=1)
        while len(k)<14 and d.max()>.04: k.append(int(np.argmax(np.round(d,4)))); d=np.minimum(d,np.linalg.norm(b-b[k[-1]],axis=1))
        s.pt=s.m+(b[k]-s.m)*.95; L,H=V[:,:2].min(0),V[:,:2].max(0); c,e=(L+H)/2,(H-L)/2; s.bc,s.be,s.fe=c,np.maximum(e-.06,.04),e; s.top=min(float(V[:,2].max()),1.4)
        if nm.startswith("F_table"): s.cir=np.array([[0,0,1.]])
        elif nm.startswith("H_"): s.cir=np.array([[0,0,.28]]); s.be=np.array([.14,.14])
        else: r=max(min(e)*.95,.12); n=max(int(np.ceil(max(e)/r)),1); t=np.linspace(-1,1,n)*(max(e)-r); s.cir=np.array([[c[0]+(x if e[0]>e[1] else 0),c[1]+(0 if e[0]>e[1] else x),r] for x in t])
def rot(a,p): c,s=np.cos(a),np.sin(a); return np.stack([c[...,None]*p[:,0]-s[...,None]*p[:,1],s[...,None]*p[:,0]+c[...,None]*p[:,1]],-1)
class Yard(Lot):
    def __init__(s,D):
        super().__init__(D); C=s.C; s.B=boxlib(); s.bh=s.B.sp_new(len(C.T),C.T.ctypes.data,C.K.ctypes.data); s.sh={}; s.mesh={}; BB={}; W=[]
        for nm,c,S in ms.meshes((D/"city_mesh.bin").read_bytes()):
            if nm.startswith(("F_scoot","F_bike","F_bin")): s.mesh[nm]=np.vstack([v[f] for _,v,f in S if len(f)]).astype(float)
            if nm in s.I and len(s.I[nm]): V=np.vstack([v[f].reshape(-1,3) for _,v,f in S if len(f)]).astype(float); BB[nm]=V
            if nm.startswith("W_plinth"): W+=[v[f].reshape(-1,3,3) for _,v,f in S if len(f)]
        W=np.vstack(W or [np.zeros((0,3,3))]).astype(float)*[.01,-.01,.01]; n=np.cross(W[:,1]-W[:,0],W[:,2]-W[:,0]); W=np.ascontiguousarray(W[abs(n[:,2])<.5*np.linalg.norm(n,axis=1)],C.T.dtype).reshape((-1,)+C.T.shape[1:]); s.WK=np.zeros(len(W),C.K.dtype); s.W3=W; s.wh=s.B.sp_new(len(W),W.ctypes.data,s.WK.ctypes.data)      # 封口墙、立柱：后加的，物件没有给它们让过位
        for nm in s.I:
            if nm.startswith(KIND+("H_sit",)): s.sh[nm]=Shape(nm,BB[nm])
        pose=lambda A:np.c_[A[:,0]/100,-A[:,1]/100,A[:,2]/100,np.radians(-A[:,3]),np.radians(A[:,4])]
        s.pos={k:pose(s.I[k].astype(float)) for k in s.sh}; s.org={k:v.copy() for k,v in s.pos.items()}; T=[(k,i) for k in s.sh if k.startswith("F_table") for i in range(len(s.I[k]))]; tp=np.array([s.pos[k][i,:3] for k,i in T]); s.G=[[(k,i)] for k in s.sh if k.startswith(KIND) for i in range(len(s.I[k]))]; at={g[0]:n for n,g in enumerate(s.G)}; s.lone=0
        for k in s.sh:
            if k.startswith("H_sit"):
                P=s.pos[k]; d,j=cKDTree(tp[:,:2]).query(P[:,:2],k=4)
                for i in range(len(P)):
                    q=[x for dd,x in zip(d[i],j[i]) if dd<.95 and abs(tp[x,2]-P[i,2])<1.2]
                    if not q: s.lone+=1; continue
                    q.sort(key=lambda x:abs(np.hypot(*(tp[x,:2]-P[i,:2]))-.78))      # 食客原本就坐在离桌心 0.78 m 处
                    s.G[at[T[q[0]]]].append((k,i)); tk,ti=T[q[0]]; b=s.pos[tk][ti]; z=b[2]+s.along(b,P[i:i+1,:2]-b[:2])[0]*np.sin(b[4]); P[i,2]=z if abs(z-P[i,2])>.002 else P[i,2]      # 高度跟着自己那只凳子：凳子在桌子网格里
        # 障碍圆：每个实例一组；会动的按当前位姿现算
        X=[]; own=[]; s.first={}; z=0
        def put(p,cir,o): 
            for c in np.array(cir,float): w=rot(p[:,3],c[None,:2])[:,0]; X.append(np.c_[p[:,:2]+w,np.full(len(p),c[2]),p[:,2]]); own.append(o)
        for k,A in s.I.items():
            if not len(A) or k.startswith(("F_drain","F_manhole","F_bulbs","F_note","F_board","B_","R_","S_","P_","V_vine","M_cap","H_sit")): continue
            p=s.pos[k] if k in s.pos else pose(A.astype(float))
            if k in s.sh: s.first[k]=[len(X),len(s.sh[k].cir)]; put(p,s.sh[k].cir,np.array([at[(k,i)] for i in range(len(p))])); continue
            if k.startswith("V_"): cir=[(0,0,.35 if "tree" in k else .5)]
            elif k.startswith("T_"): cir=[(x,0,.98) for x in(-1.45,-.5,.5,1.45)]
            elif k=="F_post": cir=[(0,0,.12)]
            elif k.startswith(("F_lamp","F_pole","F_guide","F_chevron")): cir=[(0,0,.2)]
            else: cir=Shape(k,BB[k]).cir
            put(p,cir,np.full(len(p),-1))
        for n,L in cb.read_guards(D/"guards.bin"):
            for q in L: g=ms.dense(np.c_[q[:,0]/100,-q[:,1]/100,q[:,4]/100+.5],.4) if len(q)>1 and np.linalg.norm(q[-1,:2]-q[0,:2])>1 else np.zeros((0,3)); X.append(np.c_[g[:,:2],np.full(len(g),.2),g[:,2]]); own.append(np.full(len(g),-1))
        s.Z=None; f=D/"zones.bin"
        if f.exists():
            b=f.read_bytes(); _,_,W,H,ox,oy=struct.unpack_from("<4s3i2f",b); q=zlib.decompress(b[44:]); na=np.frombuffer(q,"u1",W*H); m=int(na.sum()); s.Z=(W,H,ox,oy,np.r_[0,np.cumsum(na.astype(int))],np.frombuffer(q,"<u2",m,W*H)/20-50.,np.frombuffer(q,"u1",m,W*H+2*m)/10.)
        s.off=np.r_[0,np.cumsum([len(x) for x in X])]; s.X=np.vstack(X); s.own=np.concatenate(own); s.XT=cKDTree(s.X[:,:2].copy()); s.A=s.C.route.copy(); s.A[:,3]/=2
    def along(s,b,r): return r[:,0]*np.cos(b[3])+r[:,1]*np.sin(b[3])
    def sync(s,g):
        """这组动过之后更新自己的障碍圆"""
        k,i=g[0]; f,n=s.first[k]; p=s.pos[k][i:i+1]
        for x in range(n): s.X[s.off[f+x]+i]=np.r_[p[0,:2]+rot(p[:,3],s.sh[k].cir[x:x+1,:2])[0,0],s.sh[k].cir[x,2],p[0,2]]
        if np.hypot(*(s.X[s.off[f]+i,:2]-s.XT.data[s.off[f]+i]).T)>2: s.XT=cKDTree(s.X[:,:2].copy())      # 挪远了：邻居索引重建，否则后来的会叠上去
    def parts(s,g,Q):
        """Q：n×5 组长位姿 → 各成员 n×5"""
        k,i=g[0]; b=s.pos[k][i]; out=[(k,Q)]
        for kk,j in g[1:]: p=s.pos[kk][j]; r=rot(Q[:,3]-b[3],(p[:2]-b[:2])[None])[:,0]; out.append((kk,np.c_[Q[:,:2]+r,Q[:,2]+s.along(b,(p[:2]-b[:2])[None])[0]*np.sin(Q[:,4]),Q[:,3]+p[3]-b[3],Q[:,4]*0]))
        return out
    def ground(s,g,Q,up=.8,dn=6.):
        """接触点高度。返回 中心(n×成员) 接触点(n×m) 外框四角(n×4×成员) 的 离地值，及面类型"""
        C=[];K=[];B=[];T=[]
        for k,p in s.parts(g,Q):
            h=s.sh[k]; L=np.vstack([h.m[None],h.pt,h.box4]); w=rot(p[:,3],L*[1,1]); w=p[:,None,:2]+w; z=p[:,2:3]+h.z0+L[None,:,0]*np.sin(p[:,4:5]); o=s.down(w[...,0],w[...,1],p[:,2:3]+up,p[:,2:3]-dn); e=np.where(o[...,0]>0,z-o[...,1],dn); C.append(e[:,:1]);K.append(e[:,1:1+len(h.pt)]);B.append(e[:,1+len(h.pt):]);T.append(np.where(o[...,0]>0,o[...,3],-1)[:,:1+len(h.pt)])
        return np.hstack(C),np.hstack(K),np.hstack(B),np.hstack(T)
    def level(s,g,Q,pitch=0.):
        """定高度：组长中心误差不超限的前提下让接触点最大误差最小；pitch>0 时先按前后两端求俯仰"""
        Q=Q.copy()
        if pitch:
            h=s.sh[g[0][0]]; e=(h.pt[:,0].max()-h.pt[:,0].min())/2; L=np.array([(h.m[0]+e,h.m[1]),(h.m[0]-e,h.m[1])]); w=Q[:,None,:2]+rot(Q[:,3],L); o=s.down(w[...,0],w[...,1],Q[:,2:3]+.8,Q[:,2:3]-2); Q[:,4]=np.where((o[...,0]>0).all(1),np.clip(np.arctan((o[:,0,1]-o[:,1,1])/(2*e)),-pitch,pitch),0)
        for _ in range(2):
            c,k,b,_t=s.ground(g,Q); lo,hi=np.minimum(k.min(1),c.min(1)),np.maximum(k.max(1),c.max(1)); d=(lo+hi)/2; d=np.clip(d,c[:,0]-CEN+HYS,c[:,0]+CEN-HYS); Q[:,2]-=np.where(abs(d)<5.9,d,0)
        return Q
    def err(s,g,Q): c,k,b,t=s.ground(g,Q); return abs(c[:,0]),np.maximum(abs(k).max(1),abs(c).max(1)),abs(b).max(1),t,abs(c).max(1)
    def boxhit(s,g,Q,full=False,walls=False):
        """插进碰撞面；full 用完整外形（否则四周放宽 6 cm），walls 只查封口墙"""
        n=np.zeros(len(Q),bool)
        for k,p in s.parts(g,Q): h=s.sh[k]; c=p[:,:2]+rot(p[:,3],h.bc[None])[:,0]; q=np.ascontiguousarray(np.c_[c,p[:,2:4],np.full((len(p),2),h.fe if full else h.be),np.full(len(p),.16),np.full(len(p),max(h.top,.4)),p[:,4]],np.float32); o=np.zeros(len(q),np.int32); s.B.sp_box(s.wh if walls else s.bh,len(q),q.ctypes.data,o.ctypes.data); n|=o>0
        return n
    def room(s,me,g,Q):
        """与其他实例、护栏的最小净距"""
        j=np.array(s.XT.query_ball_point(Q[:,:2].mean(0),abs(Q[:,:2]-Q[:,:2].mean(0)).max()*1.5+11),int); j=j[(s.own[j]!=me)&(s.X[j,3]>Q[:,2].min()-2.5)&(s.X[j,3]<Q[:,2].max()+2.5)]; d=np.full(len(Q),9.)
        if not len(j): return d
        for c in s.sh[g[0][0]].cir: w=Q[:,:2]+rot(Q[:,3],c[None,:2])[:,0]; q=np.hypot(w[:,None,0]-s.X[j,0],w[:,None,1]-s.X[j,1])-s.X[j,2]-c[2]; d=np.minimum(d,np.where(abs(Q[:,2:3]-s.X[j,3])<1.8,q,9).min(1))
        return d
    def far(s,g,Q):
        """到车流线、行人线、赛道边缘的净距"""
        C=s.C; w=[(Q[:,:2]+rot(Q[:,3],c[None,:2])[:,0],c[2]) for c in s.sh[g[0][0]].cir]; R=np.stack([x for x,_ in w],1); r=w[0][1]; o=lambda A,x:np.c_[A[:,:3],np.zeros(len(A)) if x is None else x]
        return C.near(C.CT,o(C.car,None),R,Q[:,2],6)-r,C.near(C.WT,o(C.walk,None),R,Q[:,2],4)-r,C.near(C.RT,s.A[:,:4],R,Q[:,2],16,True)-r
    def car(s,g,Q):
        """到停放车车身的净距（与 settle_cars 同一口径，免得它再跑时又挪车）"""
        r=[(c[:2],c[2]) for c in s.sh[g[0][0]].cir]; d=np.full(len(Q),9.); m=Q[:,:2].mean(0); V=s.P[np.hypot(*(s.P[:,:2]-m).T)<18+np.hypot(*(Q[:,:2]-m).T).max()]
        for p in V:
            for l,x in r: w=Q[:,:2]+rot(Q[:,3],l[None])[:,0]-p[:2]; c,n=np.cos(p[3]),np.sin(p[3]); d=np.minimum(d,np.hypot(np.maximum(abs(w@[c,n])-2.42,0),np.maximum(abs(w@[-n,c])-.98,0))-x+99*(abs(Q[:,2]-p[2])>3))
        return d
    def spot(s,g,Q):
        r=max(c[2]+np.hypot(*c[:2]) for c in s.sh[g[0][0]].cir); o=np.ones(len(Q),bool)
        for p in s.S: d=Q[:,:2]-p[:2]; c,n=np.cos(p[3]),np.sin(p[3]); a=np.maximum(abs(d[:,0]*c+d[:,1]*n)-2.42,0); b=np.maximum(abs(-d[:,0]*n+d[:,1]*c)-.98,0); o&=(np.hypot(a,b)>r+.6)|(abs(Q[:,2]-p[2])>3)
        return o
    def good(s,g):
        k,i=g[0]; a,b,_,_,_=s.err(g,s.pos[k][i:i+1]); return a[0]<=CEN and b[0]<=COR
    def fix(s,me,g):
        """返回 做法 与 失败原因"""
        k,i=g[0]; P=s.pos[k][i:i+1].copy(); 
        sw=s.boxhit(g,P,True,True)[0]
        if s.good(g) and not s.boxhit(g,P)[0] and not sw: return "合格",""
        was=s.good(g); h0=s.boxhit(g,P)[0]; tilt=.08 if k.startswith(("F_planter","F_bus")) else .07 if k.startswith("F_table") else 0; A0=s.org[k][i:i+1]; base=s.room(me,g,P)[0]; line=[x[0] for x in s.far(g,P)]; sp0=s.spot(g,P)[0]
        def ok(Q,strict=True): a,b,c,t,m=s.err(g,Q); return (a<=CEN-HYS/2)&(b<=COR-HYS/2),c,t,m
        def flat():
            for pt in(0,tilt) if tilt else(0,):
                Q=s.level(g,P*[1,1,1,1,0],pt)
                if ok(Q)[0][0] and (h0 or not s.boxhit(g,Q)[0]): s.move(g,Q[0]); return "调高" if not Q[0,4] else "调高加俯仰"
        if not was and not sw and (r:=flat()): return r,""
        t0=s.err(g,P)[3]; may={2,3,5}|({int(x) for x in np.unique(t0)}-{1,-1}); why=collections.Counter()
        T=[0] if k.startswith("F_bus") else [0,.25,-.25,.5,-.5,.9,-.9,np.pi/2] if not k.startswith("F_table") else [0,.3,-.3,.6,-.6,.95,-.95,1.3,-1.3]
        for R,st in((1.2,.1),(2.5,.17),(5.,.25),(9.,.4))[:3 if k.startswith('F_bus') else 4]:
            q=np.arange(-R,R+.01,st); X,Y=[v.ravel() for v in np.meshgrid(q,q,indexing="ij")]; m=np.hypot(X,Y)<=R; X,Y=X[m],Y[m]; x0,y0=A0[0,0]+X,A0[0,1]+Y; o=s.down(x0,y0,np.full(len(X),P[0,2]+.8+.1*R),np.full(len(X),P[0,2]-.8-.1*R)); m=(o[:,0]>0)&np.isin(o[:,3].astype(int),list(may)); x0,y0,z=x0[m],y0[m],o[m,1]
            if not len(x0): why["近处没有铺装"]+=1; continue
            n=len(T); Q=np.c_[np.repeat(x0,n),np.repeat(y0,n),np.repeat(z,n)-s.sh[k].z0,np.tile(P[0,3]+np.array(T),len(x0)),np.zeros(n*len(x0))]; Q=np.vstack([s.level(g,Q,pt) for pt in((0,tilt) if tilt else(0,))]); m,c4,t,mc=ok(Q)
            m&=np.isin(t.astype(int),list(may)).all(1)
            if not m.any(): why["%.1f m 内没有够平的铺装"%R]+=1; continue
            Q,c4,mc=Q[m],c4[m],mc[m]; f=s.far(g,Q); m=np.all([a>=min(b,l)-1e-3 for a,b,l in zip(f,line,(1.5,.5,.3))],0)&(s.spot(g,Q)|(not sp0))
            if not m.any(): why["会压到行人路线、车流或赛道"]+=1; continue
            Q,c4,mc=Q[m],c4[m],mc[m]; near_=np.hypot(Q[:,0]-A0[0,0],Q[:,1]-A0[0,1])<.6; rm=s.room(me,g,Q); m=((rm>=.03)|near_&(rm>=min(base,.03)-1e-3)&(base>-.6))&(s.car(g,Q)>=.55)      # 原来就挤着的只许在 0.6 m 内维持现状
            if not m.any(): why["旁边的物件挤满"]+=1; continue
            Q,c4,mc=Q[m],c4[m],mc[m]; m=~s.boxhit(g,Q)&~s.boxhit(g,Q,True,True); f=m&~s.boxhit(g,Q,True); m=f if f.any() else m
            if not m.any(): why["会插进墙或台阶"]+=1; continue
            Q,c4,mc=Q[m],c4[m],mc[m]; c=np.hypot(Q[:,0]-A0[0,0],Q[:,1]-A0[0,1])+.25*abs(ang(Q[:,3]-P[0,3]))+.6*(c4>COR)+.3*(mc>CEN)+4*abs(Q[:,4]); j=np.argmin(np.round(c,4)); s.move(g,Q[j]); return "挪位",""
        if (Q:=s.wide(me,g,P,line,sp0,tilt)) is not None: s.move(g,Q); return "远挪",""
        if was: return "合格",("碰着封口墙" if sw else "原本就压着墙或台阶")+"，周围没有空位"
        if sw and (r:=flat()): return r,""                              # 碰着封口墙又挪不开的，至少原地放平
        Q=s.level(g,P*[1,1,1,1,0],tilt); a,b,_,_,_=s.err(g,Q); a0,b0,_,_,_=s.err(g,P)
        if (a[0]<a0[0]-.01 or b[0]<b0[0]-.01) and a[0]<=a0[0]+1e-3 and b[0]<=b0[0]+.02: s.move(g,Q[0])
        return "没解决",list(why)[-1] if why else "未知"
    def lane(s,p):
        """站亭沿哪条线挪：同层最近的车流线，没有车流的支路用行人线。依次返回 (线上各点、切向、站亭在线上的序号)"""
        O=[]
        for A,B,H in((s.C.car,7.5,1.3),(s.C.car,7.5,2.6),(s.C.route,14.,2.),(s.C.walk,4.,1.3)):
            j=np.flatnonzero((np.hypot(*(A[:,:2]-p[:2]).T)<B)&(abs(A[:,2]-p[2])<H))
            if not len(j): continue
            j=j[np.argmin(np.hypot(*(A[j,:2]-p[:2]).T))]; e=np.flatnonzero(np.linalg.norm(np.diff(A[:,:3],axis=0),axis=1)>1.2)+1; i=np.searchsorted(e,j,"right"); a,b=(e[i-1] if i else 0),(e[i] if i<len(e) else len(A)); a,b=max(a,j-WIDE["F_bus"]*2-4),min(b,j+WIDE["F_bus"]*2+5); L=A[a:b,:3]; T=np.gradient(L[:,:2],axis=0); T=np.stack([np.convolve(np.pad(T[:,x],3,"edge"),np.ones(7)/7,"valid") for x in(0,1)],1); O.append((L,T/np.maximum(np.linalg.norm(T,axis=1),1e-9)[:,None],j-a))
        return O
    def wide(s,me,g,P,line,sp0,tilt):
        k=g[0][0]
        for r in(s.lane(P[0]) if k.startswith("F_bus") else [None]):
            for l in(line,(line[0],min(line[1],.04 if k.startswith("F_bus") else .1),line[2])):                             # 第二遍：离行人线的距离放到与其他站亭、桌子现状相同，外形按放宽 6 cm 的盒子查
                if (q:=s.wide1(me,g,P,l,tilt,r,l is not line)) is not None: return q
        return None
    def wide1(s,me,g,P,line,tilt,r,loose):
        """近处放不下的再往远找：桌子 25 m、电动车花箱等 15 m；站亭沿同一条路同一侧 40 m，左侧（长椅前方）朝路"""
        k,i=g[0]; f=next(x for x in KIND if k.startswith(x)); A0=s.org[k][i]; R=WIDE[f]; G=[]
        if f=="F_bus":
            L,T,j=r; w=P[0,:2]-L[j,:2]; o=T[j,0]*w[1]-T[j,1]*w[0]; u=np.arctan2(T[j,1],T[j,0]); y=u+np.round(ang(P[0,3]-u)/np.pi)*np.pi; q=np.arange(0,len(L)); a,d,t=[x.ravel() for x in np.meshgrid(q,np.sign(o)*(abs(o)+np.r_[np.arange(-.8,2.6,.1)]),[0,.035,-.035,.07,-.07],indexing="ij")]; a=a.astype(int); X=np.c_[L[a,0]-T[a,1]*d,L[a,1]+T[a,0]*d,L[a,2],np.arctan2(T[a,1],T[a,0])+y-u+t]; h=2.
        else:
            q=np.arange(-R,R+.01,.4 if R>20 else .3); a=np.arange(-3,4)*.35 if f!="F_table" else np.arange(-4,5)*.3; x,y,t=[v.ravel() for v in np.meshgrid(q,q,a,indexing="ij")]; m=np.hypot(x,y)<=R; X=np.c_[A0[0]+x,A0[1]+y,np.full(len(x),P[0,2]),P[0,3]+t][m]; h=3.5
        X=X[np.hypot(*(X[:,:2]-A0[:2]).T)<=R]; o=s.down(X[:,0],X[:,1],X[:,2]+h,X[:,2]-h); m=(o[:,0]>0)&np.isin(o[:,3].astype(int),PAVED)&(o[:,2]>.985); X,o=X[m],o[m]
        if not len(X): return None
        X=np.c_[X[:,:2],o[:,1]-s.sh[k].z0,X[:,3],np.zeros(len(X))]; c=np.hypot(*(X[:,:2]-A0[:2]).T)+.5*abs(ang(X[:,3]-P[0,3])); X=X[np.argsort(np.round(c,4),kind="stable")]
        for n in range(0,len(X),4000):                                                  # 由近及远分批，找到就停
            for pt in(0,tilt) if tilt else(0,):
                Q=s.level(g,X[n:n+4000],pt); a,b,c4,t,mc=s.err(g,Q); m=(a<=CEN-HYS/2)&(b<=COR-HYS/2)&np.isin(t.astype(int),PAVED).all(1); Q=Q[m]
                for F in(lambda Q:np.all([a>=min(b,l)-1e-3 for a,b,l in zip(s.far(g,Q),line,(1.5,.5,.3))],0)&s.spot(g,Q)&s.stay(Q),lambda Q:(s.room(me,g,Q)>=.05)&(s.car(g,Q)>=.55),lambda Q:~s.boxhit(g,Q,not loose)&~s.boxhit(g,Q,True,True)):
                    if len(Q): Q=Q[F(Q)]
                for q in Q[:400]:
                    if s.free(me,g,q): return q
        return None
    def stay(s,Q):
        """落点在可停留面里（不在重置区）"""
        if s.Z is None: return np.ones(len(Q),bool)
        W,H,ox,oy,st,za,cap=s.Z; x,y=np.floor((Q[:,0]-ox)/2).astype(int),np.floor((-Q[:,1]-oy)/2).astype(int); c=y*W+x; return np.array([((z+.3>za[st[i]:st[i+1]]-1)&(z<za[st[i]:st[i+1]]+cap[st[i]:st[i+1]])).any() for i,z in zip(c,Q[:,2])],bool)
    def cut(s,a,b):
        """两件小件的真实网格是否互相穿插（边穿三角形）"""
        def T(k,i): p=s.pos[k][i]; v=s.mesh[k]*[.01,-.01,.01]; c,n,cp,sp=np.cos(p[3]),np.sin(p[3]),np.cos(p[4]),np.sin(p[4]); x,z=v[...,0]*cp-v[...,2]*sp,v[...,0]*sp+v[...,2]*cp; return np.stack([x*c-v[...,1]*n,x*n+v[...,1]*c,z],-1)+(p[:3]-s.pos[a[0]][a[1]][:3])
        A,B=T(*a),T(*b)
        for A,B in((A,B),(B,A)):
            E=np.concatenate([A[:,[0,1]],A[:,[1,2]],A[:,[2,0]]]); lo,hi=B.min((0,1)),B.max((0,1)); E=E[(E.max(1)>lo).all(1)&(E.min(1)<hi).all(1)]
            if not len(E): continue
            lo,hi=E.min((0,1)),E.max((0,1)); B=B[(B.max(1)>lo).all(1)&(B.min(1)<hi).all(1)]
            for c in range(0,len(B),200):
                t=B[c:c+200]; o,d=E[:,:1],(E[:,1]-E[:,0])[:,None]; e1,e2=(t[:,1]-t[:,0])[None],(t[:,2]-t[:,0])[None]; h=np.cross(d,e2); q=(e1*h).sum(-1); q=np.where(abs(q)<1e-12,np.nan,q); w=o-t[None,:,0]; u=(w*h).sum(-1)/q; r=np.cross(w,e1); v=(d*r).sum(-1)/q; k=(e2*r).sum(-1)/q
                if ((u>=0)&(v>=0)&(u+v<=1)&(k>=0)&(k<=1)).any(): return True
        return False
    SM=("F_scoot","F_bike","F_bin")
    def free(s,me,g,q):
        """小件放在 q 时，真实网格不碰其他小件"""
        k,i=g[0]
        if not k.startswith(s.SM): return True
        keep=s.pos[k][i].copy(); s.pos[k][i]=q; c=s.X; o={int(x) for x in s.own[np.flatnonzero((abs(c[:,:2]-q[:2]).max(1)<2.6)&(abs(c[:,3]-q[2])<1.5))]}-{-1,me}; r=not any(s.cut(g[0],s.G[x][0]) for x in sorted(o) if s.G[x][0][0].startswith(s.SM)); s.pos[k][i]=keep; return r
    def apart(s):
        """电动车、单车、垃圾桶互相穿插的，把后一件就近挪开；返回挪动的组号"""
        N=[]; SM=s.SM
        for me,g in enumerate(s.G):
            if not g[0][0].startswith(SM): continue
            p=s.pos[g[0][0]][g[0][1]]; j=s.XT.query_ball_point(p[:2],2.6); o=sorted({int(x) for x in s.own[j]}-{-1,me}); o=[x for x in o if x<me and s.G[x][0][0].startswith(SM) and abs(s.pos[s.G[x][0][0]][s.G[x][0][1]][2]-p[2])<1.5]
            if not any(s.cut(g[0],s.G[x][0]) for x in o): continue
            q=s.wide(me,g,p[None].copy(),[x[0] for x in s.far(g,p[None])],True,0)
            if q is None: print("   穿插未解",g[0]); continue
            print("   分开",*g[0],p[:3].round(1).tolist(),"→",q[:3].round(1).tolist(),"%.1f m"%np.hypot(*(q-p)[:2])); s.move(g,q); N.append(me)
        return N
    def move(s,g,q):
        """按写盘精度取整后落位"""
        k,i=g[0]; M=[(kk,p[0]) for kk,p in s.parts(g,q[None])]
        for (kk,j),(_,p) in zip(g,M): s.pos[kk][j]=p
        s.sync(g)
    def save(s,D):
        """只写动过的实例"""
        for k in s.sh:
            P,O=s.pos[k],s.org[k]; j=np.flatnonzero(abs(P-O).max(1)>1e-6); A=s.I[k]; p=P[j]; A[j,:5]=np.c_[p[:,0]*100,-p[:,1]*100,p[:,2]*100,-np.degrees(p[:,3]),np.degrees(p[:,4])]
        t=D/"city_inst.tmp"; cb.write_inst(t,s.I); t.replace(D/"city_inst.bin")
    def table(s):
        R={}
        for g in s.G:
            c,k,b,_=s.ground(g,s.pos[g[0][0]][g[0][1]][None]); a=np.cumsum([0]+[len(s.sh[x[0]].pt) for x in g])
            for n,(kk,_i) in enumerate(g): t="H_sit" if n else next(x for x in KIND if kk.startswith(x)); R.setdefault(t,[]).append((abs(c[0,n]),abs(k[0,a[n]:a[n+1]]).max(),abs(b[0,4*n:4*n+4]).max()))
        return {k:np.array(v) for k,v in R.items()}
def show(R,t):
    print(t); Z=np.zeros(5,int)
    for k in NAME:
        v=R[k]; x=np.array([len(v),(v[:,0]>.08).sum(),(v[:,0]>CEN+1e-3).sum(),(v[:,1]>COR+1e-3).sum(),(v[:,2]>COR+1e-3).sum()]); Z+=x; print("  %-5s 共%5d 中心>8cm%4d 中心>3cm%4d 最大%.3f | 接触点>8cm%4d 最大%.2f | 外框四角>8cm%4d"%(NAME[k],*x[:3],v[:,0].max(),x[3],v[:,1].max(),x[4]))
    print("  合计 共%d 中心>8cm %d 中心>3cm %d 接触点>8cm %d 外框四角>8cm %d"%tuple(Z))
def main():
    D=Path(next(a for a in sys.argv[1:] if a[0]!="-")); Y=Yard(D); raw={k:v.copy() for k,v in Y.org.items()}; now=Y.pos; Y.pos={k:v.copy() for k,v in raw.items()}; show(Y.table(),"修前"); Y.pos=now
    if Y.lone: print("找不到桌子的食客",Y.lone)
    if "-m" in sys.argv: return
    st={}; why={}
    for it in range(6):
        ch=0
        for me,g in enumerate(Y.G):
            b=Y.pos[g[0][0]][g[0][1]].copy(); r,w=Y.fix(me,g); why[me]=(r,w); moved=abs(Y.pos[g[0][0]][g[0][1]]-b).max()>1e-6; ch+=moved
            if moved and r!="合格": st[me]=r if st.get(me) not in("挪位","远挪") else "远挪" if r=="远挪" else st[me]
        print("第",it+1,"遍 改动",ch,flush=True)
        if not ch: break
        q=lambda P:np.c_[P[:,0]*100,-P[:,1]*100,P[:,2]*100,-np.degrees(P[:,3]),np.degrees(P[:,4])].astype("f4")
    print("小件互相穿插，挪开",len(n_:=Y.apart())); st.update({m:"远挪" for m in n_}); show(Y.table(),"修后"); cn=collections.defaultdict(collections.Counter); D_=[]
    for me,g in enumerate(Y.G):
        k,i=g[0]; f=next(x for x in KIND if k.startswith(x)); cn[f][why[me][0] if why[me][0]=="没解决" else st.get(me,"不动")]+=1
        if st.get(me)=="远挪": print("   远挪",k,i,raw[k][i,:3].round(1).tolist(),"→",Y.pos[k][i,:3].round(1).tolist(),"%.1f m"%np.hypot(*(Y.pos[k][i]-raw[k][i])[:2]))
        if st.get(me) in("挪位","远挪"): D_.append(np.hypot(*(Y.pos[k][i]-raw[k][i])[:2]))
    for f,c in cn.items(): print("  ",NAME[f],dict(c))
    if D_: print("挪动距离 中位 %.2f 最大 %.2f m"%(np.median(D_),max(D_)))
    print("没解决：",collections.Counter((NAME[next(x for x in KIND if Y.G[m][0][0].startswith(x))],w) for m,(r,w) in why.items() if r=="没解决")); print("压着墙或台阶但已落地：",collections.Counter(w for r,w in why.values() if r=="合格" and w!="")); print("仍碰着封口墙：",[(*g[0],Y.pos[g[0][0]][g[0][1]][:3].round(1).tolist()) for g in Y.G if Y.boxhit(g,Y.pos[g[0][0]][g[0][1]][None],True,True)[0]])
    for m,(r,w) in why.items():
        if r=="没解决": k,i=Y.G[m][0]; p=Y.pos[k][i]; a,b,_,_,_=Y.err(Y.G[m],p[None]); print("   ",k,i,p[:3].round(1).tolist(),"中心%.2f 接触点%.2f"%(a[0],b[0]),w)
    if "-n" in sys.argv: return
    Y.save(D)
if __name__=="__main__": main()
