"""小地图、大地图与导航的数据：从真实道路、江面、楼体轮廓、轻轨生成两个紧凑文件（文件内为引擎坐标系，单位米：x 东、y 南、z 上；脚本内部一律 x 东、y 北）。
  roadnet.bin  行车线图：每条路按行进方向拆成车道线，路口连线逐条验证（整条曲线留 1.2 m 余量落在同一层路面内），标高取自实际路面网格
  map.bin      矢量底图：江面、等高线、楼体轮廓、道路、路口铺面、轻轨、地名。矢量绘制，任意缩放都清晰，常驻约 1 MB
用法：python stage3/scripts/make_map.py [--src 含 stage0、stage1 的工程目录] [--data Content/Data 目录] [--png 核对图]
改过路面网格（city_mesh.bin）或路网后重跑即可；同样输入得到同样输出。"""
import sys,os,struct,pickle,time,argparse,collections; import numpy as np; import shapely
from shapely.geometry import Polygon,LineString,Point,box; from shapely.ops import unary_union,polylabel; from shapely.prepared import prep
from scipy.spatial import cKDTree; from scipy.ndimage import gaussian_filter,label; from scipy.sparse import csr_matrix; from scipy.sparse.csgraph import connected_components,dijkstra
sys.dont_write_bytecode=True; T0=time.time(); ROOT=os.path.abspath(os.path.join(os.path.dirname(__file__),"../.."))
A=argparse.ArgumentParser(); A.add_argument("--src",default=ROOT); A.add_argument("--data",default=ROOT+"/SpeedAwakening/Content/Data"); A.add_argument("--png",default=""); A.add_argument("--cache",default=""); A.add_argument("--hump",type=float,default=.24); A=A.parse_args(); A.data=os.path.abspath(A.data)+"/"
for k in("png","cache"): setattr(A,k,os.path.abspath(getattr(A,k)) if getattr(A,k) else "")
say=lambda *a:print("%5.1fs"%(time.time()-T0),*a,flush=True)

# ---------------------------------------------------------------- 路网：与 gen_city.py 用同一段代码得到道路段 RD 与路口铺面 JN
def roads():
    if A.cache and os.path.exists(A.cache): return pickle.load(open(A.cache,"rb"))
    os.chdir(A.src); sys.path[:0]=[ROOT+"/stage2/scripts","stage1/scripts","stage0/scripts"]; g={"__name__":"make_map"}; s=open(ROOT+"/stage2/scripts/gen_city.py").read(); exec(s[:s.index("exec(src);")],g); exec(g["src"],g); exec(open(ROOT+"/stage2/scripts/junctions.py").read(),g)
    q=dict(RD=[{k:d[k] for k in("n","P","Z","W","closed")} for d in g["RD"]],JN=[(J["pg"],J["z"]) for J in g["JN"]],rp=g["rp"],rz=g["rz"])
    if A.cache: pickle.dump(q,open(A.cache,"wb"))
    return q
with np.errstate(all="ignore"): Q=roads()
RD,JN,rp,rz=Q["RD"],Q["JN"],Q["rp"],Q["rz"]; say("道路段",len(RD),"路口铺面",len(JN))
b=open(A.data+"city_mesh.bin","rb").read(); o=8; MESH={}
for _ in range(struct.unpack_from("<i",b,4)[0]):
    n=b[o:o+48].split(b"\0")[0].decode(); ns=struct.unpack_from("<i",b,o+56)[0]; o+=60
    keep=n.startswith(("W_road","W_junction","W_terrain","S_","L_station","L_sail","J_"))
    for _ in range(ns):
        nv,nt=struct.unpack_from("<ii",b,o+48); o+=56
        if keep: V=np.frombuffer(b,"<f4",nv*3,o).reshape(-1,3).astype(float)*[.01,-.01,.01]; F=np.frombuffer(b,"<i4",nt*3,o+nv*36).reshape(-1,3); MESH.setdefault(n,[]).append(V[F])
        o+=nv*36+nt*12
MESH={k:np.vstack(v) for k,v in MESH.items()}; del b; say("网格读入",len(MESH))

class Surf:
    """三角形集合的竖直取高：给定平面点与参考标高，返回最接近参考标高的面"""
    def __init__(s,T):
        a=(T[:,1,0]-T[:,0,0])*(T[:,2,1]-T[:,0,1])-(T[:,1,1]-T[:,0,1])*(T[:,2,0]-T[:,0,0]); s.T=T[abs(a)>1e-4]; s.t=shapely.STRtree(shapely.polygons(np.concatenate([s.T[:,:,:2],s.T[:,:1,:2]],1)))
    def all(s,p):
        i,j=s.t.query(shapely.points(p),predicate="intersects"); t=s.T[j]; q=p[i]; d=(t[:,1,0]-t[:,0,0])*(t[:,2,1]-t[:,0,1])-(t[:,1,1]-t[:,0,1])*(t[:,2,0]-t[:,0,0])
        u=((q[:,0]-t[:,0,0])*(t[:,2,1]-t[:,0,1])-(q[:,1]-t[:,0,1])*(t[:,2,0]-t[:,0,0]))/d; v=((t[:,1,0]-t[:,0,0])*(q[:,1]-t[:,0,1])-(t[:,1,1]-t[:,0,1])*(q[:,0]-t[:,0,0]))/d; return i,t[:,0,2]+u*(t[:,1,2]-t[:,0,2])+v*(t[:,2,2]-t[:,0,2])
    def near(s,p,z):
        i,h=s.all(p); e=abs(h-z[i]); o_=np.lexsort((e,i)); i,h=i[o_],h[o_]; f=np.r_[True,i[1:]!=i[:-1]] if len(i) else []; r=np.full(len(p),np.nan); r[i[f]]=h[f]; return r
    def seat(s,p,z):
        """车轮真正压着的面：同层若叠着两张铺面，取上面那张（相差不到 1 m）"""
        r=s.near(p,z); i,h=s.all(p); m=(h>r[i])&(h<r[i]+1.); np.maximum.at(r,i[m],h[m]); return r
    def top(s,p): i,h=s.all(p); r=np.full(len(p),-1e9); np.maximum.at(r,i,h); return r
ROAD=Surf(np.vstack([v for k,v in MESH.items() if k.startswith(("W_road","W_junction"))])); GROUND=Surf(MESH["W_terrain"]); say("路面三角形",len(ROAD.T))

# ---------------------------------------------------------------- 车道线。单行与否由车流环线决定：只有一个方向有车的就是单行
def loops():
    b=open(A.data+"city_move.bin","rb").read(); nl,nt=struct.unpack_from("<ii",b,4); o=12; L=[]
    for _ in range(nl): n=struct.unpack_from("<i",b,o)[0]; L.append(np.frombuffer(b,"<f4",n*3,o+4).reshape(-1,3)*[.01,-.01,.01]); o+=4+n*12
    car=set()
    for _ in range(nt):
        nm=b[o:o+48].split(b"\0")[0].decode(); m=struct.unpack_from("<i",b,o+48)[0]; o+=52
        if nm.startswith("T_"): car|={struct.unpack_from("<i",b,o+24*i)[0] for i in range(m)}
        o+=24*m
    P,D=[],[]
    for l in sorted(car):
        q=L[l]; d=np.diff(q,axis=0); s=np.linalg.norm(d,axis=1); k=s>1e-3; m=np.maximum((s/2).astype(int),1)
        for a,e,c,g in zip(q[:-1][k],d[k],m[k],s[k]): t=(np.arange(c)+.5)/c; P.append(a+t[:,None]*e); D.append(np.tile(e[:2]/max(np.hypot(*e[:2]),1e-9),(c,1)))
    return np.vstack(P),np.vstack(D),len(car)
LP,LD,nc=loops(); LT=cKDTree(LP*[1,1,2.])
def tang(P,closed):
    T=np.roll(P,-1,0)-np.roll(P,1,0) if closed else np.gradient(P,axis=0); return T/np.maximum(np.hypot(*T.T),1e-9)[:,None]
def flow(P,Z,T):
    """每点 6 m 内同层车流中，顺向与逆向各占多少"""
    f=np.zeros(2); near=LT.query_ball_point(np.c_[P,Z*2.],6.)
    for i,c in enumerate(near):
        if c: d=LD[c]@T[i]; f+=[(d>.8).any(),(d<-.8).any()]
    return f/len(P)
# 实车核对表：引擎里把最低的车逐点摆到车道线与连线上（-SAMapTest=fit -SAMapFit=文件），碰护栏墙柱、摆不稳或托底的点。每行：类别 序号 x y z 方向 碰到什么
FIT=os.path.join(ROOT,"stage3/data/nav_fit.txt"); FT=[l.split() for l in open(FIT,encoding="utf8")] if os.path.exists(FIT) else []; say("实车核对表",len(FT))
class Bad:
    def __init__(s,rows): s.p=np.array([[float(v) for v in l[2:6]] for l in rows]).reshape(-1,4); s.t=cKDTree(s.p[:,:3]) if len(s.p) else None
    def hit(s,P,yaw,r=.45):
        o=np.zeros(len(P),bool)
        if s.t is None: return o
        for i,c in enumerate(s.t.query_ball_point(P,r)): o[i]=any(np.cos(s.p[k,3]-yaw[i])>.95 for k in c)
        return o
# 障碍：街具、施工封路件、护栏的真实外廓。级别 1 轻件（护栏桩、单车、桌椅，尽量让开），2 撞上过不去（电杆、灯杆、树、站台、护栏），3 封路件（J_ 开头，任何情况都不许穿过）
class Obst:
    LIGHT=("F_post","F_chevron","F_bike","F_scoot","F_table","F_goods","F_bin","F_planter","F_bulbs")
    def __init__(s):
        b=open(A.data+"props.bin","rb").read(); o=8; Pr={}; pg=[]; lo=[]; hi=[]; s.nm=[]; lv=[]
        for _ in range(struct.unpack_from("<i",b,4)[0]):
            n=b[o:o+32].split(b"\0")[0].decode(); m=struct.unpack_from("<i",b,o+40)[0]; o+=44; Pr[n]=[]
            for _ in range(m):
                x,y,z,h=struct.unpack_from("<3fi",b,o+36); o+=52
                for _ in range(h): k=struct.unpack_from("<i",b,o)[0]; Pr[n].append((np.frombuffer(b,"<f4",k*3,o+4).reshape(-1,3)+[x,y,z])*[.01,-.01,.01]); o+=4+12*k
        for n,t in MESH.items():
            if n.startswith("J_") and n not in Pr: Pr[n]=[t.reshape(-1,3)]     # 封路件还没有碰撞数据时用网格外廓
        Pr["T_car"]=[np.array([(x,y,z) for x in(-2.35,2.35) for y in(-.92,.92) for z in(0,1.45)])]
        b=open(A.data+"city_inst.bin","rb").read(); o=8
        for _ in range(struct.unpack_from("<i",b,4)[0]):
            n=b[o:o+48].split(b"\0")[0].decode(); k=struct.unpack_from("<i",b,o+48)[0]; q=np.frombuffer(b,"<f4",k*11,o+52).reshape(-1,11); o+=52+44*k; H=Pr.get(n) or (Pr["T_car"] if n.startswith("T_") else None)
            if not H: continue
            v=3 if n.startswith("J_") else 1 if n.startswith(s.LIGHT) else 2; y=-np.radians(q[:,3]); c,e=np.cos(y),np.sin(y)
            for h in H:
                if h[:,2].min()>1.5 or h[:,2].max()<.2: continue
                h0,h1=h[:,2].min(),h[:,2].max(); h=h[h[:,2]<2.2] if (h[:,2]<2.2).sum()>2 else h; u=np.array(shapely.convex_hull(shapely.multipoints(h[:,:2])).buffer(.01).exterior.coords)
                w=np.stack([u[:,0]*c[:,None]-u[:,1]*e[:,None],u[:,0]*e[:,None]+u[:,1]*c[:,None]],2)+(q[:,:2]*[.01,-.01])[:,None]; pg.append(shapely.polygons(w)); lo.append(q[:,2]*.01+h0); hi.append(q[:,2]*.01+h1); lv.append(np.full(k,v)); s.nm+=[n]*k
        b=open(A.data+"guards.bin","rb").read(); o=8; G=[]
        for _ in range(struct.unpack_from("<i",b,4)[0]):
            m=struct.unpack_from("<i",b,o+32)[0]; o+=36
            for _ in range(m): k=struct.unpack_from("<i",b,o)[0]; G.append(np.frombuffer(b,"<f4",k*5,o+4).reshape(-1,5)[:,[0,1,4]]*[.01,-.01,.01]); o+=4+20*k
        G=[q for q in G if len(q)>1]; pg.append(np.array([LineString(q[:,:2]).buffer(.15,cap_style="flat") for q in G])); lo.append(np.array([q[:,2].min()-.1 for q in G])); hi.append(np.array([q[:,2].max()+.9 for q in G])); lv.append(np.full(len(G),2)); s.nm+=["护栏"]*len(G)
        if os.path.exists(A.data+"spots.txt"):                                # 停车点上停着的车：导航线不从车身上过
            for w in(l.split() for l in open(A.data+"spots.txt",encoding="utf-8")):
                if len(w)<5 or w[0][0]=="#": continue
                x,y,z,h=map(float,w[1:5]); u=np.array([np.cos(np.radians(h)),np.sin(np.radians(h))]); v=np.array([-u[1],u[0]]); p=np.array([x,y]); pg.append(np.array([Polygon([p+u*2.3+v*.92,p+u*2.3-v*.92,p-u*2.3-v*.92,p-u*2.3+v*.92])])); lo.append(np.array([z])); hi.append(np.array([z+1.3])); lv.append(np.array([2])); s.nm.append("停着的车")
        s.pg,s.lo,s.hi,s.lv=(np.concatenate(x) for x in(pg,lo,hi,lv)); s.t=shapely.STRtree(s.pg); say("障碍",len(s.pg),"其中封路件",int((s.lv==3).sum()))
    def hit(s,P,close=False):
        """折线 P（n,3）逐段：车身半宽 0.95 m（封路件按 1.3 m）范围内的最高障碍级别"""
        L=shapely.linestrings(np.stack([P[:-1,:2],P[1:,:2]],1)); o=np.zeros(len(L),int); i,j=s.t.query(L,predicate="dwithin",distance=1.3); d=shapely.distance(L[i],s.pg[j]); z0,z1=np.minimum(P[:-1,2],P[1:,2])[i],np.maximum(P[:-1,2],P[1:,2])[i]
        m=(s.lo[j]<z0+1.5)&(s.hi[j]>z1+.22)&((d<.95)|(s.lv[j]==3)); np.maximum.at(o,i[m],s.lv[j[m]]); s.last=[(s.nm[y],tuple(P[x].round(1))) for x,y in zip(i[m],j[m]) if s.lv[y]>1]; return o
OB=Obst()
belly=lambda l:l[6].startswith(("W_road","W_junction","摆不稳")); soft=lambda l:l[6]=="街具"; BLANE=Bad([l for l in FT if l[0]=="道" and not soft(l)]); BHARD=Bad([l for l in FT if l[0]=="连" and not belly(l) and not soft(l)]); BSOFT=Bad([l for l in FT if l[0]=="连" and belly(l)])
LANES=[]; ONE=[]; LCUT=[]; LCLOSE=[]                                                            # 车道：road,dir,pos(n,3),tan,w
for r,d in enumerate(RD):
    P,Z,W=(np.asarray(d[k],float) for k in"PZW"); T=tang(P,d["closed"]); f,bk=flow(P,Z,T); one=f>.6 and bk<.05; ONE.append(one); n_=np.c_[-T[:,1],T[:,0]]
    for s in((1,) if one else (1,-1)):
        off=0 if one else W*.23; off=np.broadcast_to(off,len(P))*1.; yw=np.arctan2(T[:,1]*s,T[:,0]*s)
        fac=np.ones(len(P)); sh=np.zeros(len(P)); k=np.arange(len(P)); near=lambda m:np.abs(k[:,None]-np.nonzero(m)[0]).min(1)
        def lay():
            X=P-n_*((off*fac+sh)*s)[:,None]; z=ROAD.seat(X,Z); bad=~(abs(z-Z)<1.6); z=np.where(bad,Z,z); o=OB.hit(np.c_[X,z]); lv=np.zeros(len(P),int); lv[:-1]=o; lv[1:]=np.maximum(lv[1:],o); return X,z,bad,np.maximum(lv,2*BLANE.hit(np.c_[X,z],yw))
        X,z,bad,lv=lay()
        for to in((.7,.4,.1) if not one else ()):                            # 被电杆、护栏挡着的车道点逐级向路中间让；轻件只让一级
            m=(lv>=(1 if to==.7 else 2))&(lv<3)                                # 封路件不是让的问题，那里直接断开
            if not m.any(): break
            fac=np.minimum(fac,np.interp(near(m),[2,8],[to,1.])); X,z,bad,lv=lay()
        for to in((.9,-.9) if one else ()):                                  # 单行道走正中，两边都可以让
            m=lv>=2
            if m.any(): old=sh,X,z,bad,lv; sh=sh+np.interp(near(m),[2,8],[to,0]); X,z,bad,lv=lay(); (sh,X,z,bad,lv)=(sh,X,z,bad,lv) if (lv>=2).sum()<(old[4]>=2).sum() else old
        for grp in (np.split(q,np.nonzero(np.diff(q)>5)[0]+1) if len(q:=np.nonzero(lv==2)[0]) and not one else ()):      # 还挡着的逐处左右试：护栏头伸进路口、旁边又立着杆子时，从哪边的空当过由真实外廓说了算
            tg=np.zeros(len(P),bool); tg[grp]=True; dn=near(tg); old=(lv>=2).sum(),0,None
            for w0,w1 in((2,8),(4,14)):
                for to in(.6,-.6,1.2,-1.2,1.8,-1.8,2.4,-2.4,3.,-3.,3.6,-3.6,4.2,-4.2,5.,-5.):
                    k0=sh; tot=np.clip(off*fac+sh+np.interp(dn,[w0,w1],[to,0]),-(W/2-1.05),W/2-1.05); sh=tot-off*fac; c_=lay(); q_=(c_[3]>=2).sum()
                    if q_<old[0]: old=q_,to,(sh,*c_)
                    sh=k0
                if old[0]==0: break
            if old[2]: sh,X,z,bad,lv=old[2]
        hit=lv>=2; LCLOSE.append((lv>=3)[::s])
        LCUT.append(hit[::s]); a=np.c_[X,z][::s]; LANES.append(dict(r=r,s=s,P=a,T=T[::s]*s,W=W[::s],c=d["closed"],bad=int(bad.sum())))
SO=np.cumsum([0]+[len(l["P"]) for l in LANES]); SP=np.vstack([l["P"] for l in LANES]); ST=np.vstack([l["T"] for l in LANES]); SR=np.concatenate([np.full(len(l["P"]),l["r"]) for l in LANES]); SL=np.concatenate([np.full(len(l["P"]),i) for i,l in enumerate(LANES)]); NS=len(SP)
say("车流环线",nc,"单行",[RD[r]["n"] for r in range(len(RD)) if ONE[r]],"车道",len(LANES),"状态点",NS,"找不到路面的点",sum(l["bad"] for l in LANES))
for r in(1,3,7,9,10):
    R=np.frombuffer(open(A.data+f"route{r}.bin","rb").read(),"<f4",-1,8).reshape(-1,5)[:,:3]*[.01,-.01,.01]; t=tang(R[:,:2],True); k0=cKDTree(SP[SR==0]); dd,ii=k0.query(R); m=dd<3; say("路线",r,"在单行环线上顺行 %d 点，逆行 %d 点"%(((t[m]*ST[SR==0][ii[m]]).sum(1)>.5).sum(),((t[m]*ST[SR==0][ii[m]]).sum(1)<-.5).sum()))

# ---------------------------------------------------------------- 路口连线：三次曲线，最小半径与路面余量都要过关
RQ=[]                                                                       # 各路逐段四边形，带标高
for r,d in enumerate(RD):
    P,Z,W=(np.asarray(d[k],float) for k in"PZW"); T=tang(P,d["closed"]); n_=np.c_[-T[:,1],T[:,0]]*(W/2)[:,None]; l,q=P+n_,P-n_; m=len(P) if d["closed"] else len(P)-1; j=np.arange(m); k=(j+1)%len(P); RQ.append((shapely.polygons(np.stack([l[j],l[k],q[k],q[j],l[j]],1)),(Z[j]+Z[k])/2))
QA=np.concatenate([a for a,_ in RQ]); QZ=np.concatenate([z for _,z in RQ]); QA=np.where(shapely.is_valid(QA),QA,shapely.convex_hull(QA)); QT=shapely.STRtree(QA); JT=shapely.STRtree([p for p,_ in JN]); JZ=np.array([z for _,z in JN])
tt=np.linspace(0,1,25)[:,None]; H0,H1,H2,H3=(1-tt)**3,3*tt*(1-tt)**2,3*tt**2*(1-tt),tt**3; LINK=[]
IX=np.arange(NS)-SO[SL]; IM=np.diff(SO)[SL]; FREE=(IM<12)|np.array([l["c"] for l in LANES])[SL]            # 掉头点以外的端头几米不做连线端点，否则从掉头出来到不了
def resample(P,st):
    L=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; n=max(int(np.ceil(L[-1]/st)),1); q=np.linspace(0,L[-1],n+1); return np.c_[[np.interp(q,L,P[:,k]) for k in range(P.shape[1])]].T
def link(a,b,xy,pen,kind):
    q=resample(xy,.5); L=np.r_[0,np.cumsum(np.hypot(*np.diff(q,axis=0).T))]; zr=SP[a,2]+(SP[b,2]-SP[a,2])*L/L[-1]; z=ROAD.seat(q,zr); ok=np.isfinite(z)&(abs(z-zr)<1.6)
    if not ok.all() or abs(np.diff(z)).max()>.16: return None              # 0.5 m 内高差超过 16 cm 是台阶
    i,k=int(SL[a]),int(SL[b]); ex=np.vstack([SP[max(a-1,SO[i])][None],np.c_[q,z],SP[min(b+1,SO[k+1]-1)][None]]); f=resample(ex,.25); f=ROAD.seat(f[:,:2],f[:,2]); hump=np.nanmax(f[5:-5]-(f[10:]+f[:-10])/2,initial=0) if len(f)>11 else 0      # 连同两头各一段车道：轴距 2.5 m 的车骑过坡顶时，车腹处路面高出前后轮连线多少
    if hump>A.hump: return None                                                 # 托底搁住，哪辆车都过不去
    pen+=max(hump-.07,0)*2000+(4000 if hump>.19 else 1000 if hump>.13 else 0)                       # 0.13 m 以上最低的车会托底（测试驾驶员开 M3 GTR 实测），除非别无他路，否则不走
    q=resample(np.c_[q,z],1.5); q,z=q[:,:2],q[:,2]; L=np.r_[0,np.cumsum(np.hypot(*np.diff(q,axis=0).T))]
    if kind==0: d=np.diff(q,axis=0); h=np.unwrap(np.arctan2(d[:,1],d[:,0])); ds=np.hypot(*d.T); pen+=max(6.5-1/max((abs(np.diff(h))/((ds[1:]+ds[:-1])/2)).max(initial=0),.01),0)*40      # 半径不到 6.5 m 一把打不过来
    lv=int(OB.hit(np.vstack([SP[max(a-1,SO[i])][None],np.c_[q,z],SP[min(b+1,SO[k+1]-1)][None]])).max())
    if lv==3: return None                                                    # 封路处不许穿过
    pen+=(0,40,6000)[lv]
    f=resample(np.c_[q,z],.5); d=np.gradient(f[:,:2],axis=0); yw=np.arctan2(d[:,1],d[:,0])
    if BHARD.hit(f,yw).any(): pen+=2000                                      # 有别的弯法就换一条，实在没有才留着
    elif BSOFT.hit(f,yw).any(): pen+=600
    return dict(a=int(a),b=int(b),P=np.c_[q,z],L=float(L[-1]),cost=float(L[-1]+pen),k=kind)
tried=0; SHUT=np.concatenate(LCLOSE); WIDE=np.concatenate([np.convolve(x,np.ones(5),"same")>0 if len(x)>5 else x for x in LCLOSE])                                         # 封路处的点一开始就不参与连线
for tier,(rmin,room) in enumerate(((6.,1.2),(4.6,1.05))):
    have={(SL[l["a"]],SL[l["b"]],l["j"]) for l in LINK}
    for j,(pg,zj) in enumerate(JN):
        area=pg.buffer(26); i=QT.query(area); i=i[abs(QZ[i]-zj)<4.6]; pp=[JN[k][0] for k in JT.query(area) if abs(JZ[k]-zj)<4]; U=unary_union([q.buffer(.08) for q in QA[i]]+[q.buffer(.12) for q in pp]); shapely.prepare(U)
        S=np.nonzero(abs(SP[:,2]-zj)<4.6)[0]; S=S[shapely.dwithin(pg,shapely.points(SP[S,:2]),26)]; S=S[~WIDE[S]]                                    # 封路前留出掉头的地方，连线不接到掉头点之后
        if len(S)<2: continue
        X,Y=np.meshgrid(np.arange(len(S)),np.arange(len(S)),indexing="ij"); a,c=S[X.ravel()],S[Y.ravel()]; d=SP[c,:2]-SP[a,:2]; D=np.hypot(*d.T); m=(SR[a]!=SR[c])&(D>5)&(D<44)&(abs(SP[a,2]-SP[c,2])<4)&((IX[a]>=2)|FREE[a])&((IX[c]<=IM[c]-3)|FREE[c]); a,c,d,D=a[m],c[m],d[m],D[m]
        m=((d*ST[a]).sum(1)>.02*D)&((d*ST[c]).sum(1)>.02*D); a,c,D=a[m],c[m],D[m]
        if not len(a): continue
        h=(D*.42)[:,None]; p0,p3=SP[a,:2],SP[c,:2]; C=H0*p0[:,None]+H1*(p0+ST[a]*h)[:,None]+H2*(p3-ST[c]*h)[:,None]+H3*p3[:,None]; e=np.diff(C,axis=1); s=np.hypot(e[...,0],e[...,1]); an=np.arctan2(e[...,1],e[...,0]); da=(np.diff(an,axis=1)+np.pi)%(2*np.pi)-np.pi; k=(abs(da)/np.maximum((s[:,1:]+s[:,:-1])/2,1e-6)).max(1); L=s.sum(1); tot=abs(da).sum(1)
        m=(k<1/rmin)&(tot<2.9); a,c,C,L,k,tot=a[m],c[m],C[m],L[m],k[m],tot[m]; score=L-(c-SO[SL[c]])*3.+(a-SO[SL[a]])*3.+np.maximum(12-1/np.maximum(k,1e-3),0)*1.5+tot*2
        grp=collections.defaultdict(list)
        for q in np.argsort(score):
            g_=(SL[a[q]],SL[c[q]])
            if (*g_,j) not in have and len(grp[g_])<160: grp[g_].append(q)
        for g_,qs in grp.items():
            keep=None
            for q in qs:
                tried+=1
                if not U.contains(LineString(C[q]).buffer(room,cap_style="flat",quad_segs=2)): continue
                l=link(a[q],c[q],C[q],tot[q]*3+(15 if tier else 0),0)
                if not l: continue
                l["j"]=j; keep=l if keep is None or l["cost"]<keep["cost"] else keep
                if l["cost"]<l["L"]+(50 if len(qs)<40 else 500): break
            if keep: LINK.append(keep)
    say("第",tier+1,"档路口连线",len(LINK),"试算",tried)
best={}                                                                     # 同一对车道、位置几乎相同的重复连线只留最短的
for l in sorted(LINK,key=lambda l:l["cost"]):
    if not any(abs(l["a"]-m["a"])<6 and abs(l["b"]-m["b"])<6 for m in best.get((SL[l["a"]],SL[l["b"]]),[])): best.setdefault((SL[l["a"]],SL[l["b"]]),[]).append(l)
LINK=[l for v in best.values() for l in v]
LI={(l["r"],l["s"]):i for i,l in enumerate(LANES)}; out=np.zeros(NS,bool); out[[l["a"] for l in LINK]]=True; nu=0
for i,l in enumerate(LANES):                                                 # 掉头：车流也只在路段两端掉头。断头处代价小，其余地方代价大
    if ONE[l["r"]] or l["c"]: continue
    m=len(l["P"]); k=LI[l["r"],-l["s"]]; g=None; shut=SHUT; z=np.nonzero(shut[SO[i]+m//2:SO[i+1]])[0]; top=m-3 if not len(z) else m//2+int(z[0])-3      # 末端封了路，就在封路处之前掉头
    for e in range(max(top,0),max(top-24,-1),-1):
        if g and e<=top-14: break                                               # 越靠端头越好，免得把端头附近的岔路甩在掉头点后面；近处实在没有才往远找
        a,c=SO[i]+e,SO[k]+m-1-e
        if shut[a] or shut[c] or np.hypot(*(SP[a,:2]-SP[c,:2]))<2: continue        # 两条车道并到一起的窄处掉不了头
        dead=len(z)>0 or not out[SO[i]+max(m-9,0):SO[i]+m].any(); p,q=SP[a,:2],SP[c,:2]; ce=(p+q)/2; u=(p-ce); v=ST[a]*np.hypot(*u); t=np.linspace(0,np.pi,9)[:,None]; h=link(a,c,ce+u*np.cos(t)+v*np.sin(t),60. if dead else 150.,1)
        if h and (g is None or h["cost"]<g["cost"]): g=h
        if g and g["cost"]<400: break
    if g: LINK.append(g); nu+=1
    else: say("  不能掉头",RD[l["r"]]["n"],l["s"])
def graph(L):
    a=[];c=[];w=[]
    for i,l in enumerate(LANES): m=len(l["P"]); j=np.arange(m if l["c"] else m-1); a.append(SO[i]+j); c.append(SO[i]+(j+1)%m); w.append(np.linalg.norm(l["P"][(j+1)%m]-l["P"][j],axis=1)+ROUGH[SO[i]+(j+1)%m]*1500.)
    a=np.concatenate(a+[[l["a"] for l in L]]).astype(int); c=np.concatenate(c+[[l["b"] for l in L]]).astype(int); w=np.concatenate(w+[[l["cost"] for l in L]]); k=~(CUT[a]|CUT[c]); return csr_matrix((w[k],(a[k],c[k])),shape=(NS,NS))
ROUGH=np.concatenate(LCUT); say("难走的车道点",int(ROUGH.sum()),dict(collections.Counter(RD[SR[i]]["n"] for i in np.nonzero(ROUGH)[0]))); CUT=np.concatenate(LCLOSE); say("封路挡住的车道点",int(CUT.sum()),dict(collections.Counter(RD[SR[i]]["n"] for i in np.nonzero(CUT)[0])))                                                        # 车道端头几米里有 0.4 m 以上的台阶（路口铺面压在路面上）：台阶以外那几个点不许走
for i,l in enumerate(LANES):
    m=len(l["P"])
    for j in [*range(min(4,m-1)),*range(max(m-5,4),m-1)]:
        q=resample(l["P"][j:j+2],.25); z=ROAD.seat(q[:,:2],q[:,2])
        if np.nanmax(abs(np.diff(z)),initial=0)>.4:
            if j<m/2: CUT[SO[i]:SO[i]+j+1]=True
            else: CUT[SO[i]+j+1:SO[i+1]]=True
            say("  端头台阶",RD[l["r"]]["n"],l["s"],j,m)
STUCK=0
for l in LINK:
    if l["cost"]>l["L"]+5500: STUCK+=1; OB.hit(l["P"]); say("  躲不开的障碍",RD[SR[l["a"]]]["n"],"->",RD[SR[l["b"]]]["n"],l["k"],OB.last[:2])
LINK=[l for l in LINK if not CUT[l["a"]] and not CUT[l["b"]]]                # 撞硬障碍的连线：去掉后连通不受影响就去掉
def main_n(L): _,q=connected_components(graph(L),directed=True,connection="strong"); return np.bincount(q).max()
n0=main_n(LINK); hard=[l for l in LINK if l["cost"]>l["L"]+5500]; ks=[l for l in LINK if l["cost"]<=l["L"]+5500]
if main_n(ks)>=n0-40: LINK=ks; say("去掉撞障碍的连线",len(hard),"主连通块",n0,"->",main_n(ks))
else:
    for l in hard:
        q=[m for m in LINK if m is not l]
        if main_n(q)>=n0-12: LINK=q; say("去掉撞障碍的连线",RD[SR[l["a"]]]["n"],"->",RD[SR[l["b"]]]["n"])
nu=sum(l["k"]==1 for l in LINK)
G=graph(LINK); nc_,lab=connected_components(G,directed=True,connection="strong"); big=np.bincount(lab).argmax(); say("路口连线",len(LINK)-nu,"掉头",nu,"最大强连通 %d / %d 点（%.1f%%）"%((lab==big).sum(),NS,(lab==big).mean()*100))
if STUCK: print("不成立：有 %d 处路口转向被障碍挡死"%STUCK); sys.exit(1)
if (lab==big).mean()<.97: print("不成立：路网被切断，主连通块不到 97%，多半是封路件放到了通车的路上"); sys.exit(1)
for i,l in enumerate(LANES):
    k=lab[SO[i]:SO[i+1]]!=big
    if k.any(): w=np.nonzero(k)[0]; say("  不在主连通块",i,l["r"],RD[l["r"]]["n"],l["s"],"%d/%d 点 [%d..%d]"%(k.sum(),len(k),w[0],w[-1]))
MAIN=lab==big
if A.cache: pickle.dump(dict(LANES=LANES,LINK=LINK,SO=SO,SP=SP,MAIN=MAIN,ONE=ONE),open(A.cache+".net","wb"))

# ---------------------------------------------------------------- 路网文件
HILL=lambda p,z:GROUND.near(p,z+400)                                         # 取最高的地面
def tunnel(P): h=GROUND.top(P[:,:2]); return h>P[:,2]+4.5
def nice(n):
    n=n.replace("(虚构)","").replace("(移植)","").replace("对岸·","")
    return {"旗舰":"李子坝环线","上清寺—体育路连接":"上清寺连接路","汇流螺旋塔":"螺旋塔","隧道接陕西路":"陕西路匝道"}.get(n,n if n.endswith("匝道") else n.split("·")[0])
NM=[nice(d["n"]) for d in RD]; uf=np.array([tunnel(SP[a:a+4096]) for a in range(0,NS,4096)],dtype=object); TUN=np.concatenate(list(uf)).astype(bool); s8=lambda t,n:t.encode()[:n].ljust(n,b"\0")
with open(A.data+"roadnet.bin","wb") as f:
    gp=np.vstack([l["P"] for l in LINK]); f.write(struct.pack("<4s5i",b"SAN1",len(RD),len(LANES),NS,len(LINK),len(gp)))
    for r,n in enumerate(NM): f.write(struct.pack("<48sii",s8(n,48),int(ONE[r]),int(RD[r]["closed"])))
    for i,l in enumerate(LANES): f.write(struct.pack("<4i",l["r"],SO[i],len(l["P"]),int(l["c"])))
    f.write(np.c_[SP*[1,-1,1],np.concatenate([l["W"] for l in LANES])].astype("<f4").tobytes()); f.write((MAIN.astype("u1")|(TUN.astype("u1")<<1)|(ROUGH.astype("u1")<<2)).tobytes())
    g0=0
    for l in LINK: f.write(struct.pack("<ii2f3i",l["a"],l["b"],l["L"],l["cost"],l["k"],g0,len(l["P"]))); g0+=len(l["P"])
    f.write((gp*[1,-1,1]).astype("<f4").tobytes())
say("roadnet.bin %.0f KB"%(os.path.getsize(A.data+"roadnet.bin")/1e3),"隧道内状态点",int(TUN.sum()))

# ---------------------------------------------------------------- 底图
def tris(pg):
    """单个多边形（可带洞）剪耳三角化，面积核对"""
    pg=shapely.geometry.polygon.orient(pg,1.); R=[np.array(pg.exterior.coords)[:-1]]+sorted([np.array(q.coords)[:-1] for q in pg.interiors],key=lambda q:-q[:,0].max()); P=R[0]
    for h in R[1:]:                                                         # 洞用一条互相看得见的桥接进外圈
        k=int(h[:,0].argmax()); d=np.hypot(*(P-h[k]).T)
        for j in np.argsort(d):
            e=LineString([h[k],P[j]])
            if d[j]<1e-9 or pg.buffer(1e-6).contains(e): break
        P=np.vstack([P[:j+1],h[k:],h[:k+1],P[j:]])
    n=len(P); I=list(range(n)); T=[]; cr=lambda a,b_,c:(b_[0]-a[0])*(c[1]-a[1])-(b_[1]-a[1])*(c[0]-a[0]); g=0
    while len(I)>3 and g<2:
        m=len(I); q=P[I]
        for t in range(m):
            a,b_,c=q[t-1],q[t],q[(t+1)%m]; s_=cr(a,b_,c)
            if s_<=1e-9:
                if abs(s_)<=1e-9: I.pop(t); break
                continue
            o_=np.array([k for k in range(m) if k not in(t,(t-1)%m,(t+1)%m)]); z=q[o_]; ins=((b_[0]-a[0])*(z[:,1]-a[1])-(b_[1]-a[1])*(z[:,0]-a[0])>-1e-9)&((c[0]-b_[0])*(z[:,1]-b_[1])-(c[1]-b_[1])*(z[:,0]-b_[0])>-1e-9)&((a[0]-c[0])*(z[:,1]-c[1])-(a[1]-c[1])*(z[:,0]-c[0])>-1e-9)
            ins&=~((z==a).all(1)|(z==b_).all(1)|(z==c).all(1))
            if ins.any(): continue
            T.append((I[t-1],I[t],I[(t+1)%m])); I.pop(t); break
        else: g+=2
    if len(I)==3: T.append(tuple(I))
    ar=sum(abs(cr(P[a],P[b_],P[c]))/2 for a,b_,c in T); return P,np.array(T,int).reshape(-1,3),abs(ar-pg.area)/max(pg.area,1e-6)
WATER,HOUSE,JUNC,CONT,RAIL,ROADS=range(6); SH=[]; worst=0                     # 形状：类型 标志 编号 标高 点 三角形
def poly(kind,pg,z,flag=0,ref=0,tol=0.):
    global worst
    for q in getattr(pg.simplify(tol) if tol else pg,"geoms",[pg.simplify(tol) if tol else pg]):
        if q.geom_type!="Polygon" or q.area<1: continue
        P,T,e=tris(q); worst=max(worst,e if q.area>4 else 0); SH.append((kind,flag,ref,z,P,T))
tv=MESH["W_terrain"]; lo,hi=tv.min((0,1)),tv.max((0,1)); gx,gy=np.arange(lo[0],hi[0]+.1,5.),np.arange(lo[1],hi[1]+.1,5.); XX,YY=np.meshgrid(gx,gy); H=GROUND.top(np.c_[XX.ravel(),YY.ravel()].clip(lo[:2]+.05,hi[:2]-.05)).reshape(XX.shape); say("地形范围",lo.round(),hi.round(),"缺高 %d"%(H<-1e8).sum()); H=np.where(H<-1e8,0,H)
import contourpy
Hs=gaussian_filter(H,1.); cg=contourpy.contour_generator(gx,gy,Hs,fill_type="OuterOffset"); wp=[]; t=tv[(tv[:,:,2].min(1)<0)]; dry=t[:,:,2].max(1)>=0             # 江面：地形三角形在水面以下的部分，岸线就是真实交线
wp=list(shapely.polygons(t[~dry][:,:,:2]))
for q in t[dry]:
    p=[]
    for a_,b_ in((0,1),(1,2),(2,0)):
        u,v=q[a_],q[b_]
        if u[2]<0: p.append(u[:2])
        if (u[2]<0)!=(v[2]<0): p.append(u[:2]+(v[:2]-u[:2])*u[2]/(u[2]-v[2]))
    if len(p)>2: wp.append(Polygon(p))
wp=[q for q in wp if q.area>1e-4]
RIV=unary_union(shapely.set_precision(wp,.001)).buffer(.01).simplify(.3); RIV=unary_union([Polygon(q.exterior,[h for h in q.interiors if Polygon(h).area>400]) for q in getattr(RIV,"geoms",[RIV]) if q.area>2500]); say("江面 %.2f km²"%(RIV.area/1e6))
for x in np.arange(lo[0],hi[0],200.):
    for y in np.arange(lo[1],hi[1],200.): poly(WATER,RIV.intersection(box(x,y,min(x+200,hi[0]),min(y+200,hi[1]))),0.)
def line(kind,P,z,flag=0,ref=0,n=48):
    for a in range(0,len(P)-1,n): SH.append((kind,flag,ref,z,P[a:a+n+1],np.zeros((0,3),int)))
# 江面在地形边界外接着画（只为全图好看，路网与标记都在界内）：各出口沿江的走向延伸，免得江水在图边被直直切断
def mouth(a,b_,v):
    for q in getattr(RIV.intersection(LineString([a,b_])),"geoms",[RIV.intersection(LineString([a,b_]))]):
        if q.geom_type!="LineString" or q.length<20: continue
        p=np.array(q.coords)[[0,-1]]; poly(WATER,Polygon([*p,*(p+v)[::-1]]).buffer(0),0.)
        for c in p:
            if not any(abs(c-e).max()<2 for e in(lo[:2],hi[:2],(lo[0],hi[1]),(hi[0],lo[1]))): line(CONT,np.array([c,c+v]),0.,2)
FAR=2600.; x0,y0,x1,y1=lo[0]+.1,lo[1]+.1,hi[0]-.1,hi[1]-.1; nk=np.array([.59,.81])*FAR
mouth((x0,y0),(x0,y1),np.array([-FAR,0])); mouth((x0,y1),(-300,y1),np.array([0,FAR])); mouth((-300,y1),(x1,y1),nk); mouth((x1,y1),(x1,y0),nk)
if RIV.distance(Point(x0,y1))<1: poly(WATER,box(x0-FAR,y1,x0,y1+FAR),0.)
for q in getattr(RIV,"geoms",[RIV]):
    for r in[q.exterior,*q.interiors]:
        e=r.intersection(box(lo[0]+3,lo[1]+3,hi[0]-3,hi[1]-3)); [line(CONT,np.array(k.coords),0.,2) for k in getattr(shapely.line_merge(e),"geoms",[e]) if len(k.coords)>1]
for lv in np.arange(10,230,10):
    for P in cg.lines(float(lv)):
        q=LineString(P).simplify(1.6)
        if q.length>90: line(CONT,np.array(q.coords),float(lv),int(lv%50==0))
LAY=pickle.load(open(ROOT+"/stage2/data/layout_original.pkl","rb")); BM=Surf(np.vstack([v for k,v in MESH.items() if k.startswith(("S_","L_sail"))])); B=[np.array(q,float) for q,*_ in LAY["rec"]]; NL=[int(x[1]) for x in LAY["rec"]]
c_=np.array([Polygon(q).representative_point().coords[0] for q in B]); up=BM.top(c_); gd=GROUND.top(c_); on=up>gd+2.5; say("布局楼体",len(B),"网格里确有其楼",int(on.sum()),"让位的",int((~on).sum()))
for i in np.nonzero(on)[0]: poly(HOUSE,Polygon(B[i]).buffer(0),float(up[i]-gd[i]),0,i,.3)
for k in("L_station",*sorted(n for n in MESH if n.startswith("L_sail"))):         # 地标：车站与来福士，直接取网格外廓
    t=MESH[k][:,:,:2]; t=t[abs((t[:,1,0]-t[:,0,0])*(t[:,2,1]-t[:,0,1])-(t[:,1,1]-t[:,0,1])*(t[:,2,0]-t[:,0,0]))>.02]; poly(HOUSE,unary_union(shapely.polygons(np.concatenate([t,t[:,:1]],1))).buffer(1.5).buffer(-1.5),float(np.ptp(MESH[k][:,:,2])),1,0,.4)
for r,d in enumerate(RD):                                                    # 道路：左右边缘成对的点，按曲率抽稀，隧道与露天分段
    P,Z,W=(np.asarray(d[k],float) for k in"PZW"); T=tang(P,d["closed"]); n_=np.c_[-T[:,1],T[:,0]]*(W/2)[:,None]; E=np.c_[P+n_,P-n_]
    if d["closed"]: E=np.vstack([E,E[:1]]); Z=np.r_[Z,Z[0]]
    tn=tunnel(np.c_[(E[:,:2]+E[:,2:])/2,Z]); on_=np.zeros(len(E),bool); on_[[0,-1]]=True; st=[(0,len(E)-1)]
    while st:
        a,c=st.pop()
        if c-a<2: continue
        t=(np.arange(a+1,c)-a)[:,None]/(c-a); e=abs(E[a+1:c]-E[a]*(1-t)-E[c]*t).max(1); m=a+1+int(e.argmax())
        if e.max()>.22 or c-a>16: m=m if e.max()>.22 else(a+c)//2; on_[m]=True; st+=[(a,m),(m,c)]
    on_|=np.r_[False,tn[1:]!=tn[:-1]]; ix=np.nonzero(on_)[0]; a=0
    while a<len(ix)-1:
        c=a+1
        while c<len(ix)-1 and ix[c]-ix[a]<24 and tn[ix[c]]==tn[ix[a]]: c+=1
        SH.append((ROADS,int(tn[ix[a]]),r,float(Z[ix[a:c+1]].mean()),E[ix[a:c+1]].reshape(-1,2),np.zeros((0,3),int))); a=c
for p,z in JN: poly(JUNC,p.buffer(.15,join_style="mitre"),float(z),0,0,.05)
line(RAIL,rp[::2],float(rz.mean()),0,0,24); say("三角化最大面积误差 %.1e"%worst)
# 地名：江名放在水面最宽处；路名放在该路露天且离别的路最远的位置
LB=[(3,0.,0.,"李子坝站")]; sc=[np.mean(MESH[n][:,:,:2],(0,1)) for n in MESH if n.startswith("L_sail")]; LB.append((3,*np.mean(sc,0),"来福士"))
big_=max(getattr(RIV,"geoms",[RIV]),key=lambda q:q.area); say("江面范围",np.round(big_.bounds))
for nm,(x0,y0,x1,y1) in{"嘉陵江":(-700,-300,500,900),"长江":(-1700,-800,-1250,900)}.items():
    q=big_.intersection(box(x0,y0,x1,y1)); q=max(getattr(q,"geoms",[q]),key=lambda k:k.area); c=polylabel(q,8.); LB.append((2,c.x,c.y,nm)); say("  ",nm,round(c.x),round(c.y),"离岸 %.0f m"%q.exterior.distance(c))
al=np.vstack([np.asarray(d["P"],float) for d in RD]); ar_=np.concatenate([np.full(len(d["P"]),i) for i,d in enumerate(RD)]); atn=np.concatenate([tunnel(np.c_[np.asarray(d["P"],float),d["Z"]]) for d in RD]); kt=cKDTree(al); done=collections.defaultdict(list)
for r in sorted(range(len(RD)),key=lambda r:-len(RD[r]["P"])):
    n=NM[r]
    if r and (len(RD[r]["P"])*3<240 or n.endswith("匝道") or "回头" in n): continue
    k=np.nonzero(ar_==r)[0]; k=k[len(k)//6:len(k)-len(k)//6:4]; oth=np.array([min([np.hypot(*(al[q]-al[i])) for q in kt.query_ball_point(al[i],70) if ar_[q]!=r]+[70]) for i in k]); oth=oth-atn[k]*(0 if "隧道" in n else 30)
    for i in np.argsort(-oth)[:40]:
        if all(np.hypot(*(al[k[i]]-c))>520 for c in done[n]): done[n].append(al[k[i]]); LB.append((1 if len(RD[r]["P"])*3>550 else 0,*al[k[i]],n)); 
        if len(done[n])>=(3 if r==0 else 2): break
ORD={WATER:0,CONT:1,HOUSE:2,ROADS:3,JUNC:3,RAIL:4}; SH.sort(key=lambda s:(ORD[s[0]],s[3] if ORD[s[0]]==3 else 0))
with open(A.data+"map.bin","wb") as f:
    f.write(struct.pack("<4s2i4f",b"SAB1",len(SH),len(LB),lo[0],-hi[1],hi[0],-lo[1]))
    for k,fl,ref,z,P,T in SH: f.write(struct.pack("<BBhfHH",k,fl,ref,z,len(P),len(T))); f.write((np.asarray(P)*[1,-1]).astype("<f4").tobytes()); f.write(np.asarray(T).astype("<u2").tobytes())
    for k,x,y,n in LB: f.write(struct.pack("<iff36s",k,x,-y,s8(n,36)))
say("map.bin %.0f KB"%(os.path.getsize(A.data+"map.bin")/1e3),{n:(sum(s[0]==k for s in SH),sum(len(s[4]) for s in SH if s[0]==k),sum(len(s[5]) for s in SH if s[0]==k)) for k,n in enumerate(("江面","楼体","路口","等高线","轻轨","道路"))},"地名",len(LB))

# ---------------------------------------------------------------- 自查：随机两点都通；直连与绕行的比例
rs=np.random.default_rng(1); mi=np.nonzero(MAIN)[0]; a=rs.choice(mi,60); D=dijkstra(G,indices=a)[:,rs.choice(mi,400)]; say("随机 24000 对：不通",int(np.isinf(D).sum()),"平均 %.0f m 最远 %.0f m"%(D[np.isfinite(D)].mean(),D[np.isfinite(D)].max()))
if A.png:
    from PIL import Image,ImageDraw
    K=1.6; S_=lambda P:[((p[0]-lo[0])*K,(hi[1]-p[1])*K) for p in P]; im=Image.new("RGB",tuple(((hi-lo)[:2]*K).astype(int)),(16,21,30)); d=ImageDraw.Draw(im); C={WATER:(12,46,62),HOUSE:(44,52,66),JUNC:(150,158,168)}
    for k,fl,ref,z,P,T in SH:
        if k in C: [d.polygon(S_(P[t]),fill=C[k]) for t in T]
        elif k==CONT: d.line(S_(P),fill=((28,36,48),(36,46,60),(30,90,110))[fl],width=1)
        elif k==ROADS: E=P.reshape(-1,2,2); d.polygon(S_(np.vstack([E[:,0],E[::-1,1]])),fill=(80,86,96) if fl else (200,170,120) if ref==0 else (150,158,168))
        else: d.line(S_(P),fill=(60,220,160),width=3)
    for l in LINK: d.line(S_(l["P"][:,:2]),fill=(255,60,150) if l["k"]==0 else (255,200,40),width=1)
    from PIL import ImageFont; ft=ImageFont.truetype("/System/Library/Fonts/PingFang.ttc" if os.path.exists("/System/Library/Fonts/PingFang.ttc") else "/System/Library/Fonts/STHeiti Medium.ttc",26)
    for k,x,y,n in LB: d.text(S_([(x,y)])[0],n,fill=(255,255,255),font=ft,anchor="mm",stroke_width=2,stroke_fill=(0,0,0))
    im.save(A.png)
