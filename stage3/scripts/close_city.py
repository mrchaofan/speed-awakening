"""封路与碰撞分级：close_city.py 输入数据目录 输出数据目录 [-n 只算不写]。可重复执行；在 seal_city.py 之后运行。
1 看着是实体却没有碰撞的补上：桥底、挡墙彩绘、斜拉桥塔、轨道梁、沿街店面（C_shop，与店面同平面）。
2 断头路与没有护栏的路沿，用 roadwork_kit 的施工套件封住；落位按实际三角面求高，不写死。
3 护栏分级写入 guards.bin 尾部 SAGC：0 高能量才断，1 撞不动。临空超过 3 m 的为 1；撞断后能通到建筑、路基内部或地图边缘的也升为 1，反复洪泛直到没有。
4 街具与施工件的类别、断裂能、质量在 props.bin。验收用的冲撞用例写到 <输出>/../../../out/close_tests.txt（-t 可指定）。"""
import sys,struct,math,collections,shutil; sys.path[:0]=["stage3/scripts","stage2/scripts"]
from pathlib import Path
import numpy as np, shapely
from shapely.geometry import Polygon,LineString,Point
from shapely.ops import unary_union,linemerge
from scipy.spatial import cKDTree
import reach_audit as ra
from roadwork_kit import kit,SPEC,atlas
from meshlib import G as Mesh
A=[x for x in sys.argv[1:] if not x.startswith("-")]; IN,OUT=Path(A[0]),Path(A[1]); TST=Path(sys.argv[sys.argv.index("-t")+1]) if "-t" in sys.argv else Path("out"); RAW=Path(sys.argv[sys.argv.index("-r")+1]); DRY="-n" in sys.argv; A=A[:2]
SOLID=dict(W_deck=("Concrete",),W_jdeck=("Concrete",),W_bridge=("Concrete","Plaster","Metal"),L_beam=("Concrete",))
# 各件碰撞盒：中心、尺寸（米，局部系）。水泥墩用竖直面盒，车轮不会顺坡面爬上去
BOX=dict(J_njb=[(0,0,.45,2.0,.50,.90)],J_horse0=[(0,0,.13,1.35,.50,.26),(0,0,.53,1.28,.32,.66)],J_cone=[(0,0,.03,.38,.38,.06),(0,0,.36,.18,.18,.68)],J_rail=[(0,0,.61,2.0,.05,.95),(-.72,0,.03,.05,.64,.06),(.72,0,.03,.05,.64,.06)],J_hoard0=[(0,0,1.05,2.4,.10,2.1),(0,-.72,.1,2.36,.28,.20)],J_sign0=[(0,0,1.0,1.5,.05,.75),(0,-.28,.12,1.1,.60,.24)],J_sign2=[(0,0,1.0,.9,.05,.90),(0,-.28,.12,.66,.60,.24)],J_sign3=[(0,0,1.3,.9,.05,1.8),(0,-.28,.12,.66,.60,.24)],J_turn=[(0,0,.85,1.2,.05,.6),(0,-.28,.12,.9,.60,.24)],J_beacon=[(0,0,.12,.14,.12,.24),(0,0,.37,.18,.10,.30)],J_arrow=[(0,0,1.75,1.5,.10,.88),(0,-.32,.30,1.46,1.0,.60)],J_tower=[(0,0,.72,2.1,1.2,1.0),(-.7,0,3.4,.14,.14,4.4)],J_hut=[(0,0,1.34,6.12,2.55,2.66)],J_pipes=[(0,0,.52,3.0,2.3,1.0),(0,0,1.45,1.9,2.3,.9)],J_pallet=[(0,0,.40,1.2,1.0,.80)])
for a,b in(("J_horse1","J_horse0"),("J_hoard1","J_hoard0"),("J_hoard2","J_hoard0"),("J_sign1","J_sign0")): BOX[a]=BOX[b]
def walk(p):
    b=open(p,"rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; R=[]
    for _ in range(n):
        s=o; nm=b[o:o+48].split(b"\0")[0].decode(); c,na,ns=struct.unpack_from("<iii",b,o+48); o+=60; Q=[]
        for _ in range(ns): q=o; nv,nt=struct.unpack_from("<ii",b,o+48); o+=56+36*nv+12*nt; Q.append((b[q:q+48].split(b"\0")[0].decode(),q,o))
        R.append([nm,c,na,Q,s,o])
    return b,R
def pack(nm,col,na,g):
    q=struct.pack("<48siii",nm.encode(),col,na,len(g.d))
    for m,L in g.d.items():
        o=0;Fs=[]
        for x in L: Fs.append(x[4]+o); o+=len(x[0])
        V,N,U,C=[np.vstack([x[i] for x in L]) for i in range(4)]; F=np.vstack(Fs); q+=struct.pack("<48sii",m.encode(),len(V),len(F))+(V*[100,-100,100]).astype("<f4").tobytes()+(N*[1,-1,1]).astype("<f4").tobytes()+U.astype("<f4").tobytes()+(np.clip(C,0,1)*255).astype("u1").tobytes()+F.astype("<i4").tobytes()
    return q
# ---------- 1 补碰撞 ----------
b,R=walk(IN/"city_mesh.bin"); out=[]; nsol=0
for nm,c,na,Q,s,e in R:
    if nm.startswith("J_") or nm in("C_shop","W_close"): continue
    key=next((k for k in SOLID if nm.startswith(k)),None)
    if key and not c:
        a=[q for q in Q if q[0] in SOLID[key]]; r=[q for q in Q if q[0] not in SOLID[key]]
        if a: out.append(struct.pack("<48siii",nm.encode(),1,1,len(a))+b"".join(b[x:y] for _,x,y in a)); nsol+=1
        if r: out.append(struct.pack("<48siii",("W_trim_"+nm[2:]).encode(),0,na,len(r))+b"".join(b[x:y] for _,x,y in r))
    else: out.append(b[s:e])
I=ra.inst(IN/"city_inst.bin"); I={k:v for k,v in I.items() if not k.startswith("J_")}
sh=I["B_shop"]; g=Mesh()
for a in sh:
    y=-math.radians(a[3]); p=np.array([a[0],-a[1]])/100; u=np.array([math.cos(y),math.sin(y)])*1.65*a[5]; z=a[2]/100; g.quad("Concrete",(*(p+u),z-.3),(*(p-u),z-.3),(*(p-u),z+3.9),(*(p+u),z+3.9))
# 朝外为局部 +y：核对一次绕序
V=g.d["Concrete"][0]; y=-math.radians(sh[0][3]); 
if V[1][0][:2]@[-math.sin(y),math.cos(y)]<0: g.d["Concrete"]=[(v,-n,uv,co,F[:,::-1]) for v,n,uv,co,F in g.d["Concrete"]]
out.append(pack("C_shop",1,0,g)); print("补碰撞 网格",nsol,"店面",len(sh))
# 桥台、挡墙端头与护坡之间的三处夹缝：重力式混凝土挡墙（墙身、压顶、伸缩缝间距 4 m 的扶壁）。起点、终点（UE 朝向米）、底、顶、厚
GAPW=[((-197.4,146.2),(-194.0,141.5),40,51.3,.45),((-194.0,141.7),(-194.0,133.5),40,48.5,.45),((-485.2,-1259.6),(-481.6,-1252.3),92,102.4,1.2),((-482.6,-1252.8),(-478.4,-1252.8),92,102.8,1.2),((-398.9,-1232.6),(-394.6,-1232.6),109,117.6,4.)]
g=Mesh(); cc=(.80,.79,.76,1)
for p,q,z0,z1,t in GAPW:
    p,q=np.array(p)*[1,-1],np.array(q)*[1,-1]; L=np.hypot(*(q-p)); u=(q-p)/L; m=(p+q)/2; y=math.atan2(u[1],u[0]); r=np.array([-u[1],u[0]]); g.box("Concrete",(*m,(z0+z1-.18)/2),(L,t,z1-.18-z0),cc,y,("b",)); g.box("Concrete",(*m,z1-.09),(L+.12,t+.16,.18),(.88,.87,.84,1),y)
    if t<1: k=max(int(L/3),1); [g.box("Concrete",(*(p+u*L*(i+.5)/k+r*e*(t/2+.12)),(z0+z1-.5)/2),(.35,.24,z1-.5-z0),cc,y,("b",)) for i in range(k) for e in(-1,1)]
out.append(pack("W_close",1,1,g))
K=kit(); assert set(K)==set(SPEC)==set(BOX); out+=[pack(k,0,1,g) for k,g in K.items()]; tmp=OUT/"city_mesh.new"; OUT.mkdir(parents=True,exist_ok=True)
with open(tmp,"wb") as f: f.write(struct.pack("<4si",b"SAM1",len(out))); [f.write(x) for x in out]
del out,b
# ---------- 数据与工具 ----------
RM=ra.meshes(tmp); GD,_=ra.guards(IN/"guards.bin"); PR={k:v for k,v in ra.props(IN/"props.bin").items() if not k.startswith("J_")}
OFS={}
def offs(p):
    b=open(p,"rb").read(); o=8
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        m=struct.unpack_from("<i",b,o+40)[0]; o+=44
        for _ in range(m):
            q=b[o:o+32].split(b"\0")[0].decode(); _,x,y,z,h=struct.unpack_from("<4fi",b,o+32); OFS[q]=(x,y,z); o+=52
            for _ in range(h): o+=4+12*struct.unpack_from("<i",b,o)[0]
offs(IN/"props.bin")
def hbox(q): cx,cy,cz,x,y,z=q; return np.array([(cx+i*x/2,-(cy+j*y/2),cz+k*z/2) for i in(-1,1) for j in(-1,1) for k in(-1,1)])*100
for k,(kd,E,ms) in SPEC.items(): PR[k]=(kd,E,[(k,ms,[hbox(q) for q in BOX[k]])])
seg=np.array([q[len(q)//2] for _,L in GD for q in L],float); SE,SD,SZ=seg[:,:2]/100,seg[:,2:4],seg[:,4]/100; own=np.concatenate([np.full(len(L),i) for i,(_,L) in enumerate(GD)])
rts=ra.seeds(IN); mv,use=ra.movers(IN/"city_move.bin"); dens=lambda P,s:np.vstack([np.c_[[np.interp(np.arange(0,L[-1],s),L,P[:,j]) for j in range(3)]].T for L in [np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]]])
CARP=np.vstack([dens(mv[i],.5) for i in use if "T_" in use[i]]); PEDP=np.vstack([dens(mv[i],.4) for i in use if "H_" in use[i]]); RTP=np.vstack([dens(np.vstack([r,r[:1]]),.5) for r in [ra.route(IN/f"route{k}.bin")[:,:3]/100 for k in(1,3,7,9,10)]]); KT=[(cKDTree(CARP[:,:2]),CARP,1.05),(cKDTree(RTP[:,:2]),RTP,1.7),(cKDTree(PEDP[:,:2]),PEDP,.45)]
def world(cls,inst,far=ra.FAR,broken=True): w=ra.World(None,R=RM,I=inst,G=(GD,cls),Pr=PR,broken=broken); w.flood(rts,far); return w
def drop(w):
    dr=np.zeros(len(SE)); bl=np.zeros(len(SE),bool)
    for t in(1.,1.6,2.5,3.5,5,6.5):
        p=SE+SD*t; c=np.floor((p[:,1]-w.oy)/ra.CS).astype(int)*w.W+np.floor((p[:,0]-w.ox)/ra.CS).astype(int); lo,hi=np.searchsorted(w.c,c,"left"),np.searchsorted(w.c,c,"right"); s=np.full(len(p),-9.)
        for i in range(len(p)): z=w.z[lo[i]:hi[i]]; z=z[z<=SZ[i]+1.]; s[i]=z[-1] if len(z) else -9.
        dr=np.maximum(dr,np.where(bl,0,SZ-s)); bl|=s>SZ+.6
    return dr
class Gnd:
    """按三角面精确求高"""
    def __init__(s,w): m=abs(np.cross(w.T[:,3:6]-w.T[:,:3],w.T[:,6:]-w.T[:,:3])); s.T=w.T[m[:,2]>.6*np.linalg.norm(m,axis=1)]; s.c=s.T.reshape(-1,3,3).mean(1); s.r=np.linalg.norm(s.T.reshape(-1,3,3)-s.c[:,None],axis=2).max(1); s.o=None
    def near(s,p): s.S=s.T[np.hypot(*(s.c[:,:2]-p).T)<s.r+22].astype(float)
    def z(s,p,z0,up=.6,dn=3.):
        t=s.S; a=t[:,:3]; u=t[:,3:6]-a; v=t[:,6:]-a; q=p-a[:,:2]; D=u[:,0]*v[:,1]-u[:,1]*v[:,0]; D=np.where(abs(D)<1e-9,1e-9,D); x=(q[:,0]*v[:,1]-q[:,1]*v[:,0])/D; y=(u[:,0]*q[:,1]-u[:,1]*q[:,0])/D; k=(x>=-1e-4)&(y>=-1e-4)&(x+y<=1+1e-4); z=a[k,2]+x[k]*u[k,2]+y[k]*v[k,2]; z=z[(z<z0+up)&(z>z0-dn)]; return z.max() if len(z) else None
KEEP=[]; SPOT=[]
NEW=collections.defaultdict(list); skip=collections.Counter(); rng=np.random.default_rng(2026)
def put(gd,k,p,face,z0,jit=0.,sx=1.,lift=0.,must=False):
    """p：UE 朝向平面坐标（米）；face：正面朝向（UE 平面单位向量）。沿长向取两点求高并俯仰贴地；压到车流、路线、行人就不放"""
    f=np.array(face,float); f/=np.hypot(*f); a=math.atan2(-f[1],f[0])-math.pi/2+rng.uniform(-jit,jit); ux=np.array([math.cos(a),-math.sin(a)]); uy=np.array([-math.sin(a),-math.cos(a)]); B=np.array(BOX[k]); hx=(abs(B[:,0])+B[:,3]/2).max()*sx; y0,y1=(B[:,1]-B[:,4]/2).min(),(B[:,1]+B[:,4]/2).max()
    for t,P,r in KT:
        for i in t.query_ball_point(p,r+3.8):
            if abs(P[i,2]-z0)<2.5: d=P[i,:2]-p; X=max(abs(d@ux)-hx,0); q=d@uy; Y=max(y0-q,q-y1,0)
            else: continue
            if math.hypot(X,Y)<r: skip[k]+=1; return False
    if KEEP:                                                             # 停车点与通道：铺装上不许放任何东西，路缘外侧可以放，但离停着的车至少 0.5 m
        cr=[p+ux*i*hx+uy*y for i in(-1,-.5,0,.5,1) for y in(y0,(y0+y1)/2,y1)]
        for t,P,r in KEEP:
            hit=[c for c in cr for i in t.query_ball_point(c,r) if abs(P[i,2]-z0)<3]
            if hit and any(paved(c,z0) for c in cr): skip[k+"停车点"]+=1; return False
        for q,h,lw in SPOT:
            if abs(q[2]-z0)<3 and any(max(abs((c-q[:2])@h)-lw[0],0)**2+max(abs((c-q[:2])@[-h[1],h[0]])-lw[1],0)**2<.25 for c in cr): skip[k+"停车点"]+=1; return False
    e=min(hx,.9)*.85; za,zb=gd.z(p-ux*e,z0),gd.z(p+ux*e,z0); zc=gd.z(np.array(p),z0)
    if zc is None: skip[k+"无地面"]+=1; return False
    za=zc if za is None else za; zb=zc if zb is None else zb
    if max(abs(za-zc),abs(zb-zc))>.5: skip[k+"不平"]+=1; return False
    NEW[k].append((p[0]*100,p[1]*100,(min(zc,(za+zb)/2)-.008+lift)*100,-math.degrees(a),math.degrees(math.atan2(zb-za,2*e)),sx*100/100,1,1,1,1,1)); return True
# ---------- 2 断头路 ----------
w0=world(np.zeros(len(SE),"u1"),I,broken=False); gd=Gnd(w0); asp=[]
import re
ROAD=[(nm,S["Asphalt"][0]/100,S["Asphalt"][2]) for nm,c,na,S in RM if re.match(r"W_road|W_junction",nm)]; AT=np.vstack([V[F] for _,V,F in ROAD]).astype(float); AC=AT.mean(1)
def paved(p,z): 
    t=AT[(abs(AC[:,:2]-p).max(1)<14)&(abs(AC[:,2]-z)<3)]; return any(Polygon(x[:,:2]).buffer(.02).contains(Point(p)) for x in t)
def spots():
    """停车点（spots.txt，米、y 朝北）：四周 8 m 与到最近比赛路线的整条通道列为禁放区。通道按洪泛的回溯路径取，半宽 1.75 m"""
    f=next((x for x in(IN/"spots.txt",Path("SpeedAwakening/Content/Data/spots.txt")) if x.exists()),None); 
    if not f: print("没有 spots.txt，跳过停车点禁放区"); return
    W=[]
    for l in f.read_text().splitlines():
        t=l.split()
        if len(t)<6: continue
        p=np.array([float(t[1]),-float(t[2]),float(t[3])]); a=-math.radians(float(t[4])); SPOT.append((p,np.array([math.cos(a),math.sin(a)]),(2.35,.95)))
        j=[]                                                             # 车位常贴着路缘，中心格车身圆放不下：取 2.5 m 内最近的可达格
        for dx in np.arange(-2.5,2.6,.5):
            for dy in np.arange(-2.5,2.6,.5):
                c=int((p[1]+dy-w0.oy)//ra.CS)*w0.W+int((p[0]+dx-w0.ox)//ra.CS); lo,hi=np.searchsorted(w0.c,np.array([c,c+1],w0.c.dtype)); j+=[(math.hypot(dx,dy),i) for i in range(lo,hi) if abs(w0.z[i]-p[2])<.6 and w0.fw[i]]
        if not j: raise SystemExit("停车点 %s 开不到比赛路线"%t[0])
        j=[min(j)[1]]
        i=j[0]; q=[]
        while i>=0 and len(q)<20000: q.append(np.r_[w0.xy(np.array([i]))[0],w0.z[i]]); i=int(w0.par[i])
        W+=q[::2]; print("停车点",t[0],"通道 %.0f m"%(np.linalg.norm(np.diff(np.array(q)[:,:2],axis=0),axis=1).sum() if len(q)>1 else 0))
    P=np.array([x[0] for x in SPOT]); KEEP.append((cKDTree(P[:,:2]),P,8.)); W=np.array(W); KEEP.append((cKDTree(W[:,:2]),W,1.75))
spots()
def road_z(p,z):
    """当前路面在 p 处的标高；没有路面就用原值"""
    t=AT[(abs(AC[:,:2]-p[:2]).max(1)<20)&(abs(AC[:,2]-z)<3)]
    if not len(t): return z
    a=t[:,0]; u=t[:,1]-a; v=t[:,2]-a; q=p[:2]-a[:,:2]; D=u[:,0]*v[:,1]-u[:,1]*v[:,0]; D=np.where(abs(D)<1e-9,1e-9,D); x=(q[:,0]*v[:,1]-q[:,1]*v[:,0])/D; y=(u[:,0]*q[:,1]-u[:,1]*q[:,0])/D; k=(x>=-.01)&(y>=-.01)&(x+y<=1.01); h=a[k,2]+x[k]*u[k,2]+y[k]*v[k,2]; return float(h[abs(h-z).argmin()]) if len(h) else z
# 断头段骨架（左右边线成对）。只从刚生成的原始路面（-r 目录）算：那里顶点前半是左边线、后半是右边线，后面各步会重排顶点。平面位置两者相同，标高按当前路面重求
ENDS=[]
def skeleton():
    o=[]; RW=[(nm,S["Asphalt"][0]/100,S["Asphalt"][2]) for nm,c,na,S in ra.meshes(RAW/"city_mesh.bin") if re.match(r"W_road|W_junction",nm)]; T=np.vstack([V[F] for _,V,F in RW]).astype(float); C=T.mean(1)
    on=lambda p,z:any(Polygon(x[:,:2]).buffer(.02).contains(Point(p)) for x in T[(abs(C[:,:2]-p).max(1)<14)&(abs(C[:,2]-z)<3)])
    for nm,V,F in RW:
        if not re.fullmatch(r"W_road\d+",nm): continue
        n=len(V)//2
        for a in(0,-1):
            i=0 if a==0 else n-1; st=1 if a==0 else -1; m=(V[i]+V[i+n])/2; j=i
            while 0<=j+st<n and np.hypot(*((V[j]+V[j+n])/2-m)[:2])<4: j+=st
            d=(m-(V[j]+V[j+n])/2)[:2]; d=d/np.hypot(*d)
            if not on(m[:2]+d*2,m[2]): k=np.arange(i,i+st*min(n,80),st); o.append(dict(road=nm,left=V[k].round(4).tolist(),right=V[k+n].round(4).tolist()))
    return o
SKD=skeleton()
for e in SKD:
    L,R=np.array(e["left"],float),np.array(e["right"],float); n=len(L); V=np.vstack([L,R])
    M=(L+R)/2; dz=np.array([road_z(c*.98+M[min(k+1,n-1)]*.02,c[2])-c[2] for k,c in enumerate(M)]); V[:,2]+=np.r_[dz,dz]; m=(V[0]+V[n])/2; j=next((k for k in range(n) if np.hypot(*(M[k]-M[0])[:2])>=4),n-1); d=(M[0]-M[j])[:2]; d/=np.hypot(*d); ENDS.append((e["road"],0,1,n,V,m,d,float(np.hypot(*(L[0]-R[0])[:2]))))
print("断头段",len(ENDS),"标高改动最大 %.2f m"%max(abs(E[4][0,2]-e["left"][0][2]) for E,e in zip(ENDS,SKD)))
def station_at(E,u):
    """从端头往回 u 米处的断面：中心、朝端头方向、左右向量、宽、标高"""
    nm,i,st,n,V,m,d,w=E; L=(V[:n]+V[n:])/2; j=i; s=0
    while 0<=j+st<n and s<u: s+=np.hypot(*(L[j+st]-L[j])[:2]); j+=st
    k=j-st if j!=i else j+st; t=(L[k]-L[j])[:2]*(1 if j!=i else -1); t/=np.hypot(*t); c=L[j].astype(float); c[:2]-=t*(u-s) ; return c[:2],t,np.array([-t[1],t[0]]),float(np.hypot(*(V[j]-V[j+n])[:2])),float(c[2])
def depth(E):
    """端头往回多深不碰车流与路线"""
    m,d,w=E[5],E[6],E[7]; o=24.
    for tr,P,_ in KT[:2]: q=P[tr.query_ball_point(m[:2],26)]; q=q[abs(q[:,2]-m[2])<4]; v=q[:,:2]-m[:2]; q=-(v@d)[abs(v@[-d[1],d[0]])<w/2+1]; o=min(o,q.min(initial=99)-2.6)
    return o
def row(E,k,u,n,sx=1.,jit=0.,pick=None,face=-1,off=0.,wd=None):
    c,t,r,w,z=station_at(E,u); W=wd or w; o=[]
    for i in range(n): a=-W/2+W*(i+.5)/n+off; q=c+r*a; kk=pick(i) if pick else k; ok=put(gd,kk,q,t*face,z,jit,sx); o.append((q,t,z,ok))
    return o
LOG=[]
for ei,E in enumerate(sorted(ENDS,key=lambda e:e[0])):
    if any(np.hypot(*(q[:2]-E[5][:2]))<9 and abs(q[2]-E[5][2])<3 for q,_,_ in SPOT):   # 端头停着车：封口放在路面端线外侧，铺装全部留空
        c,t,r,w,z=station_at(E,0); gd.near(c); n=round(w/2.12); nh=max(round(w/2.42),1); b0=sum(map(len,NEW.values())); W0=row(E,"J_njb",-.55,n); row(E,"J_hoard1",-1.55,nh,w/nh/2.42)
        for i,(q,tt,zz,ok) in enumerate(W0):
            if ok and i%2==0: put(gd,"J_beacon",q,-tt,zz,lift=.90)
        LOG.append((E[0],[round(float(v),1) for v in E[5]],"停车点端头 外侧封口 墩 %d/%d"%(sum(x[3] for x in W0),n),"件 %d"%(sum(map(len,NEW.values()))-b0))); continue
    D=depth(E); c,t,r,w,z=station_at(E,0); gd.near(c); n=round(w/2.12); nh=max(round(w/2.42),1); sx=w/nh/2.42; b0=sum(map(len,NEW.values())); deep=D>13; base=min(D-2.2,15.) if deep else max(min(D-2.1,2.6),1.95)
    bl=ei%2; hk=lambda i:("J_hoard1" if bl else "J_hoard0") if i%2==(nh//2)%2 else ("J_hoard1" if bl else "J_hoard2")
    R0=row(E,"J_njb",base,n)                                             # 第一道：水泥墩
    row(E,"",base-.95 if not deep else base-1.0,nh,sx,pick=hk)              # 紧贴其后的围挡
    for i,(q,tt,zz,ok) in enumerate(R0):
        if ok and i%2==0: put(gd,"J_beacon",q,-tt,zz,lift=.90)
    if deep:                                                             # 有纵深的：板房、管材、灯塔组成工区，端头再一道水泥墩
        row(E,"J_njb",.7,n); cc,tt,rr,ww,zz=station_at(E,base-4.2); put(gd,"J_hut",cc-rr*(ww/2-3.6),-tt,zz,.02); cc,tt,rr,ww,zz=station_at(E,base-4.4); put(gd,"J_pipes",cc+rr*(ww/2-2.2),-tt,zz,.05); cc,tt,rr,ww,zz=station_at(E,base-8.2); put(gd,"J_pallet",cc+rr*(ww/2-1.6),-tt,zz,.2); put(gd,"J_pallet",cc+rr*(ww/2-3.2),-tt,zz,.2); put(gd,"J_tower",cc-rr*(ww/2-1.9),-tt,zz,.1)
    front=base+.95                                                       # 迎车面：标志、水马、锥桶
    c2,t2,r2,w2,z2=station_at(E,front)
    if ei%3==0: put(gd,"J_sign0",c2,-t2,z2,.03); [put(gd,"J_horse%d"%(i%2),c2+r2*s*(1.75+i*1.42),-t2,z2,.05) for s in(-1,1) for i in range(int((w2/2-1.9)//1.42)+1) if 1.75+i*1.42<w2/2-.6]
    elif ei%3==1: m=int(w2//1.45); [put(gd,"J_horse%d"%(i%2),c2+r2*(-w2/2+w2*(i+.5)/m),-t2,z2,.04) for i in range(m) if abs(i-(m-1)/2)>.6 or m%2==0]; put(gd,"J_turn",c2,-t2,z2,.03) if m%2 else None
    else: put(gd,"J_arrow",c2-r2*w2*.16,-t2,z2,.02); put(gd,"J_sign0",c2+r2*w2*.22,-t2,z2,.05); [put(gd,"J_cone",c2+r2*a,-t2,z2,.5) for a in np.arange(-w2/2+.5,w2/2,1.15) if abs(a+w2*.16)>1.05 and abs(a-w2*.22)>1.05]
    c3,t3,r3,w3,z3=station_at(E,front+.95); [put(gd,"J_cone",c3+r3*a+t3*rng.uniform(-.15,.15),-t3,z3,.6) for a in np.linspace(-w3/2+.5,w3/2-.5,7) if rng.random()<.8]
    s_=1 if ei%2 else -1; put(gd,"J_sign3",c2-t2*.2+r2*s_*(w2/2-.7),-t2,z2,.04)
    c4,t4,r4,w4,z4=station_at(E,front+17); gd.near(c4)
    for s in(1,-1):
        if put(gd,"J_sign2",c4+r4*s*(w4/2-.62),-t4,z4,.05): put(gd,"J_beacon",c4+r4*s*(w4/2-.25)-t4*.45,-t4,z4)
    LOG.append((E[0],[round(float(v),1) for v in E[5]],"纵深 %.1f"%D,"件 %d"%(sum(map(len,NEW.values()))-b0)))
for l in LOG: print("断头",*l)
def site():
    """端头外侧平整空地上的工区：板房、管材、灯塔、水泥垛。只用没有树、没有别的东西的平地，找不到就不放"""
    P=np.vstack([np.asarray(v)[:,:3] for k,v in I.items() if k[:2] in("V_","F_","M_","H_")])/100; TP=cKDTree(P[:,:2]); done=[]
    for E in ENDS:
        m,d,w=E[5],E[6],E[7]; r=np.array([-d[1],d[0]]); gd.near(m[:2]+d*8); used=[]; o=[]
        for k,(a,b,y),rad in(("J_hut",(3.1,1.7,0),4.),("J_pipes",(1.6,1.3,0),2.4),("J_tower",(1.2,1.0,0),2.),("J_pallet",(.7,.6,0),1.6),("J_pallet",(.7,.6,0),1.6)):
            best=None
            for u in np.arange(2.2,19,.8):
                for v in np.arange(-13,13.1,.8):
                    q=m[:2]+d*u+r*v
                    if any(np.hypot(*(q-x))<R_+rad for x,R_ in used) or (len(used) and np.hypot(*(q-used[0][0]))>12): continue
                    z=[gd.z(q+r*i*a+d*j*b,m[2],2.5,3.5) for i in(-1,0,1) for j in(-1,0,1)]
                    if any(x is None for x in z) or np.ptp(z)>(.55 if k=="J_hut" else .40): continue
                    if any(abs(P[i,2]-z[4])<6 for i in TP.query_ball_point(q,rad+.5)): continue
                    c=u+abs(v)*.6+np.ptp(z)*4
                    if best is None or c<best[0]: best=(c,q,z[4])
            if best is None:
                if k=="J_hut": break
                continue
            q,z=best[1:]
            if put(gd,k,q,-d,z,.04): used.append((q,rad)); o.append(k)
        if o: done.append((E[0],o))
    print("工区",done)
# 原来悬空的黄色导向牌（托它的水马早已丢失）撤掉
CH=I["F_chevron"]; ec=np.array([E[5] for E in ENDS]); kp=np.array([not(((np.hypot(*(ec[:,:2]-q[:2]/100).T)<8)&(abs(ec[:,2]-q[2]/100)<2)).any() and min(abs((q[:2]/100-E[5][:2])@E[6])+(np.hypot(*(q[:2]/100-E[5][:2]))>E[7]/2)*9 for E in ENDS)<.25) for q in CH]); I["F_chevron"]=CH[kp]; print("撤掉悬空导向牌",int((~kp).sum()))
site()
# ---------- 2b 没有护栏的路沿 ----------
def merged(): J={k:v for k,v in I.items()}; J.update({k:np.array(v,"f4") for k,v in NEW.items()}); return J
def loose(w,hard=(1,2)):
    """护栏完好时，从硬路面离开的格"""
    par=w.par; h=np.isin(w.k,hard); f=np.flatnonzero((w.fw>0)&~h&(par>=0)&(w.ds==1)); return f[h[par[f]]]
def edge(cells,z):
    """该处路面边界（米）：附近沥青与人行道并集的外缘中，贴着这些格的部分"""
    c=cells.mean(0); r=np.hypot(*(cells-c).T).max()+6; t=AT[(np.hypot(*(AC[:,:2]-c).T)<r+10)&(abs(AC[:,2]-z)<2.2)]; U=unary_union([Polygon(x[:,:2]).buffer(.05) for x in t]); B=U.boundary.intersection(shapely.MultiPoint(cells).buffer(1.25)); B=linemerge(B) if B.geom_type=="MultiLineString" else B; return [l for l in getattr(B,"geoms",[B]) if l.length>.4],U
for it in range(3):
    w=world(np.zeros(len(SE),"u1"),merged(),broken=False); e=loose(w); p=w.par[e]; xy=w.xy(p); l=ra.cluster(np.c_[xy,w.z[p]*2],3.); tot=0
    for i in range(l.max()+1 if len(l) else 0):
        q=xy[l==i]; z=float(np.median(w.z[p][l==i])); gd.near(q.mean(0)); Ls,U=edge(q,z); k0=len(NEW["J_njb"])
        for ln in Ls:
            m=max(int(math.ceil((ln.length+(.6 if it==0 else 1.6))/2.05)),1); st=ln.length/m
            for j in range(m):
                a,b_=ln.interpolate(j*st),ln.interpolate((j+1)*st); a,b_=np.array(a.coords[0]),np.array(b_.coords[0]); v=b_-a; 
                if np.hypot(*v)<.05: continue
                v/=np.hypot(*v); nn=np.array([-v[1],v[0]]); c=(a+b_)/2; nn=nn if U.contains(Point(c+nn*.4)) else -nn
                zr=gd.z(c+nn*.7,z,3.,3.)   # 坡道上整簇中位标高不可靠，取墩旁路面的
                if zr is None or any(math.hypot(x[0]/100-c[0],x[1]/100-c[1])<1.1 and abs(x[2]/100-zr)<1 for x in NEW["J_njb"]): continue
                for off in(.36,.1,-.15,-.4):
                    zo=gd.z(c+nn*off,zr,.35,.35)
                    if zo is not None and put(gd,"J_njb",c+nn*off,nn,zo): 
                        if len(NEW["J_njb"])%3==1: put(gd,"J_beacon",c+nn*off,nn,zo,lift=.90)
                        break
        if it==0 and len(q)>8: c=q.mean(0); a=np.array(U.representative_point().coords[0])-c; a/=max(np.hypot(*a),1e-6); s=np.array([-a[1],a[0]]); [put(gd,"J_cone",c+a*1.5+s*o,a,z,.6) for o in(-2.6,-1.2,.2,1.6,3.0)]
        k1=len(NEW["J_njb"])-k0; tot+=k1; print("路沿",it,q.mean(0).round(1),round(z,1),"格",len(q),"放墩",k1)
    if not len(l): break
# ---------- 3 护栏分级 ----------
w=world(np.zeros(len(SE),"u1"),merged(),broken=False); dr=drop(w); cls=(dr>3).astype("u1"); n0=int(cls.sum()); T=cKDTree(SE); base=None
def gaps(w): return [(nm,ix) for nm,ix in ra.findings(w) if len(ix)]
def trail(w,i):
    o=[i]
    while w.par[o[-1]]>=0 and w.k[o[-1]]!=1 and len(o)<360: o.append(w.par[o[-1]])
    return np.array(o)
for it in range(16):
    w=world(cls,merged()); F=gaps(w); print("第 %d 轮 撞不动 %d / %d 段；"%(it,cls.sum(),len(cls)),{nm:len(ix) for nm,ix in F})
    if not F: break
    ch=0; left=[]
    for nm,ix in F:
        S=np.zeros(len(w.c),bool); S[ix]=True; p=w.par[ix]; ent=ix[(p>=0)&~S[np.maximum(p,0)]]
        for e in ent[::2] if len(ent)>3 else ent:
            tr=trail(w,e); X=np.c_[w.xy(tr),w.z[tr]]; hit=set()
            for j,q in enumerate(T.query_ball_point(X[:,:2],1.6)): hit|={s for s in q if abs(SZ[s]-X[j,2])<1.6 and not cls[s]}
            if not hit: left.append((nm,X[0].round(1).tolist(),X[-1].round(1).tolist())); continue
            for s in hit: r=np.arange(max(s-5,0),min(s+6,len(cls))); r=r[(own[r]==own[s])]; ch+=int((cls[r]==0).sum()); cls[r]=1
    if not ch: break
for nm,a,b_ in left[:60] if F else []: print("  未封",nm,a,"自",b_)
# 单独夹在中间的短段并入两侧，免得看着、撞着都零碎
for i in range(2,len(cls)-2):
    if not cls[i] and own[i-1]==own[i+1]==own[i] and (cls[max(i-3,0):i]&1).any() and (cls[i+1:i+4]&1).any(): cls[i]=1
fin=world(cls,merged()); FG=gaps(fin); print("最终 缺口",{nm:len(ix)*.25 for nm,ix in FG},"撞不动 %d（其中临空>3 m %d），高能量才断 %d"%(cls.sum(),n0,(cls==0).sum()))
# ---------- 验收用例：以补丁前的城市求缺口与冲撞方向 ----------
def tests():
    I0=ra.inst(IN/"city_inst.bin"); I0={k:v for k,v in I0.items() if not k.startswith("J_")}; R0=[r for r in RM if r[0] not in("C_shop","W_close")]; w=ra.World(None,R=R0,I=I0,G=(GD,np.zeros(len(SE),"u1")),Pr=PR); w.flood(rts); T_=[];cells=[]
    for nm,ix in gaps(w):
        l=ra.cluster(np.c_[w.xy(ix),w.z[ix]])
        for i in range(l.max()+1):
            x=ix[l==i]
            if len(x)<8: continue
            S=np.zeros(len(w.c),bool); S[x]=True; p=w.par[x]; ent=x[(p>=0)&~S[np.maximum(p,0)]]
            if not len(ent): continue
            e=ent[np.argmin(w.ds[ent])]; tr=trail(w,e); h=tr[-1]; o=[h]
            while w.par[o[-1]]>=0 and len(o)<26: o.append(w.par[o[-1]])
            a,c=w.xy(np.array([o[-1]]))[0],w.xy(np.array([tr[max(len(tr)-6,0)]]))[0]; d=c-a
            if np.hypot(*d)<2: continue
            T_.append((*a,float(w.z[o[-1]]),*(d/np.hypot(*d)),nm.replace("/","_"))); cells.append(np.c_[w.xy(x),w.z[x]])
    for E in ENDS:
        for o in(-.3,0,.3): c,t,r,ww,z=station_at(E,12.); T_.append((*(c+r*o*ww),z,*t,"断头_"+E[0])); q=E[5]; cells.append(np.array([[*(q[:2]+E[6]*u),q[2]-dz] for u in(1,2,3) for dz in range(0,12)]))
    TST.mkdir(exist_ok=True,parents=True); (TST/"close_tests.txt").write_text("\n".join("%.2f %.2f %.2f %.4f %.4f %s"%t for t in T_)); C=np.vstack(cells).astype("<f4"); C.tofile(TST/"close_cells.bin"); print("冲撞用例",len(T_),"内部格",len(C))
tests()
if DRY: tmp.unlink(); sys.exit()
if (OUT/"city_mesh.bin").exists() or True: tmp.replace(OUT/"city_mesh.bin")
J=merged()
with open(OUT/"city_inst.bin","wb") as f: f.write(struct.pack("<4si",b"SAI1",len(J))); [f.write(struct.pack("<48si",k.encode(),len(v))+np.asarray(v,"<f4").tobytes()) for k,v in J.items()]
gb=open(IN/"guards.bin","rb").read(); k=gb.rfind(b"SAGC"); gb=gb[:k] if k>0 and k==len(gb)-4-len(cls) else gb; open(OUT/"guards.bin","wb").write(gb+b"SAGC"+cls.tobytes())
with open(OUT/"props.bin","wb") as f:
    f.write(struct.pack("<4si",b"SAPR",len(PR)))
    for nm,(kd,E,sub) in PR.items():
        f.write(struct.pack("<32sifi",nm.encode(),kd,float(E),len(sub)))
        for q,ms,H in sub:
            f.write(struct.pack("<32s4fi",q.encode(),ms,*OFS.get(q,(0,0,0)),len(H)))
            for h in H: h=h-np.array(OFS.get(q,(0,0,0))); f.write(struct.pack("<i",len(h))+h.astype("<f4").tobytes())
for n_ in("city_move","city_path","route1","route3","route7","route9","route10"):
    if IN.resolve()!=OUT.resolve(): shutil.copy2(IN/f"{n_}.bin",OUT/f"{n_}.bin")
# ---------- 分级表 ----------
tab=collections.defaultdict(lambda:[0,0,[]])
for nm,(kd,E,sub) in PR.items():
    c=len(J.get(nm,())); t=tab[kd]; t[0]+=1; t[1]+=c; t[2].append(f"{nm}×{c}")
for kd,nm in((0,"①可撞飞"),(1,"②高能量才断"),(2,"③撞不动")): print(nm,"种",tab[kd][0],"件",tab[kd][1]," ".join(tab[kd][2]))
print("护栏段 ②",int((cls==0).sum()),"③",int(cls.sum()),"跳过",dict(skip))
