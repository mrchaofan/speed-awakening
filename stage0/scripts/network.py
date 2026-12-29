"""路网与 6 条赛事路线的唯一数据源。坐标：李子坝站为原点，米；高度：相对江面(168.0m)。"""
import sys; sys.path.insert(0,"stage0/scripts")
from geo import *
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import gaussian_filter1d
from shapely.geometry import LineString, Point
from shapely.ops import substring
def dens(P,d=4): return resample(P,d)[0]
def chain(*ids):
    out=np.empty((0,2))
    for i in ids:
        P=ways[abs(i)]["p"]; P=P[::-1] if i<0 else P
        out=np.vstack([out,P[1:] if len(out) and np.hypot(*(out[-1]-P[0]))<1 else P])
    return out
def cut(P,a=None,b=None):
    L=LineString(P); s=0 if a is None else L.project(Point(a)); e=L.length if b is None else L.project(Point(b))
    return np.array(substring(L,s,e).coords)
def spline(pts,d=4):
    p=np.array(pts,float); s=np.r_[0,np.cumsum(np.hypot(*np.diff(p,axis=0).T))]
    return dens(CubicSpline(s,p)(np.linspace(0,s[-1],600)),d)
def arc(c,r,a0,a1,n=40): t=np.linspace(a0,a1,n); return np.c_[c[0]+r*np.cos(t),c[1]+r*np.sin(t)]
S={}  # 名称 -> dict(xy,z,real,layer,width)
def add(n,P,anch,layer,width,real=True):
    P=dens(P); s=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]
    f,h=zip(*anch); S[n]=dict(xy=P,s=s,z=PchipInterpolator(np.array(f)*s[-1],h)(s),real=real,layer=layer,width=width)
def frac(P,pt): L=LineString(P); return L.project(Point(pt))/L.length
# ---- 真实道路 ----
BJ=chain(1564776560,177942749)                       # 滨江路西行
A=np.array(cut(BJ,(20,130),(-1006,-297))[0])        # 螺旋匝道起点
i=dens(cut(BJ,A,(-1006,-297))); u=(i[3]-i[0])/np.hypot(*(i[3]-i[0])); nw=np.array([u[1],-u[0]])  # 行进方向右手侧(江侧)
if nw[1]<0: nw=-nw
M=(391,670)
add("滨江路·东段",cut(BJ,M,A),[(0,22),(1,22)],"L0",12)
add("滨江路·中段",cut(BJ,A,(-1006,-297)),[(0,22),(1,22)],"L0",12)
add("滨江路·北段",cut(BJ,(499,852),M),[(0,24),(1,22)],"L0",12)
ZJ=chain(1375058190); R0=30; r1=18
off=LineString(ZJ).distance(Point(A)); C=A+R0*nw; a0=np.arctan2(*(A-C)[::-1])
sgn=1 if np.dot(np.array([-np.sin(a0),np.cos(a0)]),u)>0 else -1
circ=arc(C,R0,a0,a0+sgn*1.5*np.pi); se=-nw
p1=circ[-1]+se*(R0+max(off-r1,4)); c1=p1+u*r1; b0=np.arctan2(*(p1-c1)[::-1]); turn=arc(c1,r1,b0,b0+sgn*np.pi/2,14)
j=LineString(ZJ).interpolate(LineString(ZJ).project(Point(turn[-1]))+25); J=(j.x,j.y)
def xfrac(P,Q):   # P 与 Q 首个交点在 P 上的里程比例（用于让匝道在汇入处与主路等高）
    a,b=LineString(P),LineString(Q); g=a.intersection(b); g=[q for q in getattr(g,"geoms",[g]) if q.geom_type=="Point"]
    f=[a.project(q)/a.length for q in g]; f=[q for q in f if .3<q<.99]; return min(f) if f else .985
JX=(-112.6,-76.6); WZ=(-370,-200)
_HP=np.vstack([circ,turn,[J]])
add("螺旋匝道(虚构)",_HP,[(0,22),(xfrac(_HP,ZJ)*.5,32),(xfrac(_HP,ZJ),42),(1,42)],"L0→L1",10,False)
add("正街·站前段",cut(ZJ,J,JX),[(0,42),(1,44)],"L1",8)
add("正街·桥接段",cut(ZJ,None,J),[(0,42),(1,42)],"L1",9)
add("正街·西段",cut(ZJ,JX,WZ),[(0,44),(1,40)],"L1",9)
add("正街·远西段",chain(1375058190,1375058192)[0:0] if False else cut(chain(1375058190,1375058192),WZ,None),[(0,40),(1,39)],"L1",9)
add("正街·东上行",chain(1564776556),[(0,40),(1,50)],"L1",9)
add("正街·东回头",np.vstack([[(397,521)],spline([(397,521),(408,539),(403,558),(383,563),(367,550),(359,533)]),chain(176482880)]),[(0,50),(1,44)],"L1",9)
add("正街·叠层桥",chain(482911016),[(0,44),(1,42)],"L1",9)
BE=chain(177942748)
add("滨江上正街匝道",chain(482912399,832123490),[(0,22),(1,40)],"L0→L1",9)
add("正街下滨江匝道",chain(482912569,482912402),[(0,46),(1,22)],"L1→L0",9)
JL=np.vstack([chain(-831047033),chain(-60104526)[1:]])
# OSM 折线在真实回头弯处是尖角：用连接上下两条腿的圆弧替代
_f=LineString(JL); _a=_f.project(Point(-446,-282)); _b=_f.project(Point(-441,-314)); _p=np.array(_f.interpolate(_a).coords[0]); _q=np.array(_f.interpolate(_b).coords[0])
_c=(_p+_q)/2; _r=np.hypot(*(_p-_q))/2; _t=np.arctan2(*(_p-_c)[::-1])
JL=np.vstack([np.array(substring(_f,0,_a).coords),arc(_c,_r,_t,_t+np.pi,24)[1:-1],np.array(substring(_f,_b,_f.length).coords)])
an=[((-112,-76),44),((-194,-173),52),((-340,-224),64),((-480,-326),82),((-209,-251),97),((0,-152),108),((173,-79),126),((343,-57),137)]
add("嘉陵新路",JL,[(0,44)]+[(frac(JL,p),h) for p,h in an[1:-1]]+[(1,137)],"L1→L3",10)
add("鹅岭正街",chain(249728670),list(zip(np.linspace(0,1,7),[137,143,155,167,170,173,164])),"L3",10)
_K=chain(60104519); _kf=lambda x,y:frac(_K,(x,y))
add("桂花园路",_K,[(0,52),(_kf(-124,-131),55.0),(_kf(-85,-103),55.4),(_kf(-55,-82),55.2),(_kf(-13,-40),58.6),(_kf(55,9),66.2),(_kf(136,58),77.6),(.5,80),(4/6,82),(5/6,86),(1,89)],"L1→L2",10)   # 先贴坡脚从轻轨下穿过，再爬坡接回原标高
add("健康路",chain(-60104522)[::-1],list(zip(np.linspace(0,1,7),[93,96,100,110,126,135,137])),"L2→L3",9)
add("体育路",chain(60104523),list(zip(np.linspace(0,1,7),[95,97,96,90,85,82,93])),"L2",9)
add("鹅岭正街·西段",chain(1374934374),[(0,164),(1,163)],"L3",10)
add("长江一路",cut(chain(246469318),(301,-428),(-538,-507)),list(zip(np.linspace(0,1,5),[132,133,142,152,163])),"L3",12)
# ---- 虚构连接 ----
b=np.array([(343,-57),(362,-73),(390,-76),(412,-52),(408,-15),(375,30),(315,72),(225,130),(135,165),(*(A-u*R0),)],float)
rv=[(-22,215),(-28,272),(12,340),(72,420),(136,492),(197,560),(262,637),(322,706),(352,727),(384,722),(399,697),M]
add("俯冲高架(虚构)",spline(np.vstack([b,rv])),[(0,137),(.07,145),(.13,143),(.93,23),(1,22)],"L3→L0",12,False)
w0=np.array(S["正街·西段"]["xy"][-1]); hd=w0-S["正街·西段"]["xy"][-6]; hd/=np.hypot(*hd); rn=np.array([hd[1],-hd[0]])  # 右手侧=江侧
_l=LineString(BE); _x=_l.intersection(LineString([w0,w0+rn*250])); w1=np.array(_x.coords[0]); D2=np.hypot(*(w1-w0)); BEp=cut(BE,tuple(w1),(80,177))
_c=(w0+w1)/2; _t=np.arctan2(*(w0-_c)[::-1])
_te=BEp[1]-BEp[0]; _te=_te/np.hypot(*_te); _t=np.linspace(0,1,60)[:,None]; _k=.98*D2   # 切线并入滨江路，不越过中线
_WP=(1-_t)**3*w0+3*(1-_t)**2*_t*(w0+hd*_k)+3*(1-_t)*_t**2*(w1-_te*_k)+_t**3*w1
add("短环西匝道(虚构)",_WP,[(0,40),(1,22)],"L1→L0",10,False)
add("滨江路·东行",BEp,[(0,22),(1,22)],"L0",12)
G=S["桂花园路"]["xy"]; H0=G[np.argmin(np.hypot(*(G-(205,88)).T))]; JP=S["嘉陵新路"]; q=JP["xy"]
m=np.argmin(np.hypot(*(q-(205,-79)).T)); HE=q[m]; rows=np.linspace(H0[1],HE[1],7); rr=(rows[0]-rows[1])/2
XR=[252,250,250]; XL=[182,150,178]; pts=[H0]      # 向东、向西交替的 6 个发卡
for k in range(6):
    east=k%2==0; cx=(XR if east else XL)[k//2]; sg=1 if east else -1
    pts+=list(dens([pts[-1],(cx,rows[k])],10))[1:]+[(cx+sg*rr*np.sin(t),rows[k]-rr+rr*np.cos(t)) for t in np.linspace(.2,np.pi,12)]
zg=np.interp(np.argmin(np.hypot(*(G-H0).T)),range(len(G)),S["桂花园路"]["z"])
add("山腰发卡群(虚构)",np.vstack([pts,[HE]]),[(0,zg),(1,JP["z"][m])],"L2",11,False)
# ---- 路线：(路段, 起点, 终点, 是否反向) ----
def seg(n,a=None,b=None,rev=False):
    d=S[n]; P,zz,w=d["xy"],d["z"],np.full(len(d["xy"]),d["width"],float)
    if rev: P,zz=P[::-1],zz[::-1]
    i=0 if a is None else np.argmin(np.hypot(*(P-a).T)); j=len(P)-1 if b is None else np.argmin(np.hypot(*(P-b).T))
    return P[i:j+1],zz[i:j+1],w[i:j+1],[n]*(j+1-i)
def build(parts,loop):
    X=[seg(*p) if isinstance(p,tuple) else seg(p) for p in parts]
    P=np.vstack([x[0] for x in X]); zz=np.concatenate([x[1] for x in X]); w=np.concatenate([x[2] for x in X]); n=sum([x[3] for x in X],[])
    if loop: P=np.vstack([P,P[:1]]); zz=np.r_[zz,zz[0]]; w=np.r_[w,w[0]]; n=n+[n[0]]
    k=np.r_[True,np.hypot(*np.diff(P,axis=0).T)>.05]; P,zz,w,n=P[k],zz[k],w[k],[a for a,b in zip(n,k) if b]
    s=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; t=np.arange(0,s[-1],3.0)
    md="wrap" if loop else "nearest"; g=lambda v,sig:gaussian_filter1d(np.interp(t,s,v),sig,mode=md)
    x,y,h=g(P[:,0],2),g(P[:,1],2),g(zz,6); nm=[n[min(np.searchsorted(s,q),len(n)-1)] for q in t]
    q=np.c_[x,y]; ds=np.hypot(*np.diff(np.vstack([q,q[:1]]) if loop else q,axis=0).T); S1=np.r_[0,np.cumsum(ds)]
    return dict(xy=q,z=h,s=S1[:len(q)],L=S1[-1],loop=loop,name=nm,w=np.interp(t,s,w))
full=["滨江路·东段","螺旋匝道(虚构)","正街·站前段","嘉陵新路","俯冲高架(虚构)"]
ROUTES={
 "1 李子坝全环":build(full,True),
 "2 李子坝全环·逆向":build([(n,None,None,True) for n in full[::-1]],True),
 "3 滨江短环":build(["滨江路·东行","滨江上正街匝道","正街·东上行","正街·东回头","正街·叠层桥","正街·桥接段","正街·站前段","正街·西段","短环西匝道(虚构)"],True),
 "4 穿楼冲刺":build(full[:4]+[("俯冲高架(虚构)",None,(405,-65))],False),
 "5 山城下山道":build([("鹅岭正街",None,None,True),"俯冲高架(虚构)"],False),
 "6 山腰发卡":build([("桂花园路",None,tuple(H0)),"山腰发卡群(虚构)",("嘉陵新路",tuple(HE),(285,-33))],False)}
# ---- 对岸：朝天门半岛刚体移植（旋转+平移，不镜像不缩放，高度均相对各自江面）----
CLA,CLO=29.5650,106.5830; CKX=111320*math.cos(math.radians(CLA)); ROT=math.radians(186)
_R=np.array([[math.cos(ROT),-math.sin(ROT)],[math.sin(ROT),math.cos(ROT)]]); PC=np.array([-547.,125.]); PT=np.array([-522.,428.])
def ctm2l(P): return (np.atleast_2d(P)-PC)@_R.T+PT
def l2ctm(P): return (np.atleast_2d(P)-PT)@_R+PC
with rasterio.open("stage0/data/cop30_ctm.tif") as _s: CDEM=_s.read(1).astype(float); CINV=~_s.transform
def zctm(P):
    q=l2ctm(P); c,r=CINV*(CLO+q[:,0]/CKX,CLA+q[:,1]/KY); return map_coordinates(CDEM,[r-.5,c-.5],order=1,mode="nearest")-WATER
cw={}
for e in json.load(open("stage0/data/osm_ctm.json"))["elements"]:
    if e["type"]=="way" and e.get("tags",{}).get("highway","").replace("_link","") in R:
        cw[e["id"]]=dict(t=e["tags"],p=np.array([((q["lon"]-CLO)*CKX,(q["lat"]-CLA)*KY) for q in e["geometry"]]))
def cp(i,rev=False): p=ctm2l(cw[i]["p"]); return p[::-1] if rev else p
def smooth_join(a,b,ta,tb,k=.4):
    a,b,ta,tb=(np.array(q,float) for q in (a,b,ta,tb)); d=np.hypot(*(b-a))*k; t=np.linspace(0,1,40)[:,None]
    return (1-t)**3*a+3*(1-t)**2*t*(a+ta*d)+3*(1-t)*t**2*(b-tb*d)+t**3*b
unit=lambda v:v/np.hypot(*v)
# ---- 对岸路网：由 far_graph 的真实节点图取路径，路口标高全网一致 ----
from far_graph import solve as _fs, W as _FW
import networkx as nx
FG,FP,FH,_=_fs({7618918608:60.,_FW[804790930]["n"][-1]:54.})   # 千厮门隧道口：在沧白路崖顶之下
FN=np.array(list(FP)); FXY=np.array([FP[n] for n in FN])
FEDGE={}
def fnode(p): return FN[np.argmin(np.hypot(*(FXY-np.array(p,float)).T))]
def addz(n,P,h,layer,width,real=True):
    P=np.asarray(P,float); h=np.asarray(h,float); s=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; k=np.r_[True,np.diff(s)>.01]; P,h,s=P[k],h[k],s[k]
    q=np.linspace(0,s[-1],max(2,int(s[-1]/4)+1)); S[n]=dict(xy=np.c_[np.interp(q,s,P[:,0]),np.interp(q,s,P[:,1])],s=q,z=np.interp(q,s,h),real=real,layer=layer,width=width)
def street(n,pts,width,layer="对岸"):
    D=lambda a,b: nx.shortest_path_length(FG,a,b,weight="weight")
    ks=[fnode(p) for p in pts]
    for i in range(1,len(ks)-1):     # 分幅道路：途经点在 30m 内取绕行最短的节点
        c=FN[np.hypot(*(FXY-np.array(pts[i],float)).T)<30]
        ks[i]=min(c,key=lambda q:D(ks[i-1],q)+D(q,ks[i+1])) if len(c) else ks[i]
    path=[ks[0]]
    for a,b in zip(ks,ks[1:]): path+=nx.shortest_path(FG,a,b,weight="weight")[1:]
    len(set(path))==len(path) or print("!! 路径折返",n)
    FEDGE[n]=[tuple(sorted(e)) for e in zip(path,path[1:])]
    addz(n,ctm2l(np.array([FP[k] for k in path])),[FH[k] for k in path],layer,width)
def fz(p): return FH[fnode(p)]
def end(n,i): d=S[n]; P=d["xy"]; return (P[0],unit(P[2]-P[0]),d["z"][0]) if i==0 else (P[-1],unit(P[-1]-P[-3]),d["z"][-1])
street("对岸·千厮门隧道",[(-616,-30),(-116,-369)],10)
street("对岸·陕西路",[(-141,-390),(-9,158),(-2,156),(124,235)],9)
street("对岸·楼下穿越",[(124,235),(206,163),(226,175)],9)
_T=S["对岸·千厮门隧道"]; _X=S["对岸·陕西路"]; _c=len(_T["xy"])-7; _q=int(np.argmin(np.hypot(*(l2ctm(_X["xy"])-(-107,-284)).T)))+6
add("对岸·隧道接陕西路(虚构)",smooth_join(_T["xy"][_c],_X["xy"][_q],unit(_T["xy"][_c]-_T["xy"][_c-2]),unit(_X["xy"][_q+2]-_X["xy"][_q]),.5),[(0,_T["z"][_c]),(1,_X["z"][_q])],"对岸",10,False); J1,J2=tuple(_T["xy"][_c]),tuple(_X["xy"][_q])
S["对岸·千厮门隧道"]={**_T,**{k:_T[k][:_c+1] for k in ("xy","s","z")}}   # 裁掉汇入点之后的隧道尾段
street("对岸·朝天门码头",[(226,175),(186,400)],12)
street("对岸·长江滨江路",[(29,-655),(97,-515),(226,83),(226,175)],12)
street("对岸·江尖环路",[(186,400),(20,466),(-208,288)],12)
street("对岸·嘉陵江滨江路",[(-208,288),(-281,235),(-652,91),(-874,12),(-1196,-45)],12)
street("对岸·信义街",[(-228,222),(-112,179)],9)
street("对岸·新华路",[(-112,179),(-221,-60),(-297,-221),(-535,-548),(-647,-705),(-792,-894),(-1007,-1061)],10)
street("对岸·朝千路",[(-281,235),(-212,218),(-312,32)],9)
street("对岸·千厮门行街",[(-312,32),(-221,-60)],9)
street("对岸·棉花街",[(-346,70),(-528,-42)],9)
street("对岸·沧白路",[(-513,-110),(-528,-42),(-862,-128)],10)
street("对岸·临江路",[(-862,-128),(-1099,-250),(-1219,-310)],10)
street("对岸·民族路",[(-297,-221),(-513,-110),(-585,-174),(-722,-225)],10)
street("对岸·五一路",[(-585,-174),(-652,-439),(-756,-644),(-856,-837)],9)
street("对岸·八一路",[(-602,-310),(-729,-375),(-842,-597),(-924,-786)],9)
street("对岸·邹容路",[(-647,-705),(-842,-597)],9)
street("对岸·中华路",[(-1219,-310),(-1212,-538),(-1155,-616),(-1036,-711),(-856,-837),(-790,-917)],10)
street("对岸·朝东路",[(63,-339),(110,142),(125,120),(225,74)],9)
street("对岸·打铜街",[(-132,-312),(-224,-285),(-297,-221)],9)
street("对岸·解放东路",[(-141,-390),(-206,-625),(-357,-876),(-500,-1010)],9)
street("对岸·凯旋路",[(-500,-1010),(-1007,-1061)],9)
street("对岸·朝天门隧道",[(-550,132),(-383,111),(13,-277),(73,-395),(29,-655)],10)
# 跨江桥
tl,td,hT=end("对岸·千厮门隧道",0); JJ=np.array([-194.,-173.])
add("千厮门跨江桥(移植)",smooth_join(JJ,tl,unit(np.array([-.35,1.])),td,.33),[(0,52),(.45,60),(1,hT)],"L1↔对岸",12,False)
W2=cut(BE,(-860,-262),None); tw=unit(W2[1]-W2[0]); e0,te,h0=end("对岸·朝天门码头",1)
add("朝天门跨江桥(虚构)",smooth_join(e0,W2[0],te,tw,.55),[(0,h0),(.45,38),(1,22)],"对岸↔L0",12,False)
add("滨江路·西段东行",cut(BE,tuple(W2[0]),tuple(BEp[0])),[(0,22),(1,22)],"L0",12)
_br=S["千厮门跨江桥(移植)"]; _jl=S["嘉陵新路"]; _i=np.argmin(np.hypot(*(_jl["xy"]-JJ).T))
_ia=np.searchsorted(_jl["s"],_jl["s"][_i]-34); _ib=np.searchsorted(_br["s"],34); PA,PB=_jl["xy"][_ia],_br["xy"][_ib]
add("上桥右转匝道(虚构)",smooth_join(PA,PB,unit(PA-_jl["xy"][_ia-2]),unit(_br["xy"][_ib+2]-PB),.44),[(0,_jl["z"][_ia]),(1,_br["z"][_ib])],"L1",10,False)
# 未来主义结构：天际云廊（L3，外挑江面）与汇流螺旋塔（L3→L0，3.25 圈）
XH=S["对岸·新华路"]; _k=np.argmin(np.hypot(*(l2ctm(XH["xy"])-(-468,-460)).T)); X0=l2ctm(XH["xy"][_k])[0]; Xd=unit(X0-l2ctm(XH["xy"][_k-3])[0])
R1=[X0,X0+Xd*32,(-497,-560),(-468,-612),(-415,-622),(-345,-575),(-255,-470),(-150,-350),(-30,-245),(80,-140),(140,-20),(158,90),(170,190),(180,270)]
R2=[(180,270),(196,370),(180,480),(110,556),(10,560),(-85,500),(-170,410),(-270,325),(-375,240),(-455,130),(-500,30),FP[fnode((-528,-42))]]
add("天际云廊·长江侧(虚构)",ctm2l(spline(R1)),[(0,XH["z"][_k]),(.2,109),(.55,113),(1,110)],"L3",12,False)
add("天际云廊·嘉陵侧(虚构)",ctm2l(spline(R2)),[(0,110),(.35,114),(.7,104),(1,fz((-528,-42)))],"L3",12,False)
SC=np.array([75.,345.]); SR=40; _p=np.array(R1[-1]); _d=unit(np.array(R2[1])-np.array(R1[-2]))
entry=smooth_join(_p,SC+(SR*np.cos(.35),SR*np.sin(.35)),_d,(-np.sin(.35),np.cos(.35)),.42)
helix=arc(SC,SR,.35,np.pi/2+6*np.pi,400)
TJ=l2ctm(S["对岸·江尖环路"]["xy"]); _m=np.argmin(np.hypot(*(TJ-(-60,405)).T)); T0,Td=TJ[_m],unit(TJ[_m+2]-TJ[_m-2])
ex=smooth_join(helix[-1],T0,(-1,0),Td,.42); SP=np.vstack([entry,helix[1:],ex[1:]]); _L=lambda P:np.hypot(*np.diff(P,axis=0).T).sum(); _t=_L(SP)
add("汇流螺旋塔(虚构)",ctm2l(SP),[(0,110),(_L(entry)/_t,107),(1-_L(ex)/_t,S["对岸·江尖环路"]["z"][_m]+8),(1,S["对岸·江尖环路"]["z"][_m])],"L3→L0",11,False)
# 两江环两端的回头弯：在滨江路与隧道引道相距约 38~60m 处用半圆相接，隧道段裁到半圆端点
def uturn(n,road,tun,near,lo=34,hi=60,R=260):
    A=l2ctm(S[road]["xy"]); B=l2ctm(S[tun]["xy"]); best=None
    for i in range(3,len(A)-3):
        k=np.argmin(np.hypot(*(B-A[i]).T)); d=np.hypot(*(B[k]-A[i]))
        if np.hypot(*(A[i]-near))<R and 3<k<len(B)-3 and lo<=d<=hi:
            q=np.hypot(*(A[i]-near)); best=min(best,(q,i,k)) if best else (q,i,k)
    q,i,k=best; a,b=A[i],B[k]; c=(a+b)/2; r=np.hypot(*(a-b))/2; t=np.arctan2(*(a-c)[::-1]); out=unit(np.array(near)-c)
    pos=np.array([-np.sin(t),np.cos(t)])@out>0; P=arc(c,r,t,t+(np.pi if pos else -np.pi),40)
    add(n,ctm2l(P),[(0,S[road]["z"][i]),(1,S[tun]["z"][k])],"L0",12,False); return tuple(S[road]["xy"][i]),tuple(S[tun]["xy"][k])
H1,H2=uturn("对岸·洪崖回头弯(虚构)","对岸·嘉陵江滨江路","对岸·朝天门隧道",(-620,105))
D2_,D1_=uturn("对岸·东水门回头弯(虚构)","对岸·长江滨江路","对岸·朝天门隧道",(35,-640))
# 信义街上行匝道：江尖环路 → 信义街，取坡度首次 ≤12% 的落点
_a=S["对岸·江尖环路"]; _b=S["对岸·信义街"]; _ia=_m+5
for _ib in range(8,len(_b["xy"])-3):
    _P=smooth_join(_a["xy"][_ia],_b["xy"][_ib],unit(_a["xy"][_ia+2]-_a["xy"][_ia-2]),unit(_b["xy"][_ib+2]-_b["xy"][_ib-2]),.45); _g=(_b["z"][_ib]-_a["z"][_ia])/_L(_P)
    _w=np.unwrap(np.arctan2(*np.diff(dens(_P),axis=0).T[::-1])); _r=4/max(abs(np.diff(_w)).max(),1e-6)
    if 0<_g<=.12 and _r>=16: break
else: print("!! 信义街匝道无可行落点")
add("对岸·信义街上行匝道(虚构)",_P,[(0,_a["z"][_ia]),(1,_b["z"][_ib])],"L0→L1",10,False); X1,X2=tuple(_a["xy"][_ia]),tuple(_b["xy"][_ib])
far=["千厮门跨江桥(移植)",("对岸·千厮门隧道",None,J1),"对岸·隧道接陕西路(虚构)",("对岸·陕西路",J2,None),"对岸·楼下穿越","对岸·朝天门码头"]
ROUTES["7 两江跨越环"]=build(["滨江路·西段东行","滨江路·东行","滨江上正街匝道","正街·东上行","正街·东回头","正街·叠层桥","正街·桥接段","正街·站前段",("嘉陵新路",None,tuple(PA)),"上桥右转匝道(虚构)",(far[0],tuple(PB),None),*far[1:],"朝天门跨江桥(虚构)"],True)
ROUTES["8 鹅岭跨江冲刺"]=build([("嘉陵新路",None,(-194,-173),True),*far],False)
def lp(p): return tuple(ctm2l(p)[0])
ROUTES["9 朝天门两江环"]=build([("对岸·长江滨江路",D2_,None),"对岸·朝天门码头","对岸·江尖环路",("对岸·嘉陵江滨江路",None,H1),"对岸·洪崖回头弯(虚构)",("对岸·朝天门隧道",H2,D1_),("对岸·东水门回头弯(虚构)",None,None,True)],True)
ROUTES["10 天际云廊环"]=build(["汇流螺旋塔(虚构)",("对岸·江尖环路",lp(T0),X1),"对岸·信义街上行匝道(虚构)",("对岸·信义街",X2,None),("对岸·新华路",None,tuple(XH["xy"][_k])),"天际云廊·长江侧(虚构)"],True)
# ---- 独立的 L1↔L2 真实互通：只用 OSM 共享节点求最短路，且不经过嘉陵新路/桂花园路 ----
import networkx as nx
_g=nx.Graph(); _pos={}
for i,w in ways.items():
    if "highway" not in w["t"] or w["t"].get("name") in ("嘉陵新路","桂花园路","鹅岭正街","嘉陵江滨江路","渝澳大桥"): continue
    for a_,b_,p_,q_ in zip(w["n"],w["n"][1:],w["p"],w["p"][1:]):
        _g.add_edge(a_,b_,weight=float(np.hypot(*(p_-q_))),way=i); _pos[a_]=p_; _pos[b_]=q_
_near=lambda P,name:min((n for i,w in ways.items() if w["t"].get("name")==name for n in w["n"] if n in _pos),key=lambda n:np.hypot(*(_pos[n]-np.array(P))))
_n=nx.shortest_path(_g,_near((397,521),"李子坝正街"),_near((901,365),"体育路"),weight="weight")
LINK=np.array([_pos[k] for k in _n]); LINKWAYS=sorted({ways[_g[a_][b_]["way"]]["t"].get("name","无名连接路") for a_,b_ in zip(_n,_n[1:])})
add("上清寺—体育路连接",LINK,[(0,50),(.35,53),(1,93)],"L1→L2",9)
# ---- 江道：李子坝岸线外至少保留的水面宽度；移植陆地在此范围内后退 ----
SHORE=LineString(np.vstack([[(-1700,-430)],BJ[::-1],[(620,1050),(900,1500)]])); CHANNEL=230.
def is_north(Q): return Q[:,1]>np.interp(Q[:,0],[-1700,-1006,-330,80,330,502,620,900],[-430,-297,0,177,590,852,1050,1500])
def terrain(Q):
    """合成地表（相对江面）：李子坝侧用原 DEM，对岸用移植 DEM，近岸 230m 为水面并以 60m 缓坡过渡。"""
    from shapely import distance, points
    n=is_north(Q); d=distance(points(Q),SHORE); t=np.clip((d-CHANNEL)/60,0,1)
    return np.where(n,np.where(d<CHANNEL,0,np.maximum(zctm(Q),0)*t),z(*Q.T)-WATER)
