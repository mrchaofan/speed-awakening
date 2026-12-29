"""跨座式单轨列车（非真实车型，无厂标）。车体是一张可求值的曲面 S(s,t)：s 沿车长（米），t 沿截面一圈（含跨在轨道梁上的凹槽，首尾相接）。
门、窗、灯腔、分缝都是 (s,t) 平面里的区域；全部边界先一起求交再剖分，相邻区域共用顶点，深浅不同处补侧壁，所以整个车体是一张封闭的面。
朝 +x 为车头；z=0 比轨道梁顶面高 18 cm。build(1) 车头，build(0) 中间车。自检：python train.py [输出目录] 打印开口边数并出白模与上色图。"""
import math,sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, shapely
from shapely.geometry import Polygon,LineString,Point,box
from shapely.ops import unary_union,polygonize
from meshlib import G
WHITE=(.86,.88,.885,.24); GREEN=(.02,.42,.24,.26); TEAL=(.10,.55,.60,.26); SKIRT=(.20,.215,.235,.38); UNDER=(.045,.047,.052,.7); RUB=(.018,.019,.021,.75); LEAF=(.78,.80,.81,.27); DARK=(.03,.032,.036,.6); STEEL=(.55,.57,.59,.4); GL=(.04,.05,.06,1)
END=6.85; XN=4.6; XF=6.62; RF=.30; SM=XF+RF*math.pi/2; XE=XF+RF                    # 车端；车头起收处、正面圆角起点与半径、s 末端、正面基准 x
def section():
    a=np.linspace(0,math.pi/2,40); P=[(1.49*math.sin(q)**(2/2.7),2.3+.75*max(math.cos(q),0)**(2/2.7)) for q in a]
    P+=[(1.49,.10)]; q=np.linspace(0,1,14)[1:]; P+=[((1-u)**2*1.49+2*u*(1-u)*1.49+u*u*1.40,(1-u)**2*.10+2*u*(1-u)*-.45+u*u*-1.06) for u in q]; P+=[(1.385,-1.12),(1.34,-1.15),(.83,-1.15),(.775,-1.13),(.755,-1.08),(.755,-.04),(.70,.02),(0,.02)]
    P=np.array(P); T=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; return P,T
SP,ST=section(); TT=ST[-1]; kb=len(SP)-8                                   # kb 起是裙板底与凹槽
def tz(z):
    """侧面高度 → t"""
    j=np.arange(39,kb+1); return float(np.interp(-z,-SP[j,1],ST[j]))
def nrm2():
    d=np.gradient(SP[:40],axis=0); n=np.c_[-d[:,1],d[:,0]]; n/=np.linalg.norm(n,axis=1)[:,None]; n[0]=(0,1); n[-1]=(1,0); return n if n[0,1]>0 else -n
_n=nrm2(); INS=np.zeros((len(SP),2)); INS[:40]=np.abs(_n)*RF; INS[40:kb+1,0]=np.interp(SP[40:kb+1,1],[-1.06,.10],[.12,RF]); INS[40:kb+1,1]=np.interp(SP[40:kb+1,1],[-1.06,.10],[-.05,0])   # 正面圆角处截面往里收的量（上部沿法线，裙板处渐小）
INS[kb+1]=(.12,-.05); INS[kb+2]=(0,-.05); INS[kb+3]=(0,-.03); INS[kb+4:]=0
def phi(y,z):
    """正面造型：风挡后倾、左右带弧、下巴微收（米，负值往后）"""
    return -.20*np.maximum(z-1,0)**2-.15*np.asarray(y)**2-.12*np.maximum(.3-z,0)**2
def S(s,t,head):
    s=np.asarray(s,float); t=np.asarray(t,float); at=abs(t); y=np.interp(at,ST,SP[:,0]); z=np.interp(at,ST,SP[:,1]); x=s.copy(); inn=np.clip((at-ST[kb+2])/(ST[kb+3]-ST[kb+2]),0,1)
    e=np.clip((-END+.06-s)/.06,0,1)+(0 if head else np.clip((s-END+.06)/.06,0,1)); k=1-.018*e*e
    if head:
        q=np.clip((s-XN)/(XF+.12-XN),0,1); w=q*q*q*(q*(q*6-15)+10); p=np.clip((s-XF)/RF,0,math.pi/2); c=1-np.cos(p); y=y-np.interp(at,ST,INS[:,0])*c; z=z-np.interp(at,ST,INS[:,1])*c
        y=y*(1-.06*w*(1-inn)); x=np.where(s>XF,XF+RF*np.sin(p),s)+w*phi(y,z)
    y=y*k; z=.95+(z-.95)*np.where(at<ST[kb],k,1); return np.stack([x,np.sign(t)*y,z],-1)
def frame(s,t,head):
    h=2e-3; d=lambda a,b:S(a,b,head); lo=-END; hi=SM if head else END; s0,s1=np.maximum(s-h,lo),np.minimum(s+h,hi-(1e-4 if head else 0)); s0=np.minimum(s0,s1-h); n=np.cross(d(s1,t)-d(s0,t),d(s,np.clip(t+h,-TT,TT))-d(s,np.clip(t-h,-TT,TT))); return n/np.maximum(np.linalg.norm(n,axis=-1),1e-12)[...,None]
def Fr(y,z): y,z=np.asarray(y,float),np.asarray(z,float); return np.stack([XE+phi(y,z),y,z],-1)
def Fn(y,z): h=1e-4; n=np.stack([np.ones_like(np.asarray(y,float)),-(phi(y+h,z)-phi(y-h,z))/2/h,-(phi(y,z+h)-phi(y,z-h))/2/h],-1); return n/np.linalg.norm(n,axis=-1)[...,None]
def rr(x0,x1,z0,z1,r,sd=1):
    """侧面圆角矩形：s 与高度"""
    t0,t1=sorted((sd*tz(z0),sd*tz(z1))); return box(x0+r,t0+r,x1-r,t1-r).buffer(r,quad_segs=5) if r else box(x0,t0,x1,t1)
def regions(head):
    """后面的盖住前面的：(区域, 深度, 材质, 颜色)"""
    R=[]; E1=SM if head else END; add=lambda g,d,m,c:R.append((g,d,m,c)); full=lambda t0,t1:box(-END,t0,E1,t1); X1=E1
    add(full(-TT,TT),0,"Paint",WHITE)
    for sd in(1,-1):
        band=lambda z0,z1,x0=-END,x1=X1:rr(x0,x1,z0,z1,0,sd)
        bot=sorted((sd*tz(.06),sd*ST[kb+2])); add(full(*bot),0,"Paint",SKIRT); un=sorted((sd*ST[kb+2],sd*TT)); add(full(*un),0,"Paint",UNDER)
        B=[(band(.46,.80),GREEN),(band(.32,.40),TEAL),(band(2.22,2.28),GREEN)]; [add(g,0,"Paint",c) for g,c in B]
        dr=(-3.6,1.4); wins=[(-6.55,-4.52),(-2.70,-1.28),(-.92,.50)]+([(2.32,3.50)] if head else [(2.32,4.30),(4.62,6.55)])
        for x in np.arange(-6.2,XN+(.8 if head else 2.6),1.55): add(rr(x-.007,x+.007,-1.02,.055,0,sd),.018,"Paint",RUB)          # 裙板分缝
        for x in(-5.4,-.75,2.35 if head else 3.95):                       # 裙板百叶：每条缝真下沉
            for k in range(6): add(rr(x-.42,x+.42,-.62+k*.085,-.585+k*.085,.012,sd),.03,"Paint",DARK)
        for a,b in wins: w=rr(a,b,.98,1.98,.15,sd); add(w.buffer(.05,quad_segs=5),.010,"Paint",RUB); add(w,.032,"TrainGlass",(1,1,1,1))
        for c in dr:
            o=rr(c-.70,c+.70,.10,2.14,.07,sd); add(o.buffer(.025),.012,"Paint",RUB); add(o,.045,"Paint",LEAF); [add(o.intersection(g),.045,"Paint",q) for g,q in B[:2]]; add(rr(c-.010,c+.010,.10,2.14,0,sd),.07,"Paint",RUB)
            for q in(-1,1): w=rr(c+min(q*.10,q*.58),c+max(q*.10,q*.58),.98,1.94,.09,sd); add(w.buffer(.03,quad_segs=5),.052,"Paint",RUB); add(w,.066,"TrainGlass",(1,1,1,1))
            add(rr(c+.86,c+.93,1.28,1.42,.02,sd),.012,"Paint",DARK)       # 开门按钮盒
        add(rr(.60-.98,.60-.50,2.06,2.17,.015,sd),.012,"Glow",(1.,.42,.06,.4))   # 侧面到站屏
        add(rr(-6.25,-5.75,.16,.26,.015,sd),.010,"Paint",DARK)
        if head:
            o=rr(3.72,4.36,.10,2.10,.07,sd); add(o.buffer(.02),.012,"Paint",RUB); add(o,.026,"Paint",LEAF); [add(o.intersection(g),.026,"Paint",q) for g,q in B[:2]]; w=rr(3.85,4.23,1.05,1.86,.08,sd); add(w.buffer(.028),.034,"Paint",RUB); add(w,.050,"TrainGlass",(1,1,1,1))   # 司机室门
            w=Polygon([(4.62,sd*tz(1.02)),(5.55,sd*tz(1.12)),(5.18,sd*tz(1.92)),(4.62,sd*tz(1.98))]).buffer(-.08).buffer(.08,quad_segs=5); add(w.buffer(.045,quad_segs=5),.010,"Paint",RUB); add(w,.024,"Glass",GL)
    return R
def front():
    """正面的区域，直接用正视图坐标 (y,z)"""
    R=[]; add=lambda g,d,m,c:R.append((g,d,m,c)); rb=lambda y0,y1,z0,z1,r:box(y0+r,z0+r,y1-r,z1-r).buffer(r,quad_segs=5); add(box(-9,-9,9,9),0,"Paint",WHITE); add(box(-9,-9,9,.06),0,"Paint",SKIRT); add(box(-9,.46,9,.80),0,"Paint",GREEN); add(box(-9,.32,9,.40),0,"Paint",TEAL); add(box(-9,2.22,9,2.28),0,"Paint",GREEN)
    M=Polygon([(-.98,.86),(-.46,.86),(-.38,1.02),(.38,1.02),(.46,.86),(.98,.86),(.99,1.9),(.86,2.42),(.60,2.62),(-.60,2.62),(-.86,2.42),(-.99,1.9)]).buffer(-.05).buffer(.05,quad_segs=6); M=unary_union([M.intersection(box(-2,0,2,1.5)),M.buffer(-.22).buffer(.22,quad_segs=10).intersection(box(-2,1.4,2,4))]); add(M.buffer(.012,quad_segs=6),.010,"Paint",RUB); add(M,.004,"Paint",(.012,.013,.015,.12))      # 黑色面罩
    W=Polygon([(-.93,1.16),(.93,1.16),(.93,1.9),(.80,2.36),(.60,2.55),(-.60,2.55),(-.80,2.36),(-.93,1.9)]).buffer(-.09).buffer(.09,quad_segs=7); W=unary_union([W.intersection(box(-2,0,2,1.7)),W.buffer(-.20).buffer(.20,quad_segs=10).intersection(box(-2,1.6,2,4))]); add(W.buffer(.022,quad_segs=7),.012,"Paint",RUB); add(W,.020,"Glass",GL); add(rb(-.52,.52,2.30,2.47,.02),.028,"Glow",(1.,.42,.06,.5))
    for sd in(1,-1):
        b=lambda a,c,z0,z1,r:rb(min(sd*a,sd*c),max(sd*a,sd*c),z0,z1,r); add(b(.52,.945,.895,1.075,.045),.045,"Paint",DARK); add(b(.72,.925,.915,1.055,.05),.028,"Glow",(1,.97,.88,1)); add(b(.545,.690,.925,1.045,.04),.028,"Glow",(.95,.03,.02,.5))      # 白灯、红尾灯
        add(b(.84,1.04,-.46,-.36,.03),.025,"Paint",DARK); [add(b(.84,1.04,-.80+k*.07,-.775+k*.07,.010),.025,"Paint",DARK) for k in range(4)]
    h=rb(-.44,.44,.075,.30,.05); add(h.buffer(.012,quad_segs=5),.022,"Paint",RUB); add(h,.004,"Paint",SKIRT); add(rb(-.10,.10,.135,.24,.02),.05,"Paint",DARK)                             # 车钩舱盖与牵引口
    return R
def ears(P):
    """简单多边形耳切（允许共线点），P 逆时针"""
    ix=list(range(len(P))); F=[]; cr=lambda a,b,c:(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    while len(ix)>3:
        best=None; n=len(ix); Q=P[ix]; pr,nx=np.roll(Q,1,0),np.roll(Q,-1,0); ar=(Q[:,0]-pr[:,0])*(nx[:,1]-pr[:,1])-(Q[:,1]-pr[:,1])*(nx[:,0]-pr[:,0]); L=np.maximum.reduce([np.hypot(*(Q-pr).T),np.hypot(*(nx-Q).T),np.hypot(*(nx-pr).T)]); sc=ar/np.maximum(L,1e-12)
        for k in np.argsort(-sc):
            if ar[k]<=1e-14: break
            a,b,c=pr[k],Q[k],nx[k]; m=np.ones(n,bool); m[[k-1,k,(k+1)%n]]=False; q=Q[m]; ins=lambda u,v:(v[0]-u[0])*(q[:,1]-u[1])-(v[1]-u[1])*(q[:,0]-u[0])
            if not ((ins(a,b)>=-1e-13)&(ins(b,c)>=-1e-13)&(ins(c,a)>=-1e-13)).any(): best=k; break
        if best is None: best=int(np.argmax(sc))
        F.append((ix[best-1],ix[best],ix[(best+1)%n])); ix.pop(best)
    F.append(tuple(ix)); return F
def skin(g,ln,R,Sf,Nf):
    """把一组线和区域剖成共用顶点的面片并补侧壁，返回只有一侧有面的边"""
    U=unary_union(shapely.set_precision(unary_union(ln),1e-6))
    for _ in range(6):                                                    # 带洞的面切开，耳切只认单圈
        FC=[p for p in polygonize(U) if p.area>1e-12]; H=[l for p in FC for q in p.interiors for l in [LineString([(q.centroid.x,p.bounds[1]-1),(q.centroid.x,p.bounds[3]+1)]).intersection(p)]]
        if not H: break
        U=unary_union(shapely.set_precision(unary_union([U]+H),1e-6))
    assert not H,"还有带洞的面"
    xy=np.array([(p.x,p.y) for p in (q.representative_point() for q in FC)]); own=np.zeros(len(FC),int)
    for i,(r,*_) in enumerate(R): shapely.prepare(r); own[shapely.contains_xy(r,xy[:,0],xy[:,1])]=i
    buf={}; edge={}; dep={}
    for p,o in zip(FC,own):
        P=np.array(p.exterior.coords)[:-1]; P=P if shapely.is_ccw(p.exterior) else P[::-1]; _,d,m,c=R[o]; F=np.array(ears(P)); b=buf.setdefault((d,m,c),[[],[],0]); b[0].append(P); b[1].append(F+b[2]); b[2]+=len(P); K=[tuple(np.round(q,6)) for q in P]
        for a,q in zip(K,K[1:]+K[:1]): edge.setdefault((min(a,q),max(a,q)),[]).append((d,a,q,c)); dep.setdefault(a,set()).add(d)
    for (d,m,c),(P,F,_) in buf.items():
        P=np.vstack(P); F=np.vstack(F); N=Nf(P[:,0],P[:,1]); V=Sf(P[:,0],P[:,1])-N*d; g.add(m,V,F,np.c_[V[:,0],V[:,2]],c,N=N)
    wl={}
    for L in edge.values():
        if len(L)==2 and abs(L[0][0]-L[1][0])>1e-9: (d0,a,b,c0),(d1,*_,c1)=sorted(L,key=lambda q:q[0]); wl.setdefault(c1 if c1!=(1,1,1,1) and c1!=GL and c1[3]<.99 and c1[0]<.9 else RUB,[]).append((a,b,d0,d1))      # a→b 沿浅的一侧逆时针
    for c,Q in wl.items():
        VV,FF,n0=[],[],0; ab=np.array([(*a,*b) for a,b,*_ in Q]); Pa,Pb,Na,Nb=Sf(ab[:,0],ab[:,1]),Sf(ab[:,2],ab[:,3]),Nf(ab[:,0],ab[:,1]),Nf(ab[:,2],ab[:,3])
        # 参数面逆时针即朝外；侧壁上沿与浅的一侧反向走，朝向由此唯一确定
        for k,(a,b,d0,d1) in enumerate(Q):                                # 三种深度交汇的角上，侧壁竖边要在中间那层也有顶点
            u,v=[[d0]+sorted(d for d in dep[e] if d0+1e-9<d<d1-1e-9)+[d1] for e in(a,b)]; V=np.array([Pa[k]-Na[k]*d for d in u]+[Pb[k]-Nb[k]*d for d in v]); i,j,m,F=0,0,len(u),[]
            while i<len(u)-1 or j<len(v)-1:
                if j==len(v)-1 or (i<len(u)-1 and u[i+1]<=v[j+1]): F.append((i,m+j,i+1)); i+=1
                else: F.append((i,m+j,m+j+1)); j+=1
            F=np.array(F)[:,::-1]; VV.append(V); FF.append(F+n0); n0+=len(V)
        g.add("Paint",np.vstack(VV),np.vstack(FF),None,c)
    return [k for k,L in edge.items() if len(L)==1]
def shell(g,head):
    R=regions(head); E1=SM if head else END; ln=[LineString([(s,-TT),(s,TT)]) for s in np.unique(np.round(np.r_[np.linspace(-END,-END+.06,3),np.arange(-6.4,XN if head else 6.6,.45),np.r_[np.linspace(XN,XF,15),np.linspace(XF,SM,11)] if head else np.linspace(END-.06,END,3)],6))]
    tt=np.unique(np.round(np.r_[0,np.linspace(0,ST[39],25),np.linspace(ST[39],ST[40],7),ST[40:]],6)); tt[-1]=TT; tt=np.r_[-tt[::-1],tt[1:]]; ln+=[LineString([(-END,t),(E1,t)]) for t in tt]; D=box(-END,-TT,E1,TT); ln+=[LineString(p.exterior.coords) for r,*_ in R for p in getattr(r.intersection(D),"geoms",[r.intersection(D)]) if p.geom_type=="Polygon"]
    O=skin(g,ln,R,lambda s,t:S(s,t,head),lambda s,t:frame(s,t,head))
    for se,sg in((-END,-1),(E1,1)):
        t=np.array(sorted({q[1] for k in O if all(abs(q[0]-round(se,6))<2e-6 for q in k) for q in k})); X=S(np.full(len(t),se),t,head)[:-1]; P=X[:,1:]; ar=(P[:,0]*np.roll(P[:,1],-1)-P[:,1]*np.roll(P[:,0],-1)).sum(); o=np.arange(len(P)) if ar>0 else np.arange(len(P))[::-1]
        if not(head and sg>0): F=np.array(ears(P[o])); g.add("Paint",X[o],F if sg>0 else F[:,::-1],None,SKIRT); continue
        P=np.round(P[o],6); a,b=np.roll(P,1,0),np.roll(P,-1,0); e=lambda u:np.c_[u[:,1],-u[:,0]]/np.maximum(np.linalg.norm(u,axis=1),1e-12)[:,None]; n=e(P-a)+e(b-P); n/=np.maximum((n*n).sum(1)/2,.35)[:,None]; I=np.round(P-n*.004,6); inn=Polygon(I); assert inn.is_valid,"正面内圈自交"
        ln=[LineString(np.r_[P,P[:1]]),LineString(np.r_[I,I[:1]])]+[LineString([p,q]) for p,q in zip(P,I)]; fr=front(); ln+=[r.boundary.intersection(inn) for r,*_ in fr[1:]]+[LineString([(-2,z),(2,z)]).intersection(inn) for z in np.arange(-1.05,2.8,.14)]+[LineString([(y,-2),(y,4)]).intersection(inn) for y in np.arange(-1.05,1.06,.15)]; skin(g,ln,fr,Fr,Fn)
def loft(g,m,R,c,smooth=True):
    """一串同点数的封闭截面放样，两端封口；朝外由体积符号定"""
    n=len(R[0]); V=np.vstack(R); F=[]
    for k in range(len(R)-1):
        for i in range(n): j=(i+1)%n; F+=[(k*n+i,k*n+j,k*n+n+j),(k*n+i,k*n+n+j,k*n+n+i)]
    F+=[(0,i+1,i) for i in range(1,n-1)]+[((len(R)-1)*n,(len(R)-1)*n+i,(len(R)-1)*n+i+1) for i in range(1,n-1)]; F=np.array(F); T=V[F]-V.mean(0)
    if np.einsum("ij,ij->i",T[:,0],np.cross(T[:,1],T[:,2])).sum()<0: F=F[:,::-1]
    if not smooth: return g.add(m,V,F,None,c)
    nb=len(F)-2*(n-2); T=V[F[:nb]]; fn=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); N=np.zeros_like(V); [np.add.at(N,F[:nb,k],fn) for k in range(3)]; N/=np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]; g.add(m,V,F[:nb],None,c,N=N); return g.add(m,V,F[nb:],None,c)
def rect(hy,z0,z1,r,n=5): q=[(sy*(hy-r)+r*math.cos(a),(z1-r if sz>0 else z0+r)+r*math.sin(a)) for sy,sz,b in((1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)) for a in np.radians(np.linspace(b,b+90,n))]; return np.array(q)
def cub(g,m,c,z,col,b=.02):
    """倒角方块"""
    x,y,h=np.array(z)/2; r=lambda k:rect(y-k,-h+k,h-k,min(b*1.5,y*.45,h*.45),3); R=[np.c_[np.full(12,sx),r(k)]+c for sx,k in((-x,b),(-x+b,0),(x-b,0),(x,b))]; return loft(g,m,R,col,False)
def build(head):
    g=G(); shell(g,head)
    for sx in((-1,) if head else(-1,1)):                                   # 贯通道折棚：六道褶，两节车各出一半
        R=[]; 
        for k in range(13): x=END-.02+k*.0325; d=.055 if k%2 else 0; R.append(np.c_[np.full(20,sx*x),rect(.98-d,.12+d,2.52-d,.16)])
        loft(g,"Paint",R,(.055,.058,.064,.8),False); loft(g,"Paint",[np.c_[np.full(20,sx*x),rect(1.06,.05,2.60,.18)] for x in(END-.03,END+.035)],SKIRT,False)
    for x in((-3.2,1.1) if head else(-3.6,2.6)):                           # 车顶空调：机座、机壳、格栅、风扇
        cub(g,"Paint",(x,0,3.02),(2.9,1.62,.16),SKIRT,.03); cub(g,"Paint",(x,0,3.17),(2.7,1.46,.26),(.70,.72,.73,.35),.05)
        for s in(-1,1):
            [cub(g,"Paint",(x+q,s*.735,3.17),(.045,.03,.15),DARK,.006) for q in np.linspace(-1.1,1.1,17)]; g.tube("Paint",(x+s*.62,0,3.295),(x+s*.62,0,3.325),.44,n=32,col=DARK); g.tube("Metal",(x+s*.62,0,3.32),(x+s*.62,0,3.345),.10,n=16,col=STEEL)
            for a in range(8): q=a*math.pi/4; ca,sa=math.cos(q),math.sin(q); g.box("Metal",(x+s*.62+.26*ca,.26*sa,3.333),(.36,.022,.014),STEEL,q)
    for s in(-1,1):                                                       # 雨水槽、车顶纵筋
        x1=XN-.05 if head else END-.1; cub(g,"Paint",((x1-END+.1)/2,s*1.478,2.42),(x1+END-.1,.05,.045),(.60,.62,.63,.35),.01)
        for y in(.55,.92): z=float(np.interp(y,SP[:40,0],SP[:40,1])); cub(g,"Paint",((x1-END+.1)/2,s*y,z),(x1+END-.1,.045,.04),(.72,.74,.75,.35),.01)
    for x in(-4.6,3.4 if head else 4.6):                                   # 走行轮、导向轮、稳定轮
        for d in(-.62,.62):
            for y in(-.2,.2): g.tube("Paint",(x+d,y-.13,.32),(x+d,y+.13,.32),.50,n=36,col=(.02,.02,.022,.9)); g.tube("Metal",(x+d,y-.14,.32),(x+d,y+.14,.32),.27,n=20,col=STEEL)
        for d,z in((-1.05,-.42),(1.05,-.42),(0,-.95)):
            for s in(-1,1): g.tube("Paint",(x+d,s*.74,z-.09),(x+d,s*.74,z+.09),.26,n=24,col=(.02,.02,.022,.9)); g.tube("Metal",(x+d,s*.74,z-.11),(x+d,s*.74,z+.11),.13,n=16,col=STEEL)
    if head:
        for s in(-1,1):                                                   # 刮水器、后视摄像头、扶手
            a,b=[Fr(y,z)+Fn(np.array(y),np.array(z))*.018 for y,z in((s*.42,1.12),(s*.10,1.78))]; g.tube("Paint",a,b,.011,n=8,col=RUB); g.tube("Paint",b+[0,-s*.04,-.32],b+[0,s*.02,.24],.008,n=8,col=RUB); g.tube("Paint",a-Fn(np.array(s*.42),np.array(1.12))*.02,a+[.02,0,0],.03,n=12,col=RUB)
            cub(g,"Paint",(4.52,s*1.53,2.02),(.16,.12,.10),DARK,.02)
            for x in(3.66,4.42): g.tube("Metal",(x,s*1.525,.55),(x,s*1.525,1.75),.014,n=8,col=STEEL); [g.tube("Metal",(x,s*1.46,z),(x,s*1.53,z),.012,n=8,col=STEEL) for z in(.6,1.7)]
        g.tube("Paint",(3.2,0,3.0),(3.2,0,3.26),.03,.018,n=10,col=DARK)
    return g
def weld(V,e=2e-5):
    """距离 e 以内算同一点（不按格子取整，免得同一点跨格）"""
    from scipy.spatial import cKDTree; from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
    U,i=np.unique(V,axis=0,return_inverse=True); p=cKDTree(U).query_pairs(e,output_type="ndarray"); n=len(U); return connected_components(coo_matrix((np.ones(len(p)),(p[:,0],p[:,1])),(n,n)),False)[1][i.ravel()]
def open_edges(g):
    """按位置焊接后，每条边正反各走一次才算封闭。返回（没配对的边数, 三角形数, 退化三角形数）"""
    V=np.vstack([x[0][x[4]].reshape(-1,3) for L in g.d.values() for x in L]); i=weld(V); F=i.reshape(-1,3); bad=(F[:,0]==F[:,1])|(F[:,1]==F[:,2])|(F[:,0]==F[:,2]); F=F[~bad]; E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]); n=i.max()+1
    a=E[:,0].astype(np.int64)*n+E[:,1]; b=E[:,1].astype(np.int64)*n+E[:,0]; u,c=np.unique(a,return_counts=True); v,d=np.unique(b,return_counts=True); D=dict(zip(v.tolist(),d.tolist())); o=[(k,c_-D.get(k,0)) for k,c_ in zip(u.tolist(),c.tolist()) if c_!=D.get(k,0)]; W=np.zeros((n,3)); W[i]=V; return sum(abs(x) for _,x in o),len(F),int(bad.sum()),[(W[k//n].round(3).tolist(),W[k%n].round(3).tolist()) for k,_ in o[:12]]
def draw(gs,cam,look,fov,wh,clay=False):
    """带深度缓冲的离线图；背面按品红画，露出来就是没封好或朝向反了"""
    cam,look=np.array(cam,float),np.array(look,float); f=look-cam; f/=np.linalg.norm(f); r=np.cross(f,[0,0,1]); r/=np.linalg.norm(r); u=np.cross(r,f); w,h=wh; k=w/2/math.tan(math.radians(fov/2)); Z=np.full((h,w),1e9); C=np.ones((h,w,3))*[.62,.70,.78]; LG=np.array([.35,-.55,.76]); LG/=np.linalg.norm(LG); base=dict(TrainGlass=(.05,.065,.075),Glass=(.035,.042,.05)); pink=0
    for g,o in gs:
        for m,Ls in g.d.items():
            for V,N,_,c,F in Ls:
                T=V[F]+o; q=T-cam; d=q@f; X=w/2+k*(q@r)/np.maximum(d,1e-6); Y=h/2-k*(q@u)/np.maximum(d,1e-6); fn=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); bk=(fn*(cam-T[:,0])).sum(1)<0; ok=(d.min(1)>.1)&(X.max(1)>0)&(X.min(1)<w)&(Y.max(1)>0)&(Y.min(1)<h)
                for i in np.flatnonzero(ok):
                    x,y=X[i],Y[i]; x0,x1=max(int(x.min()),0),min(int(x.max())+2,w); y0,y1=max(int(y.min()),0),min(int(y.max())+2,h); D=(x[1]-x[0])*(y[2]-y[0])-(x[2]-x[0])*(y[1]-y[0])
                    if abs(D)<1e-9: continue
                    gx,gy=np.meshgrid(np.arange(x0,x1)+.5,np.arange(y0,y1)+.5); b=((gx-x[0])*(y[2]-y[0])-(x[2]-x[0])*(gy-y[0]))/D; e=((x[1]-x[0])*(gy-y[0])-(gx-x[0])*(y[1]-y[0]))/D; a=1-b-e; iz=a/d[i,0]+b/d[i,1]+e/d[i,2]; z=1/np.maximum(iz,1e-9); s=(a>=-1e-6)&(b>=-1e-6)&(e>=-1e-6)&(z<Z[y0:y1,x0:x1])
                    if not s.any(): continue
                    n=(a[...,None]*N[F[i,0]]+b[...,None]*N[F[i,1]]+e[...,None]*N[F[i,2]]); n/=np.maximum(np.linalg.norm(n,axis=2),1e-9)[...,None]; v=cam-T[i].mean(0); v/=np.linalg.norm(v); H=LG+v; H/=np.linalg.norm(H); L=.38+.18*n[...,2]+.52*np.clip(n@LG,0,1); al=np.array((.72,.72,.72) if clay else base.get(m,c[F[i,0]][:3])); q_=al*L[...,None]+(.10 if clay else .28)*np.clip(n@H,0,1)[...,None]**50
                    if bk[i]: q_=np.broadcast_to([1.,0,.8],q_.shape)
                    Z[y0:y1,x0:x1][s]=z[s]; C[y0:y1,x0:x1][s]=q_[s]
    pink=int(((abs(C-[1,0,.8])).sum(2)<1e-6).sum()); return (np.clip(C,0,1)**(1 if clay else .8)*255).astype("u1"),pink
if __name__=="__main__":
    from PIL import Image; O=sys.argv[1] if len(sys.argv)>1 else "/tmp/sa/train"; os.makedirs(O,exist_ok=True); H,Md=build(1),build(0)
    for n,g in(("车头",H),("中间车",Md)): e=open_edges(g); print(n,"开口边",e[0],"三角形",e[1],"退化",e[2],e[3] if e[0] else "")
    gs=[(H,np.zeros(3)),(Md,np.array([-14.4,0,0]))]; V=[("前侧",(13.5,-6.0,2.3),(5.0,0,.95),40),("正面",(17,0,1.3),(6,0,.95),26),("侧面",(1.5,-15,1.2),(1.5,0,.9),56),("车门",(2.9,-4.4,1.7),(1.2,-1.5,1.0),50),("车顶后",(-14,-7,7.5),(-5,0,1.6),46),("车底",(13,-4.5,-2.2),(3,0,0),50)]; pick=sys.argv[2:] or ["前侧","正面","侧面","车门","车顶后","车底"]
    for n,c,l,fv in V:
        if n not in pick: continue
        for clay in(True,False): im,p=draw(gs,c,l,fv,(1300,680),clay); Image.fromarray(im).save(f"{O}/{n}_{'白模' if clay else '上色'}.png"); print(n,"露出背面像素",p) if clay else 0
