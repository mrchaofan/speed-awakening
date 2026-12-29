"""沃尔沃 V60（第二代，2022 改款后）整车重建。不用照片贴图：平面轮廓 + 分段截面 + 独立座舱面，缝线、饰条、格栅、灯具都是几何。
坐标读自 stage3/atlas/v60_hd.png 的米制网格；车头 4.707 m 之后按总长 4.778 m 补全。输出与 build_car.py 相同的 (info,parts)。"""
import sys,os,pickle,json,arches; sys.path.insert(0,"stage3/scripts"); import build_car as B; from build_car import nd,np,Image,ImageDraw,nets,grad,clip,smax,smin,sst,bowl,cup,lens,surfx,tilt,place,TINT
from scipy.interpolate import PchipInterpolator as PI, splprep, splev; from scipy.spatial import cKDTree; from interior import interior,rbox; from partlib import tube,_loft,_ext,variants; from lamps import _face
L,W,H=4.778,1.850,1.437; WX=[1.051,3.923]; RR=.334; I=np.interp
PLAN=[(4.778,0),(4.772,.2),(4.756,.35),(4.728,.47),(4.700,.55),(4.655,.64),(4.60,.71),(4.50,.80),(4.40,.86),(4.30,.894),(4.20,.913),(4.0,.925),(3.8,.925),(3.5,.917),(3.2,.910),(2.7,.909),(2.2,.911),(1.6,.917),(1.2,.925),(.9,.925),(.75,.917),(.6,.893),(.45,.857),(.3,.820),(.2,.785),(.13,.715),(.08,.62),(.045,.5),(.015,.3),(0,0)]
def dense(P,n=1600,s=2e-5): P=np.array(P); t,_=splprep(P.T,s=s,k=3); return np.stack(splev(np.linspace(0,1,n),t),1)
class V60:
    def __init__(s,source=None):
        data={} if not source else json.load(open(source))
        if data and data['id']!='v60':raise ValueError('需要 V60 旅行车曲面源')
        plan=data.get('plan_m',PLAN)
        s.coach=data.get('coachwork_mm',dict(gaps=[3.55,3.8,4.1],flare=9,wheel_lip=arches.offsets("v60")))
        s.sections=data.get('sections_m',{})
        def station(n,x,y):
            a,b=s.sections.setdefault(n,[x,y])
            return a,b
        # 后车牌冲压深度、侧边展宽和过渡圆角，连同尾门一起求值。
        s.recess=np.array(s.coach.setdefault('rear_plate',[727,306,87,12,28,46,24]))*.001
        s.gate_corner=np.asarray(s.coach.setdefault('gate_corner',[
            (805,678),(830,694),(868,717),(915,711),(980,678),
            (1146,626),(1225,598),(1256,588),(1284,580),(1310,553)
        ]),float).T*.001
        s.coach.setdefault("tumblehome",[490,100]); s.coach.setdefault("windscreen",[3365,700,5,300,100]); s.k="v60"; s.L,s.W,s.H=L,W,H; s.wx=WX; s.R=[RR,RR]; s.c={}
        Q=[(x,-y) for x,y in plan[1:7]][::-1]+list(map(tuple,plan))+[(x,-y) for x,y in plan[-7:-1]][::-1]; s.plan=plan; D=dense(Q,2600); D=D[D[:,1]>=-.002]; gx=np.arange(-.3,L+.3,.005); gy=np.arange(0,1.2,.005); s.g0=(-.3,.005); X,Y=np.meshgrid(gx,gy,indexing="ij")
        # 距离符号与绝对值都来自同一条平面轮廓，消除像素掩码在直板上的凹凸。
        query=np.c_[X.ravel(),Y.ravel()]
        d,i=cKDTree(D).query(query)
        dx,dy=np.gradient(D,axis=0)[i].T
        outward=np.stack((dy,-dx),1)
        outward/=np.maximum(np.linalg.norm(outward,axis=1,keepdims=True),1e-8)
        dn=np.sum((query-D[i])*outward,axis=1)
        d=np.where(d<.008,dn,np.copysign(d,dn)).reshape(X.shape)
        s.D=nd.gaussian_filter(d,1.7,mode="nearest")
        gxx=np.gradient(nd.gaussian_filter(d,6,mode="nearest"),.005,axis=0)
        s.NX=np.clip(gxx,-1,1)
        P=lambda a,b:PI(a,b,extrapolate=True); z=s.z=np.arange(0,H+.25,.0025); sm=lambda q,w=2.2:nd.gaussian_filter1d(q,w,mode="nearest"); J=lambda a,b,w=2.2:sm(I(z,a,b),w)
        # 车门和翼子板大面用保形三次截面过站点。肩线与下折面各自保持初始极值。
        def side(a,b,w=6.):
            return sm(PI(a,b)(np.clip(z,a[0],a[-1])),w)
        s.iF=J(*station('iF',[.0,.18,.23,.26,.30,.40,.50,.60,.70,.77,.80,.90,1.2],[.10,.075,.018,.004,.0,.014,.006,.0,.010,.026,.05,.12,.3]))
        s.iR=J(*station('iR',[.0,.20,.25,.29,.35,.40,.45,.57,.60,.62,.68,.78,.80,.86,.93,.96,1.0,1.2],[.24,.165,.105,.062,.030,.012,.0,.0,.022,.080,.066,.084,.080,.062,.040,.048,.085,.33]),3.)
        s.iD=side(*station('iD',[.0,.19,.27,.288,.30,.38,.415,.50,.60,.75,.86,.915,.94,.97,1.0,1.1,1.3],[.12,.075,.040,.040,.044,.016,.008,.026,.022,.008,.004,.010,.024,.055,.09,.17,.35]),6.5)     # 车门：下部折面 + 肩线
        s.iE=side(*station('iE',[.0,.18,.25,.30,.40,.50,.70,.75,.80,.86,.90,.95,1.0,1.1,1.3],[.13,.09,.050,.034,.012,.0,.0,.004,.018,.034,.050,.070,.090,.13,.30]))                              # 前后翼子板
        # 尾灯上角保持自身截面，收肩量沿后翼子板向车尾渐隐，座舱根部不会从肩面里露出。
        s.iQ=side(*station('iQ',[.0,.18,.25,.30,.40,.50,.70,.75,.80,.86,.90,.95,1.0,1.1,1.3],[.13,.09,.050,.034,.012,.0,.0,.004,.018,.034,.050,.070,.090,.13,.30]))
        s.zc=P(*station('zc',[3.0,3.3,3.45,3.6,3.8,4.0,4.2,4.4,4.5,4.6,4.68,4.74,4.80],[1.012,1.012,1.010,1.004,.987,.966,.940,.902,.874,.842,.812,.782,.745])); s.yc=lambda x:I(x,[3.33,4.72],[.775,.435])
        s.bz=P(*station('bz',[-.2,.0,.5,1.0,2.0,2.7,3.2,3.4],[1.055,1.054,1.047,1.032,1.002,.978,.955,.948])); s.g=P(*station('g',[-.2,.05,.1,.2,.3,.55,.7,1.0,1.3,1.6,2.2,2.7,3.1,3.3,3.6],[.52,.57,.61,.69,.726,.752,.768,.792,.812,.825,.830,.826,.812,.795,.76]))
        s.zr=P(*station('zr',[.2,.35,.63,1.0,1.5,1.9,2.3,2.6,2.78,3.0],[1.285,1.312,1.358,1.400,1.429,1.437,1.426,1.393,1.363,1.31])); xs=np.linspace(-.2,L+.2,1080); s._x=xs; s._zc,s._bz,s._g,s._zr=[f(np.clip(xs,a,b)) for f,a,b in((s.zc,3.0,4.80),(s.bz,-.2,3.4),(s.g,-.2,3.6),(s.zr,.2,3.0))]
        s.x=np.linspace(0,L,479); s.zB=I(s.x,[0,.10,.28,.62,4.3,4.6,L],[.195,.195,.20,.205,.19,.205,.225]); s.ws=(2.68,3.36); s.bl=(.09,.40); s.wspan=(.51,3.20); s.zbelt=1.0; s.pyl=np.array([0,0,.742])
        Z=np.linspace(1.5,.4,1101); s.zT=np.array([Z[(s.f(np.full(1101,x),np.zeros(1101),Z)<0).argmax()] if (s.f(np.full(1101,x),np.zeros(1101),Z)<0).any() else .5 for x in s.x]); s.yW=np.interp(s.x,D[::-1,0],np.maximum.accumulate(D[::-1,1])) if False else np.array([D[np.abs(D[:,0]-x)<.02][:,1].max() for x in s.x]); s.yB=s.yW; s.p=1-I(z,z,s.iD); s.Xr=I(z,z,s.iR); s.Xf=L-s.iF; s.zA=s.zT
    def f(s,x,y,z):
        a=np.abs(y); q=[np.clip((x+.3)/.005,0,s.D.shape[0]-1.01),np.clip(a/.005,0,s.D.shape[1]-1.01)]; sh=np.broadcast(x,y,z).shape; q=[np.broadcast_to(t,sh) for t in q]; D=nd.map_coordinates(s.D,q,order=1,mode="nearest"); nx=nd.map_coordinates(s.NX,q,order=1,mode="nearest")
        wF=sst(.30,.80,nx); wR=sst(.30,.80,-nx); fw=sst(3.25,3.60,x)+1-sst(1.0,1.55,x); fw=np.clip(fw,0,1); tail=sst(.45,1.15,x); iS=I(z,s.z,s.iD)*(1-fw)+(I(z,s.z,s.iE)*tail+I(z,s.z,s.iQ)*(1-tail))*fw; ins=iS*(1-wF-wR)+I(z,s.z,s.iF)*wF+I(z,s.z,s.iR)*wR
        for w in WX: rho=np.hypot(x-w,z-RR); ins=ins-s.coach["flare"]*.001*(1-sst(RR+.10,RR+.165,rho))*(1-wF-wR)*sst(.19,.24,z)                           # 轮眉
        from body_design import plate_draw
        ins+=wR*plate_draw(s.recess,*np.broadcast_arrays(x,a,z))
        d=D+ins; yc=s.yc(x); t=np.clip(a-yc,0,None); hood=I(x,s._x,s._zc)-.012*(a/.5)**2-.27*(np.sqrt(t*t+.0004)-.02)*(t>0); bz=I(x,s._x,s._bz)-.006; m=sst(3.22,3.40,x); za=np.minimum(bz,I(x,[0,.18,.60,.61],[.980,.992,1.043,9]))*(1-m)+hood*m
        d=smax(d,(z-za)/1.03,I(x,[.6,3.2,3.6,4.3,4.7],[.035,.035,.085,.085,.03])); d=smax(d,I(x,s.x,s.zB)-z,.03)
        bb=I(x,s._x,s._bz); dz=np.maximum(z-bb,-.02); zz=np.maximum(z,1.0); tum=s.coach['tumblehome']; gs=(a-(I(x,s._x,s._g)-tum[0]*.001*dz-tum[1]*.001*dz*dz))/1.15; rf=(z-(I(x,s._x,s._zr)-.18*a*a))/1.02
        tt=np.clip((z-1.02)/.345,-.3,1.2); ww=s.coach['windscreen']; xw=ww[0]*.001-ww[1]*.001*tt+ww[2]*.001*4*tt*(1-tt)-(ww[3]-ww[4]*tt)*.001*a*a; ws=(x-xw)*.435; xg=.092+(zz-1.0)/.82+(.10+.12*np.clip((zz-1.0)/.25,0,1))*a*a+.9*np.clip(a-.50,0,None)**2; rg=(xg-x)*.63
        G=smax(gs,rf,.042); G=smax(G,ws,.03); G=smax(G,rg,.022); G=np.maximum(G,bb-.10-z); return smin(d,G,.012)
def sdf(P,sg=5.0,S=1000.):
    P=np.array(P,float); lo=P.min(0)-.04; w,h=[int(v) for v in((P.max(0)+.04-lo)*S)]; im=Image.new("L",(w*3,h*3)); ImageDraw.Draw(im).polygon([tuple((q-lo)*S*3) for q in P],fill=255); m=np.asarray(im.resize((w,h),Image.BOX))>127; d=nd.gaussian_filter(nd.distance_transform_edt(~m)-nd.distance_transform_edt(m),sg)/S
    def ev(u,v): i=(v-lo[1])*S; j=(u-lo[0])*S; return np.where((i<0)|(j<0)|(i>h-1)|(j>w-1),.05,nd.map_coordinates(d,[i,j],order=1,mode="nearest"))
    ev.design=(P.tolist(),sg)
    return ev
# ---------- 分件与分区轮廓 ----------
DLO=sdf([(.505,1.078),(.525,1.058),(.57,1.046),(1.0,1.031),(2.0,1.001),(2.7,.977),(3.2,.955),(3.262,.950),(3.2,1.0),(3.1,1.070),(3.0,1.138),(2.85,1.224),(2.7,1.294),(2.55,1.343),(2.4,1.367),(2.1,1.381),(1.7,1.376),(1.3,1.356),(1.0,1.329),(.82,1.302),(.70,1.262),(.62,1.208),(.55,1.135)],4)
DF=sdf([(2.085,1.42),(2.12,1.25),(2.19,.99),(2.225,.87),(2.24,.75),(2.25,.6),(2.26,.4),(2.25,.288),(3.30,.278),(3.32,.4),(3.32,.65),(3.31,.8),(3.29,.89),(3.255,.945),(3.27,.97),(3.0,1.42)],3)
DR=sdf([(1.375,1.42),(1.355,1.36),(1.22,1.02),(1.215,.95),(1.24,.87),(1.30,.77),(1.42,.62),(1.50,.46),(1.55,.35),(1.60,.305),(1.70,.291),(2.25,.288),(2.26,.4),(2.25,.6),(2.24,.75),(2.225,.87),(2.19,.99),(2.12,1.25),(2.085,1.42)],3)
PB=[sdf(q,2) for q in([(2.045,1.40),(2.15,.95),(2.275,.95),(2.155,1.40)],[(1.305,1.40),(1.14,.95),(1.255,.95),(1.405,1.40)],[(1.468,1.40),(1.518,.95),(1.552,.95),(1.502,1.40)])]
BR=sdf([(-.3,.785),(.392,.785),(.42,.73),(.46,.66),(.50,.637),(.60,.615),(.78,.585),(.78,-.1),(-.3,-.1)],6); BF=sdf([(4.20,-.1),(4.20,.650),(4.27,.680),(4.38,.686),(5.0,.690),(5.0,-.1)],4)
HD=sdf([(3.565,-.2),(3.56,.1),(3.54,.3),(3.485,.5),(3.40,.68),(3.335,.765),(3.36,.803),(3.42,.823),(3.50,.832),(3.75,.815),(4.0,.79),(4.42,.750),(4.50,.695),(4.60,.575),(4.655,.47),(4.678,.3),(4.685,.1),(4.685,-.2)],4)
WS=sdf([(2.800,-.2),(2.797,.2),(2.775,.4),(2.735,.575),(2.755,.592),(3.29,.742),(3.345,.732),(3.41,.65),(3.46,.5),(3.495,.3),(3.51,.0),(3.51,-.2)],4)
TG=sdf([(-.3,.543),(.60,.543),(.635,.558),(.660,.60),(.675,.66),(.680,.82),(.700,.86),(.695,.91),(.660,.975),(.60,1.15),(.555,1.30),(.53,1.6),(-.3,1.6)],4); RG=sdf([(-.3,.973),(.33,.973),(.36,.965),(.640,.963),(.636,1.0),(.594,1.15),(.560,1.262),(.545,1.6),(-.3,1.6)],3)
TLi=sdf([(.585,1.257),(.664,.985),(.700,.915),(.702,.830),(.345,.826),(.46,.757),(1.1,.757),(1.1,1.257)],3); TLs=sdf([(.505,1.27),(.497,1.24),(.272,1.02),(.277,.99),(.300,.94),(.398,.77),(.398,.6),(-.3,.6),(-.3,1.27)],4)
HLi=sdf([(.528,.712),(.528,.684),(.575,.678),(.625,.645),(.80,.658),(1.1,.650),(1.1,.792),(.86,.797),(.80,.797),(.63,.766),(.565,.726)],3); HLs=sdf([(4.285,.784),(4.345,.722),(4.415,.665),(4.42,.55),(5.2,.55),(5.2,.95),(4.285,.95)],4)
GR=sdf([(-.3,.779),(.3,.773),(.465,.762),(.490,.742),(.496,.70),(.482,.575),(.458,.532),(.38,.507),(.2,.494),(-.3,.492)],6); LG=sdf([(-.3,.375),(.405,.375),(.46,.34),(.550,.252),(-.3,.240)],3)
FV=sdf([(.560,.425),(.62,.468),(.72,.490),(.838,.500),(.857,.487),(.862,.34),(.842,.325),(.70,.325),(.64,.36)],4); RF=sdf([(.462,.486),(.80,.486),(.822,.457),(.50,.455)],3); DI=sdf([(-.3,.362),(.70,.356),(.775,.335),(.805,.27),(.80,.10),(-.3,.10)],5)
EX=sdf([(.505,.293),(.705,.295),(.737,.252),(.700,.213),(.535,.211),(.496,.250)],7); FU=sdf([(.84,.985),(.86,1.0),(1.08,.995),(1.10,.975),(1.095,.875),(1.075,.86),(.865,.862),(.845,.88)],5)
FS=sdf([(4.50,.31),(4.565,.52),(5.1,.52),(5.1,.31)],3)
HOLE,HOOD,FEND,DORF,DORR,BODY,TRNK,BUMF,BUMR,SKRT,BLKU,FUEL=28,30,31,32,33,34,35,36,37,38,39,40
GLS,CHF,RBF,CHR,RBR,CHB,RBB,GRL,GCH,VENT,LOWG,HLP,TLB,TLT,REFL,DIF,EXC,COWL,CHMSL=range(45,64); FINE=45
OPEN_NAMES='DLO DF DR BR BF HD WS TG RG TLi TLs HLi HLs GR LG FV RF DI EX FU FS'.split()
def save_source(c,path,key):
    src=dict(id='v60',version=2,method='plan_spline_sections',units='m',plan_m=c.plan,sections_m=c.sections,
             coachwork_mm=c.coach,openings_m=key.drawing,hardpoints=dict(wx=c.wx,R=c.R,L=L,W=W,H=H))
    os.makedirs(os.path.dirname(path),exist_ok=True)
    json.dump(src,open(path,'w'),ensure_ascii=False,indent=1)
    return src

REARSEAL=44
class Key:
    ball=None
    def __init__(s,c,source=None):
        s.c=c
        from front_intake import ports
        s.mouths=ports(c)
        if source:
            s.drawing=json.load(open(source))['openings_m']
            s.parts={n:sdf(*s.drawing[n]) for n in OPEN_NAMES}
            s.pb=[sdf(*cfg) for cfg in s.drawing['PB']]
        else:
            s.parts={n:globals()[n] for n in OPEN_NAMES}
            s.pb=PB
            s.drawing={n:v.design for n,v in s.parts.items()}
            s.drawing['PB']=[v.design for v in s.pb]
    def __call__(s,p,n):
        DLO,DF,DR,BR,BF,HD,WS,TG,RG,TLi,TLs,HLi,HLs,GR,LG,FV,RF,DI,EX,FU,FS=(s.parts[n] for n in OPEN_NAMES)
        PB=s.pb
        x,a,z=p[:,0],np.abs(p[:,1]),p[:,2]; nx,ny,nz=n[:,0],np.abs(n[:,1]),n[:,2]; K=np.full(len(p),BODY); side=(a>.45); fr=x>3.0
        df=DF(x,z)<0; dr=(DR(x,z)<0)&~df; dl=DLO(x,z); inD=(dl<0)&side&(ny>.35); up=(z>s.c.bz(np.clip(x,-.2,3.4))-.004)
        K[fr&~inD&(z<np.where(x<3.36,.955,1.02))&(x>3.22)]=FEND; shoulder=(a>.70)&(z<s.c.bz(np.clip(x,-.2,3.4))+.016)
        K[side&df&(shoulder|inD)]=DORF; K[side&dr&(shoulder|inD)]=DORR
        K[(x>1.38)&(x<3.60)&(z<.293)]=SKRT; K[(FU(x,z)<0)&side&(p[:,1]<0)&(ny>.5)]=FUEL; hd=(HD(x,a)<0)&(z>.70)&(nz>.25); K[(x>4.10)&((BF(x,z)<0)|((x>4.46)&~hd))&~hd]=BUMF; K[hd]=HOOD
        re=x<.9; K[re&(BR(x,z)<0)]=BUMR; tg=re&(TG(a,z)<0)&(x<.60)&((nx<-.3)|(z>1.24)); K[tg]=TRNK; K[(x<.645)&(z>1.27)&(a<.555)&(nz>.3)]=TRNK
        # 竖直导光带紧贴尾门外侧，车身侧围不从两者间挤出薄片。
        hw=I(z,*s.c.gate_corner)
        from_lamp=(x<.60)&(a<hw)&((nx<-.3)|(z>1.24))&(z>.805)&(z<1.310)
        K[from_lamp]=TRNK
        g=inD; pl=np.minimum.reduce([q(x,z) for q in PB]); base=np.where(df,0,np.where(dr,2,4)); K[g]=(np.where(dl>-.0165,CHF,RBF)+base)[g]; K[g&(dl<-.034)&(pl>0)]=GLS
        w=WS(x,a); u=(z>.985)&(x>2.6)&(nz>.2); K[u&(x>3.17)&(x<3.6)&(a<.725)&(w>-.0)&(HD(x,a)>0)]=COWL; K[u&(w<0)]=RBB; K[u&(w<-.022)]=GLS
        r=RG(a,z); b=re&(r<0)&(z<1.285)&(nx<-.25); K[b]=REARSEAL; K[b&(r<-.020)&(z<1.262)]=GLS
        t=re&(TLi(a,z)<0)&(TLs(x,z)<0); K[t]=np.where(TG(a,z)[t]<0,TLT,TLB); h=(x>4.2)&(HLi(a,z)<0)&(HLs(x,z)<0); K[h]=HLP
        # 上下中网与左右进风口由各自参数曲线裁孔，所有叶片和包边共用同一导轨。
        front=np.flatnonzero((nx>.10)&(x>L-.58)&(z<.915)&(z>.12))
        for port in s.mouths:
            opening=front[port.cut(p[front,1],z[front])]
            K[opening]=HOLE
        b=(nx<-.1)&(x<.6); K[b&(RF(a,z)<0)&(x<.17)]=REFL; K[b&(DI(a,z)<0)]=DIF; q=EX(a,z); K[b&(q<0)]=EXC; K[b&(q<-.013)]=VENT
        K[(nz<-.80)&(z<.24)]=BLKU
        for ax in (0,1): K[(arches.distance(s.c,ax,x,z)<0)&(a>.35)]=HOLE
        return K
NAME={REARSEAL:"Trunk",HOOD:"Hood",FEND:"Fender",DORF:"Door",DORR:"DoorR",BODY:"Body",TRNK:"Trunk",BUMF:"BumperF",BUMR:"BumperR",SKRT:"Skirt",BLKU:"Floor",FUEL:"FuelDoor",GLS:"Glass",CHF:"Door",RBF:"Door",CHR:"DoorR",RBR:"DoorR",CHB:"Body",RBB:"Body",GRL:"BumperF",GCH:"BumperF",LOWG:"BumperF",HLP:"LampF",TLB:"LampR",TLT:"TailgateLamp",REFL:"BumperR",DIF:"BumperR",EXC:"BumperR",COWL:"Body"}
CH=(.62,.63,.64,.16); DK=(.022,.022,.024,.42); PU=[.5,.5]
def build(source=None):
    import panel_mesh as pm,relief,decim
    c=V60(source); clip.f=c.f; clip.hi=FINE; key=Key(c,source); V,Q=nets(c.f,(-.06,-W/2-.06,.10),(L+.06,W/2+.06,H+.06),.0135); F=np.vstack([Q[:,[0,1,2]],Q[:,[0,2,3]]]); V,N,F,lab=clip(V,F,key); ce=V[F].mean(1); sg=np.where(ce[:,1]>0,"L","R"); parts={}
    def emit(part,mat,V,N,UV,F,col=(1,1,1,1)):
        V=np.asarray(V,np.float32); UV=np.tile(PU,(len(V),1)) if mat=="CarBody" else UV; parts.setdefault(part,[]).append((mat,V,np.asarray(N,np.float32),np.asarray(UV,np.float32),np.asarray(F,np.int32),np.broadcast_to(np.asarray(col,np.float32),(len(V),4)).copy()))
    emit.dark=False
    def add(part,q): m,v,n,u,f,cc=q; emit(part,m,v,n,u,f,cc)
    name=np.empty(len(F),dtype="<U14")
    for l in np.unique(lab):
        m=lab==l
        if l==HOLE: name[m]="_"; continue
        if l==VENT: name[m]=np.where(ce[m,0]>2,"BumperF","BumperR"); continue
        nm=NAME[l]; name[m]=[nm+s for s in sg[m]] if l in(FEND,DORF,DORR,CHF,RBF,CHR,RBR,SKRT) else nm
    # 旅行车尾窗压边和内侧灯带的归属依据尾门口本身确定。
    name[lab==TLT]='TailgateLamp'
    # 形状由样条/三维轮廓确定。标签只在共同母面上裁剪一次。
    # 尾门外角与竖尾灯间的三角交点，贴合开口唇边。不转移完整板件。
    lab=relief.islands(V,F,lab,[BODY,BUMR,FEND,DORF,DORR,TRNK],.00046)
    for tag,nm in [(BODY,'Body'),(BUMR,'BumperR'),(TRNK,'Trunk'),(TLB,'LampR'),(TLT,'TailgateLamp'),(SKRT,'Skirt'),(DORF,'Door'),(DORR,'DoorR'),(FEND,'Fender')]:
        take=lab==tag
        name[take]=[nm+a for a in sg[take]] if tag in (DORF,DORR,FEND,SKRT) else nm
    name[lab==HOLE]='_'
    V1=relief.fairedge(V,N,F,lab,[HOLE,HLP,TLB,TLT,REFL,GRL,FUEL],tol=.00052,cap=.002)
    V=relief.settle(V,V1-V,N,F,lab,c.f,rounds=3)
    V,N=relief.onto(V,N,c.f,0)
    V,N,F,ix=relief.unfold(V,N,F,lab)
    lab,name=lab[ix],name[ix]
    ok=name!='_'
    V,N,F,lab,name=B.tessellate(c,V,N,F[ok],lab[ok],name[ok])
    ce=V[F].mean(1)
    contacts=pm.stationary_contacts(c,V,F,name)
    insets=pm.inset_shell(V,N,F,name,c.coach['gaps'])
    REC={GRL:.045,LOWG:.035,VENT:.035,COWL:.012,DIF:.004}
    mt=lambda q,n:np.tile([q,0],(n,1))
    V0=V
    for part in sorted(set(name)-{"_"}):
        V=V0
        if part=='Glass':
            from glazing import glazing
            glazing(c,emit,V,N,F[name==part])
            continue
        if part in insets:
            u,skin,*_=insets[part]
            V=V0.copy()
            V[u]=skin
        for l in np.unique(lab[name==part]):
            f=F[(name==part)&(lab==l)]; u,inv=np.unique(f,return_inverse=True); f=inv.reshape(-1,3); v,n=V[u],N[u]; k=len(u); e=lambda m,vv,col,q=0.:emit(part,m,vv,n,mt(q,k),f,col)
            if l in(CHF,CHR,CHB): e("CarPart",v+n*.0035,CH,1.)
            elif l in(RBF,RBR,RBB,REARSEAL): e("CarPart",v-n*.0005,(.010,.010,.011,.12))
            elif l==GLS: emit(part,"CarGlass",v-n*.004,n,np.zeros((k,2)),f)
            elif l in(GCH,EXC): e("CarPart",v+n*.006,CH,1.)
            elif l in REC:
                inner=pm.safe_shift(v,n,f,-n*REC[l])
                e('CarBlack' if l not in (COWL,DIF) else 'CarPart',inner,(.014,.014,.015,.6))
                rim=pm.boundary(f,len(v))
                pm.recess_walls(emit,part,v,n,f,REC[l],inner[np.unique(rim)])
            elif l in(HLP,TLB,TLT,REFL):
                t="W" if l==HLP else "R"; pat=0 if l==HLP else 3; uv,co=lens(v,n,t,pat,np.full(k,.12 if l!=REFL else .02),l==HLP); parts.setdefault(part,[]).append(("CarLens",*[np.asarray(q,np.float32) for q in(v+n*.0008,n,uv)],f.astype(np.int32),co.astype(np.float32))); dp={HLP:.055,REFL:.006}.get(l,.034); e("CarPart",pm.safe_shift(v,n,f,-n*dp),(.02,.02,.022,.30) if l==HLP else (.20,.02,.018,.35),.4)
            elif l==BLKU: emit(part,"CarBlack",v,n,np.zeros((k,2)),f)
            else: emit(part,"CarBody",v,n,None,f)
        backwall=None
        if part in insets and part!='Body':
            paint=(name==part)&np.isin(lab,[HOOD,FEND,DORF,DORR,TRNK,SKRT,FUEL,BUMF,BUMR])
            f=F[paint]
            if len(f):
                u,inv=np.unique(f,return_inverse=True);inner=inv.reshape(-1,3)
                from scipy.spatial import cKDTree
                bnd=np.unique(pm.boundary(f,len(V)))
                db=cKDTree(V[bnd]).query(V[u])[0]
                depth=.0033+.0187*sst(.016,.075,db) if part!='FuelDoor' else np.full(len(db),.016)
                back=pm.safe_shift(V[u],N[u],inner,-N[u]*depth[:,None])
                backwall=V-N*.0033
                backwall[u]=back
                emit(part,'CarPart',back,-N[u],mt(.08,len(u)),inner[:,::-1],(.15,.16,.17,.53))
        pm.flange(emit,part,V,N,F[name==part],insets.get(part),backwall,contacts)
    V=V0
    m=(name=='Body')&(ce[:,0]>.05)&(ce[:,0]<3.55)
    u,inv=np.unique(F[m],return_inverse=True);inv=inv.reshape(-1,3)
    emit('Interior','CarBlack',pm.safe_shift(V[u],N[u],inv,-N[u]*.024),-N[u],mt(0,len(u)),inv[:,::-1])
    for x in interior("v60",dict(ws=c.ws,bl=c.bl,zbelt=1.0,yl=.725,zTm=1.42,sill=.20,wspan=c.wspan)): add("Interior",x)
    for port in key.mouths:port.make(c,emit)
    from plate_mount import install as plate
    plate_host=plate(c,emit)
    detail(c,add,emit)
    for pn,Lq in variants(c,"v60",parts).items():
        for q in Lq: add(pn,q)
    from structure import fit
    fit(c,emit)
    from door_trim import door_cards
    door_cards(c,emit,V,F,name)
    save_source(c,'Models/Cars/v60/surface.json',key)
    os.makedirs('stage3/build',exist_ok=True)
    os.makedirs('stage3/tex',exist_ok=True)
    for pn,pieces in parts.items():
        for j,item in enumerate(pieces):
            if len(item[4])<350 or item[0] in ('CarLens','CarBody','CarLampH','CarLampT'):continue
            pieces[j]=decim.piece(item,.0012 if pn=='Interior' else .00030,.015)
    info=dict(id="v60",intake_parents=plate_host|{p.name+side:p.spec["mount"] for p in key.mouths for side in (("L","R") if p.pair else ("",))},wx=WX,R=c.R,L=L,W=W,H=H,zbelt=1.0,ws=c.ws,bl=c.bl,wspan=c.wspan,yW=[.922,.922],ref=[.2,.25,.3],yl=.725,zTm=1.42,sill=.2,lampz=[.71,.80]); pickle.dump((info,parts),open("stage3/build/v60.pkl","wb")); print("v60",{p:sum(len(x[4]) for x in v) for p,v in parts.items()})
    for s_,v in(("D",(212,212,212)),("N",(128,128,255)),("M",(255,0,0,0))): Image.new("RGB" if len(v)==3 else "RGBA",(64,64),v).save(f"stage3/tex/T_v60_{s_}.png")
def sideY(c,x,z): Y=np.linspace(1.0,.3,701); return Y[(c.f(np.full(701,float(x)),Y,np.full(701,float(z)))<0).argmax()]
def nrm(c,p): g=grad(c.f,np.atleast_2d(np.asarray(p,float)))[1]; return g/np.linalg.norm(g,axis=1)[:,None]
def mesh_f(fn,lo,hi,h,mat,col,metal=0.):
    v,q=nets(fn,lo,hi,h); g=grad(fn,v,h*.5)[1]; n=g/np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]; return (mat,v,n,np.tile([metal,0],(len(v),1)),np.vstack([q[:,[0,1,2]],q[:,[0,2,3]]]),np.tile(col,(len(v),1)))
def mir(q): m,v,n,u,f,cc=q; return m,v*[1,-1,1],n*[1,-1,1],u,f[:,::-1],cc
def ribbon(c,P,w,depth,mat,col,front,h=.006,n=60):
    """沿 (y,z) 折线贴着车面、沉入 depth 的半圆导光条"""
    P=np.array(P,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P[:,:2],axis=0),axis=1))]; t=np.linspace(0,s[-1],n); y,z=I(t,s,P[:,0]),I(t,s,P[:,1]); y,z=[nd.gaussian_filter1d(q,1.2,mode="nearest") for q in(y,z)]; ww=I(t,s,P[:,2]) if P.shape[1]>2 else np.full(n,w); x=surfx(c.f,y,z,L,front); p=np.c_[x,y,z]; N=nrm(c,p); T=np.gradient(p,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]; B=np.cross(N,T); p=p-N*depth; S=[]
    for i in range(n): S.append([p[i]+B[i]*ww[i]/2*np.cos(a)+N[i]*h*np.sin(a) for a in np.linspace(0,np.pi,7)])
    S=np.array(S); m=7; V=S.reshape(-1,3); F=[]; A=np.linspace(0,np.pi,7); NN=np.array([[B[i]*np.cos(a)*.6+N[i]*np.sin(a)+N[i]*.2 for a in A] for i in range(n)]).reshape(-1,3); NN/=np.linalg.norm(NN,axis=1)[:,None]
    for i in range(n-1):
        for j in range(m-1): a=i*m+j; F+=[(a,a+1,a+m+1),(a,a+m+1,a+m)]
    F=np.array(F); q=V[F]; fn=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0]); F=F[:,::-1] if (fn*NN[F].mean(1)).sum()<0 else F; return (mat,V,NN,np.zeros((len(V),2)),F,np.tile(col,(len(V),1)))
def detail(c,add,emit):
    both=lambda p,q:(add(p,q),add(p,mir(q)))
    # 牌照板
    x=float(surfx(c.f,.0,.73,L,False)[0]); add("Trunk",mesh_f(rbox((x-.002,0,.728),(.009,.262,.060),.006),(x-.03,-.29,.65),(x+.02,.29,.80),.006,"CarPart",(.025,.026,.028,.45)))
    # 大灯：T 形日行灯 + 四颗矩阵透镜 + 眉板
    both("LampF",ribbon(c,[(.535,.698,.016),(.68,.717,.026),(.852,.744,.034)],0,.010,"CarLampH",(.95,.98,1.,.1),True,.005)); both("LampF",ribbon(c,[(.846,.790,.020),(.853,.742,.030),(.838,.676,.022)],0,.011,"CarLampH",(.95,.98,1.,.1),True,.005,30))
    both("LampF",ribbon(c,[(.545,.7245,.004),(.68,.743,.004),(.82,.767,.004)],0,.012,"CarPart",(.5,.5,.51,.15),True,.004)); both("LampF",ribbon(c,[(.56,.684,.004),(.68,.697,.004),(.82,.717,.004)],0,.012,"CarPart",(.5,.5,.51,.15),True,.004))
    t8=np.arange(12)*np.pi/6
    for y,z,r in((.772,.776,.0140),(.735,.772,.0140),(.655,.753,.0125),(.622,.746,.0105),(.775,.683,.0195),(.725,.678,.0185),(.665,.670,.0180),(.628,.668,.0150)):
        rim=surfx(c.f,y+r*np.cos(t8),z+r*np.sin(t8),L); T=tilt(rim,y+r*np.cos(t8),z+r*np.sin(t8),.95)
        for s in(1,-1): [emit("LampF",m,*place(T[0],np.array([rim.mean()-.014,y,z]),s,v,n,f,u),cc) for m,v,n,u,f,cc in bowl(np.zeros(3),r,"p")]
    # 尾灯导光条
    RD=(.95,.035,.02,.1)
    for P in([(.600,1.235,.016),(.672,.995,.018),(.722,.950,.022),(.790,.930,.020)],[(.712,.862,.014),(.806,.862,.014)],[(.822,.868,.020),(.842,.785,.020)],[(.842,.780,.018),(.706,.776,.018)],[(.655,.776,.018),(.475,.776,.018),(.405,.812,.012)]): both("TailgateLamp" if P[0][0]==.655 else "LampR",ribbon(c,P,0,.010,"CarLampT",RD,False,.005))
    both("LampR",ribbon(c,[(.712,.888,.012),(.765,.888,.012)],0,.002,"CarPart",(.75,.75,.76,.15),False,.003))
    # 尾翼（车顶延长）+ 高位刹车灯
    S=[]
    for y in np.linspace(-.526,.526,41):
        a=abs(y); e=1-(a/.526)**8*.55; zf=lambda x:float(I(x,c._x,c._zr))-.18*a*a; xt=.352+.10*a*a+(1-e)*.09; S.append([(.52,y,zf(.52)+.0015),(.44,y,zf(.44)+.004*e),(xt+.012,y,zf(xt)+.010*e),(xt,y,zf(xt)+.004),(xt+.006,y,zf(xt)-.010),(xt+.075,y,zf(xt)-.036),(.52,y,zf(.52)-.045)])
    add("Trunk",_loft(S,"CarBody",(1,1,1,1))); S=[[(.3555+.10*y*y,y,1.3005-.18*y*y),(.3535+.10*y*y,y,1.3005-.18*y*y),(.3535+.10*y*y,y,1.309-.18*y*y),(.3555+.10*y*y,y,1.309-.18*y*y)] for y in np.linspace(-.23,.23,21)]; add("TailgateLamp",_loft(S,"CarLampT",(.6,.02,.015,.15)))
    # 行李架、鲨鱼鳍
    X=np.linspace(.67,2.68,70); y=I(X,[.67,1.0,2.0,2.4,2.68],np.array(c.coach.setdefault('roof_rail',[475,480,501,510,521]))*.001); Zr=I(X,c._x,c._zr)-.18*y*y; e=np.minimum((X-.67)/.16,(2.68-X)/.22); lift=.030*np.sqrt(np.clip(1-(1-np.clip(e,0,1))**2,0,1))-.004; S=[]
    for x,yy,z,l in zip(X,y,Zr,lift): S.append([(x,yy-.013,z-.012),(x,yy-.013,z+l-.006),(x,yy-.008,z+l),(x,yy+.006,z+l-.002),(x,yy+.013,z+l-.012),(x,yy+.015,z-.018)])
    both("Body",_loft(S,"CarPart",(.60,.61,.62,.22),1.))
    fin=lambda x,y,z:(np.sqrt((y/(.022*np.clip(1-(z-1.36)/.10,.12,1)))**2+((x-(.845-(z-1.39)*.9))/(.105*np.clip(1-((z-1.36)/.115)**2,.02,1)))**2)-1)*.02
    add("Body",mesh_f(lambda x,y,z:np.maximum(fin(x,y,z),z-1.447),(.70,-.04,1.37),(1.0,.04,1.46),.006,"CarBody",(1,1,1,1)))
    # 门把手、后视镜
    for xh,zh,pn in((1.455,.884,"DoorR"),(2.43,.868,"Door")):
        y=float(sideY(c,xh,zh)); fn=lambda x,yy,z,y=y,xh=xh,zh=zh:smin(rbox((xh,y+.016,zh),(.118,.0075,.0135),.0074)(x,yy,z),np.minimum(rbox((xh+.105,y+.004,zh),(.012,.014,.012),.008)(x,yy,z),rbox((xh-.105,y+.004,zh),(.012,.014,.012),.008)(x,yy,z)),.012); q=mesh_f(fn,(xh-.14,y-.02,zh-.03),(xh+.14,y+.04,zh+.03),.0045,"CarBody",(1,1,1,1)); add(pn+"L",q); add(pn+"R",mir(q))
        cupf=lambda x,yy,z:(np.sqrt(((x-xh)/.062)**2+((z-zh+.012)/.026)**2)-1)*.02
        t=np.linspace(0,2*np.pi,33)[:-1]; p=np.c_[xh+.062*np.cos(t),0*t,zh-.010+.026*np.sin(t)]; p[:,1]=[float(sideY(c,a,b))+.0016 for a,_,b in p]; p=np.vstack([p,[[xh,y+.0008,zh-.01]]]); n=nrm(c,p); i=np.arange(32); f=np.c_[i,(i+1)%32,np.full(32,32)]; k=np.cross(p[f[0,1]]-p[f[0,0]],p[f[0,2]]-p[f[0,0]])[1]; f=f if k>0 else f[:,::-1]; q=("CarPart",p,n,np.zeros((33,2)),f,np.tile((.018,.019,.021,.5),(33,1))); add(pn+"L",q); add(pn+"R",mir(q))
    from door_trim import MIRRORS,mirror_pair
    mirror_pair(c,emit,c.coach.setdefault('mirror',MIRRORS[c.k]))
if __name__=="__main__": build(os.environ.get("SURFACE_JSON"))
