"""道路施工封闭套件：真实尺寸建模。局部系：x 沿构件长向，y 朝来车方向（正面），z 上，单位米。
返回 {网格名: G}、物理表 {网格名: (类别, 断裂能J, 质量kg)}，以及标志牌图集 T_work_D。"""
import sys,math; sys.path.insert(0,"stage2/scripts")
import numpy as np
from meshlib import G
CON=(.60,.59,.56,1); YEL=(.72,.42,.015,.55); BLK=(.022,.022,.024,.6); RED=(.56,.035,.02,.48); WHT=(.74,.74,.71,.45); ORG=(.72,.13,.012,.5); STL=(.42,.44,.46,.45); DRT=.62
# 图集格：名 → (u0,v0,u1,v1)
CELL=dict(close=(0,0,.5,.25),slow=(.5,0,1,.25),turn=(0,.25,.5,.5),info=(.5,.25,.75,.75),safe=(0,.5,.5,.625),keep=(0,.625,.5,.75),warn=(.75,.25,1,.5),yb=(0,.75,1,.8125),rw=(0,.8125,1,.875),mesh=(.75,.5,1,.75))
def atlas(path):
    from PIL import Image,ImageDraw,ImageFont,ImageFilter
    S=2048; A=Image.new("RGB",(S,S),(90,90,90)); d=ImageDraw.Draw(A); F=lambda k:ImageFont.truetype("/System/Library/Fonts/STHeiti Medium.ttc",k); O,K,W=(232,104,12),(16,16,18),(236,236,230)
    def panel(c,bg): x0,y0,x1,y1=[int(v*S) for v in CELL[c]]; d.rectangle((x0,y0,x1-1,y1-1),fill=bg); return x0,y0,x1,y1
    def txt(cx,cy,s,k,col): d.text((cx,cy),s,font=F(k),fill=col,anchor="mm",stroke_width=max(1,k//40),stroke_fill=col)
    def frame(b,col,w=12,m=16): d.rounded_rectangle((b[0]+m,b[1]+m,b[2]-m,b[3]-m),28,outline=col,width=w)
    def digger(cx,cy,s,col):                                         # 施工人物图形
        P=lambda *q:[(cx+x*s,cy+y*s) for x,y in q]; d.ellipse((cx-.02*s,cy-.42*s,cx+.15*s,cy-.25*s),fill=col); d.line(P((.03,-.22),(-.10,.05)),fill=col,width=int(.12*s)); d.line(P((-.10,.05),(.02,.20),(-.02,.40)),fill=col,width=int(.075*s)); d.line(P((-.10,.05),(-.18,.22),(-.26,.40)),fill=col,width=int(.075*s)); d.line(P((.02,-.16),(.16,-.02),(.24,.02)),fill=col,width=int(.055*s)); d.line(P((-.02,-.08),(.40,.26)),fill=col,width=int(.032*s)); d.polygon(P((.22,.40),(.52,.40),(.42,.24),(.33,.27)),fill=col)
    b=panel("close",O); frame(b,K); txt((b[0]+b[2])//2,b[1]+165,"道路封闭",190,K); txt((b[0]+b[2])//2,b[1]+375,"禁止通行 请绕行",112,K)
    b=panel("slow",O); frame(b,K); digger(b[0]+215,b[1]+262,360,K); txt(b[0]+660,b[1]+165,"前方施工",150,K); txt(b[0]+660,b[1]+350,"减速慢行",150,K)
    b=panel("turn",(18,18,20)); 
    for i in range(5): x=b[0]+70+i*190; d.polygon([(x,b[1]+40),(x+100,b[1]+40),(x+190,b[1]+256),(x+100,b[1]+472),(x,b[1]+472),(x+90,b[1]+256)],fill=(240,176,8))
    b=panel("info",(30,74,140)); frame(b,W,6,14); x=(b[0]+b[2])//2; txt(x,b[1]+80,"施工公告",84,W); rows=("工程名称  道路综合整治工程","施工内容  挡墙加固 管网改造","　　　　  路面铺装 护栏更新","施工时间  每日 7:00—22:00","安全须知  进入现场必须戴","　　　　  安全帽 服从指挥","车辆行人  请按标志绕行","文明施工  给您带来不便","　　　　  敬请谅解")
    for i,r in enumerate(rows): d.text((b[0]+44,b[1]+158+i*62),r,font=F(33),fill=W)
    d.rectangle((b[0]+40,b[1]+738,b[2]-40,b[1]+980),fill=W); digger(b[0]+150,b[1]+862,190,(30,74,140)); d.text((b[0]+260,b[1]+790),"注意安全",font=F(52),fill=(200,30,20)); d.text((b[0]+260,b[1]+872),"安全生产",font=F(44),fill=(30,74,140))
    b=panel("safe",(20,92,62)); txt((b[0]+b[2])//2,(b[1]+b[3])//2,"安全施工  文明施工",112,W); b=panel("keep",(22,78,150)); txt((b[0]+b[2])//2,(b[1]+b[3])//2,"施工重地  闲人免进",112,W)
    b=panel("warn",(120,122,124)); cx=(b[0]+b[2])//2; T=lambda m:[(cx,b[1]+22+m*2),(b[2]-14-m*1.73,b[3]-40-m),(b[0]+14+m*1.73,b[3]-40-m)]; d.polygon(T(0),fill=K); d.polygon(T(12),fill=(244,186,10)); d.polygon(T(20),fill=K); d.polygon(T(38),fill=(244,186,10)); digger(cx-6,b[1]+330,250,K)
    for c,a_,b_ in(("yb",(240,176,8),K),("rw",(206,28,20),W)):
        b=panel(c,a_)
        for x in range(b[0]-200,b[2]+200,160): d.polygon([(x,b[3]),(x+80,b[3]),(x+80+128,b[1]),(x+128,b[1])],fill=b_)
        if c=="rw": b=panel(c,a_); [d.rectangle((x,b[1],x+127,b[3]-1),fill=b_) for x in range(b[0],b[2],256)]
    b=panel("mesh",(24,80,48)); [d.line((b[0]+i,b[1],b[0]+i,b[3]),fill=(16,56,34),width=2) for i in range(0,512,8)]; [d.line((b[0],b[1]+i,b[2],b[1]+i),fill=(16,56,34),width=2) for i in range(0,512,8)]
    # 风吹日晒：低频褪色、向下流的污痕、细颗粒
    r=np.random.default_rng(12); X=np.asarray(A).astype(float); lo=np.asarray(Image.fromarray((r.random((24,24))*255).astype("u1")).resize((S,S),Image.BICUBIC)).astype(float)/255; st=np.asarray(Image.fromarray((r.random((6,220))*255).astype("u1")).resize((S,S),Image.BICUBIC)).astype(float)/255; X*=(.84+.20*lo)[...,None]; X=X*(1-.20*np.clip(st-.55,0,1)[...,None]*2)+np.array([70,62,50])*.20*np.clip(st-.55,0,1)[...,None]*2; X+=r.normal(0,3,X.shape); A=Image.fromarray(np.clip(X,0,255).astype("u1")); 
    x0,y0,x1,y1=0,int(.875*S),S,S; ImageDraw.Draw(A).rectangle((x0,y0,x1,y1),fill=(120,122,124)); A.save(path)
def card(g,c,x0,x1,z0,z1,y,flip=False,rep=None):
    """图集贴片：正面朝 +y（flip 朝 -y）。观察者看 +y 面时，x 大的一侧在左"""
    u0,v0,u1,v1=CELL[c]; 
    if rep: u1=u0+(u1-u0)*rep
    e=.002; u0+=e;u1-=e;v0+=e;v1-=e; q=[(x1,y,z0),(x0,y,z0),(x0,y,z1),(x1,y,z1)] if not flip else [(x0,y,z0),(x1,y,z0),(x1,y,z1),(x0,y,z1)]; g.quad("Work",*q,uv=((u0,v1),(u1,v1),(u1,v0),(u0,v0)))
def ring_loft(g,mat,R,col,cap0=True,cap1=True,cols=None):
    """一串闭合环（同点数，绕 z 逆时针，自下而上）放样，连续法线；cols 可逐环给色"""
    n=len(R[0]); V=np.vstack(R); F=[]; 
    for k in range(len(R)-1): i=np.arange(n); j=(i+1)%n; F+=[np.c_[k*n+i,k*n+j,(k+1)*n+j],np.c_[k*n+i,(k+1)*n+j,(k+1)*n+i]]
    F=np.vstack(F); t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); N=np.zeros_like(V); [np.add.at(N,F[:,k],fn) for k in range(3)]; C=np.repeat(np.array(cols if cols is not None else [col]*len(R),float),n,0); g.add(mat,V,F,None,C,N=N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None])
    for r,on,up in((R[0],cap0,-1),(R[-1],cap1,1)):
        if on: c=r.mean(0); i=np.arange(n); f=np.c_[i,(i+1)%n,np.full(n,n)]; g.add(mat,np.vstack([r,c]),f if up>0 else f[:,::-1],None,(cols[0 if up<0 else -1] if cols is not None else col))
def rrect(a,b,r,z,k=5):
    """圆角矩形环，半长 a、半宽 b"""
    o=[]
    for sx,sy,t0 in((1,1,0),(-1,1,1),(-1,-1,2),(1,-1,3)):
        for t in np.linspace(0,1,k): q=(t0+t)*math.pi/2; o.append((sx*(a-r)+r*math.cos(q),sy*(b-r)+r*math.sin(q),z))
    return np.array(o)
def rbox(g,mat,c,s,r,col,yaw=0):
    """倒角方盒：上下缘各一圈斜面"""
    a,b,h=[x/2 for x in s]; R=[rrect(a-r,b-r,r*.7,-h,3),rrect(a,b,r,-h+r,3),rrect(a,b,r,h-r,3),rrect(a-r,b-r,r*.7,h,3)]; cy,sy=math.cos(yaw),math.sin(yaw); R=[np.c_[q[:,0]*cy-q[:,1]*sy,q[:,0]*sy+q[:,1]*cy,q[:,2]]+c for q in R]; ring_flat(g,mat,R,col)
def ring_flat(g,mat,R,col):
    n=len(R[0]); 
    for A,B in zip(R,R[1:]):
        i=np.arange(n); j=(i+1)%n; g.add(mat,np.vstack([A,B]),np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]),None,col)
    for r,up in((R[0],-1),(R[-1],1)): c=r.mean(0); i=np.arange(n); f=np.c_[i,(i+1)%n,np.full(n,n)]; g.add(mat,np.vstack([r,c]),f if up>0 else f[:,::-1],None,col)
def plate(g,mat,A,B,C,D,col): g.quad(mat,A,B,C,D,col)
def njb():
    """新泽西混凝土护栏墩：长 2.0 底宽 0.60 高 0.90；底脚 7.5 cm 竖直、55° 坡、84° 坡；底部两道叉车槽、两只贯通起吊孔、端部连接环、反光片"""
    g=G(); L=1.0; pr=[(.300,0),(.300,.075),(.172,.255),(.100,.875),(.078,.900)]; wa=lambda z:np.interp(z,[.255,.875],[.172,.100])
    xs=[-L,-L+.02,-.62,-.44,.44,.62,L-.02,L]; ins=[.018,0,0,0,0,0,0,.018]                    # 端部倒角、两道叉车槽
    def prof(i,slot): p=[(max(y-ins[i],.02),z-(ins[i] if z>.89 else 0)) for y,z in pr]; return [(p[0][0]-.028,.095),(p[1][0]-.018,.095),*p[2:]] if slot else p
    for k in range(7):
        slot=k in(2,4); a,b=prof(k,slot),prof(k+1,slot); x0,x1=xs[k],xs[k+1]
        for sd in(1,-1):
            for m in range(4):
                if m==2 and k==3 : continue
                (y0,z0),(y1,z1)=a[m],a[m+1]; (w0,h0),(w1,h1)=b[m],b[m+1]; q=[(x1,sd*w0,h0),(x0,sd*y0,z0),(x0,sd*y1,z1),(x1,sd*w1,h1)]; dk=.78 if m<2 else 1.; g.quad("Concrete",*(q if sd>0 else [q[1],q[0],q[3],q[2]]),(CON[0]*dk,CON[1]*dk,CON[2]*dk,1))
        g.quad("Concrete",(x0,-a[4][0],a[4][1]),(x1,-b[4][0],b[4][1]),(x1,b[4][0],b[4][1]),(x0,a[4][0],a[4][1]),CON)
        h_=.095 if slot else 0; w0_,w1_=a[0][0],b[0][0]; g.quad("Concrete",(x0,w0_,h_),(x1,w1_,h_),(x1,-w1_,h_),(x0,-w0_,h_),(.2,.2,.19,1))      # 底面
        if slot: [g.quad("Concrete",*[(x,s_*y_,z_) for y_,z_ in((-.3,0),(.3,0),(.3,.095),(-.3,.095))],(.2,.2,.19,1)) for x,s_ in((x0,1),(x1,-1))]      # 叉车槽两侧
    for x,s in((-.62,1),(-.44,-1),(.44,1),(.62,-1)):                                        # 叉车槽两侧壁
        q=[(x,-.3,0),(x,.3,0),(x,.28,.095),(x,-.28,.095)]; g.quad("Concrete",*(q if s>0 else q[::-1]),(.3,.3,.28,1))
    for k,s in((0,-1),(7,1)):
        p=prof(k,False); q=[(xs[k],y,z) for y,z in p]+[(xs[k],-y,z) for y,z in p[::-1]]; c=np.mean(q,0); n=len(q); f=np.array([(i,(i+1)%n,n) for i in range(n)]); g.add("Concrete",np.vstack([q,c]),f if s>0 else f[:,::-1],None,CON)
    # 中段上坡面：两只起吊孔贯通
    r=.045; hz=.60
    for sd in(1,-1):
        for x0,x1,hx in((-.44,0,-.24),(0,.44,.24)):
            th=np.arange(16)*2*np.pi/16; ci=np.c_[hx+r*np.cos(th),hz+r*np.sin(th)]; ou=[]
            for t in th: c,s=math.cos(t),math.sin(t); k=min((x1-hx)/c if c>1e-6 else (x0-hx)/c if c<-1e-6 else 9,(.875-hz)/s if s>1e-6 else (.255-hz)/s if s<-1e-6 else 9); ou.append((hx+c*k,hz+s*k))
            ou=np.array(ou); cs=[(x1,.875),(x0,.875),(x0,.255),(x1,.255)]; P3=lambda q:np.c_[q[:,0],sd*wa(q[:,1]),q[:,1]]; V=np.vstack([P3(ci),P3(ou),P3(np.array(cs))]); i=np.arange(16); j=(i+1)%16; F=[*np.c_[i,16+i,16+j],*np.c_[i,16+j,j]]
            for m,(cx,cz) in enumerate(cs):                                                 # 四个角补三角
                a=math.atan2(cz-hz,cx-hx)%(2*math.pi); k=int(a/(math.pi/8)); F.append((16+k,32+m,16+(k+1)%16))
            F=np.array(F); g.add("Concrete",V,F[:,::-1] if sd>0 else F,None,CON)
            if sd>0: A=P3(ci); B=A*[1,-1,1]; g.add("Concrete",np.vstack([A,B]),np.vstack([np.c_[i,16+i,16+j],np.c_[i,16+j,j]]),None,(.16,.155,.15,1))
    for s in(1,-1):                                                                        # 端部钢连接环
        for z in(.30,.66): q=[(s*L,-.04,z),(s*(L+.045),-.04,z),(s*(L+.045),.04,z),(s*L,.04,z)]; [g.tube("Metal",q[i],q[i+1],.008,n=6,col=(.20,.13,.09,.8)) for i in range(3)]
    for sd in(1,-1):                                                                       # 黄黑斜纹反光膜，贴着上坡面
        for x0,x1 in((-.94,-.46),(.46,.94)):
            z0,z1=.60,.78; y0,y1=sd*(wa(z0)+.003),sd*(wa(z1)+.003); u=.21; v0,v1=CELL["yb"][1]+.004,CELL["yb"][3]-.004; q=[(x1,y0,z0),(x0,y0,z0),(x0,y1,z1),(x1,y1,z1)]; q=q if sd>0 else [(x0,y0,z0),(x1,y0,z0),(x1,y1,z1),(x0,y1,z1)]; g.quad("Work",*q,uv=((0,v1),(u,v1),(u,v0),(0,v0)))
    return g
def horse(col):
    """水马：长 1.35 底宽 0.50 高 0.86 的滚塑壳体；腰部凹槽、模压筋、反光带、注水盖、排水塞、底部叉车脚"""
    g=G(); dk=lambda k:(col[0]*k,col[1]*k,col[2]*k,col[3]); H=[(0.,.655,.235,.05,.5),(.03,.672,.250,.06,.55),(.16,.675,.250,.06,.7),(.20,.665,.225,.06,.8),(.23,.650,.185,.06,.85),(.36,.642,.168,.06,.95),(.38,.632,.156,.055,.9),(.50,.628,.150,.055,.95),(.52,.636,.158,.055,1),(.72,.628,.140,.055,1),(.80,.622,.128,.055,1),(.845,.605,.108,.05,1),(.862,.575,.080,.04,1)]
    ring_loft(g,"Paint",[rrect(a,b,r,z,5) for z,a,b,r,_ in H],col,cols=[dk(k) for *_,k in H])
    for sd in(1,-1):                                                                       # 三道竖向模压筋
        for x in(-.36,0,.36): rbox(g,"Paint",(x,sd*.150,.45),(.085,.05,.44),.014,dk(.94))
        for s in(1,-1): rbox(g,"Paint",(s*.40,sd*.225,.035),(.20,.06,.07),.012,dk(.45))
    B=[rrect(a+.003,b+.003,.055,z,5) for z,a,b in((.560,.6345,.1545),(.680,.630,.1445))]; n=len(B[0]); i=np.arange(n); j=(i+1)%n; g.add("Paint",np.vstack(B),np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]),None,WHT if col[1]<.3 else RED)
    g.tube("Paint",(.38,0,.855),(.38,0,.885),.045,n=14,col=BLK); g.tube("Paint",(.38,0,.885),(.38,0,.893),.036,.03,n=14,col=BLK); g.tube("Paint",(.672,0,.09),(.690,0,.09),.024,n=10,col=BLK)
    for s in(1,-1): rbox(g,"Paint",(s*.655,0,.40),(.05,.10,.30),.014,dk(.8))
    return g
def cone():
    """70 cm 橡胶锥桶：八角倒角底座、双反光带、空心顶"""
    g=G(); rbox(g,"Paint",(0,0,.018),(.38,.38,.036),.012,BLK); [rbox(g,"Paint",(x*.14,y*.14,.004),(.07,.07,.008),.002,BLK) for x in(-1,1) for y in(-1,1)]; n=24; th=np.arange(n)*2*np.pi/n; ra=lambda z:np.interp(z,[.036,.06,.69],[.150,.134,.030]); C=lambda z,e=0.:np.c_[np.cos(th)*(ra(z)+e),np.sin(th)*(ra(z)+e),np.full(n,z)]
    ring_loft(g,"Paint",[C(z) for z in(.036,.06,.2,.45,.68)]+[C(.695,-.004),C(.69,-.014),C(.62,-.02)],ORG,cap0=False,cap1=True,cols=[(ORG[0]*k,ORG[1]*k,ORG[2]*k,.5) for k in(.5,.7,.9,1,1,1,.4,.1)])
    for z0,z1 in((.27,.38),(.47,.56)): ring_loft(g,"Paint",[C(z0,.0025),C(z1,.0025)],WHT,False,False)
    return g
def rail():
    """铁马：2.0×1.1 m 钢管围栏，弯角框、竖杆、两只横脚、反光牌"""
    g=G(); r=.019; P=[(-.98,0,.14),(-.98,0,1.0),(-.955,0,1.06),(-.90,0,1.085),(.90,0,1.085),(.955,0,1.06),(.98,0,1.0),(.98,0,.14)]; [g.tube("Paint",a,b,r,n=8,col=YEL,cap=False) for a,b in zip(P,P[1:]+P[:1])]
    [g.tube("Paint",(x,0,.14),(x,0,1.085),.009,n=6,col=YEL,cap=False) for x in np.linspace(-.82,.82,11)]
    for x in(-.72,.72): g.tube("Paint",(x,-.30,.03),(x,.30,.03),.018,n=8,col=BLK); [g.tube("Paint",(x,s*.29,.03),(x,s*.29,0),.022,n=8,col=BLK) for s in(1,-1)]; g.tube("Paint",(x,0,.03),(x,0,.14),.018,n=8,col=YEL)
    rbox(g,"Paint",(0,.012,.72),(1.10,.012,.20),.004,WHT); card(g,"yb",-.53,.53,.63,.81,.0195,rep=.32); card(g,"yb",-.53,.53,.63,.81,.0045,True,rep=.32)
    for s in(1,-1): g.tube("Metal",(s*.98,0,.35),(s*1.02,0,.35),.008,n=6,col=STL); g.tube("Metal",(s*.98,0,.80),(s*1.02,0,.80),.008,n=6,col=STL)
    return g
def hoard(face):
    """施工围挡：2.4×2.1 m 压型钢板，方管框、立柱、底部混凝土配重、背撑、黄黑警示带；face 为图案格名"""
    g=G(); L=1.2; base=dict(safe=(.018,.20,.105),keep=(.022,.13,.34),none=(.018,.20,.105))[face]; col=(*base,.55); xs=[];ys=[]; x=-L+.06; p=.15
    while x<L-.07: xs+=[x,x+.05,x+.075,x+.125]; ys+=[0,0,.028,.028]; x+=p
    xs=np.r_[np.array(xs)[np.array(xs)<L-.06],L-.06]; ys=np.r_[np.array(ys)[:len(xs)-1],0]
    for sd,o in((1,.001),(-1,-.001)): A=np.c_[xs,ys+o,np.full(len(xs),.32)]; B=A+[0,0,1.72]; g.strip("Paint",A,B,(*[c*(1 if sd>0 else .75) for c in base],.55),flip=sd>0)
    for z in(.29,2.07): rbox(g,"Paint",(0,.014,z),(2*L,.05,.06),.006,(.62,.62,.60,.5))
    for x in(-L+.03,0,L-.03): rbox(g,"Paint",(x,-.035,1.05),(.06,.06,2.10),.006,(.62,.62,.60,.5)); g.tube("Metal",(x,-.06,1.55),(x,-.72,.14),.02,n=8,col=STL); g.tube("Metal",(x,-.06,.16),(x,-.72,.10),.016,n=8,col=STL)
    for x in(-L+.03,0,L-.03): rbox(g,"Concrete",(x,-.72,.10),(.34,.28,.20),.025,CON); rbox(g,"Concrete",(x,-.02,.075),(.26,.26,.15),.02,CON)
    rbox(g,"Paint",(0,.035,.145),(2*L-.02,.012,.23),.004,WHT); card(g,"yb",-L+.02,L-.02,.045,.245,.0425,rep=.75); [rbox(g,"Paint",(x,.045,z),(.022,.012,.022),.004,(.3,.3,.3,.4)) for x in np.linspace(-L+.12,L-.12,9) for z in(.60,1.55)]
    if face!="none": rbox(g,"Paint",(0,.036,1.30),(1.90,.012,.50),.004,WHT); card(g,face,-.93,.93,1.065,1.535,.0435)
    return g
def sign(face,w,h,z0):
    """可移动标志牌：铝板折边、方管 A 形架、横撑、沙袋压脚"""
    g=G(); zc=z0+h/2; rbox(g,"Metal",(0,.0,zc),(w,.018,h),.006,(.5,.52,.54,.4)); card(g,face,-w/2+.012,w/2-.012,z0+.012,z0+h-.012,.0105)
    for x in(-w*.34,w*.34):
        g.tube("Metal",(x,-.027,z0+h-.06),(x,-.027,.012),.016,n=8,col=STL); g.tube("Metal",(x,-.04,z0+h-.06),(x,-.52,.012),.016,n=8,col=STL); g.tube("Metal",(x,-.027,.22),(x,-.43,.22),.010,n=6,col=STL)
        for y in(-.027,-.52): rbox(g,"Paint",(x,y,.012),(.06,.07,.024),.006,BLK)
    g.tube("Metal",(-w*.34,-.43,.22),(w*.34,-.43,.22),.012,n=6,col=STL); g.tube("Metal",(-w*.34,-.027,.22),(w*.34,-.027,.22),.012,n=6,col=STL)
    for x,q in((-w*.18,.15),(w*.20,-.2)):                                                  # 沙袋
        k=14; th=np.arange(k)*2*np.pi/k; R=[np.c_[x+np.cos(th)*a+np.sin(th*2)*.012,-.36+np.sin(th)*b,np.full(k,z)+.016*np.cos(th*3+q)*(z>.03)] for z,a,b in((.0,.17,.09),(.03,.215,.125),(.075,.225,.135),(.12,.19,.11),(.145,.11,.06))]; ring_loft(g,"Paint",[r+[0,0,.0] for r in R],(.30,.27,.20,.9))
    return g
def beacon():
    """施工警示灯：立杆、夹座、电池盒、琥珀色棱纹灯罩"""
    g=G(); g.tube("Metal",(0,0,0),(0,0,.24),.014,n=8,col=STL); rbox(g,"Metal",(0,0,.012),(.14,.12,.024),.005,STL); rbox(g,"Paint",(0,0,.29),(.15,.075,.12),.014,YEL); n=20; th=np.arange(n)*2*np.pi/n; rr=.082*(1+.05*np.cos(th*10))
    ring_loft(g,"Paint",[np.c_[np.cos(th)*.088,y_*np.ones(n),.43+np.sin(th)*.088][:,[0,1,2]] for y_ in(.030,-.030)],BLK)
    for sd in(1,-1): ring_loft(g,"Blink",[np.c_[np.cos(th*sd)*rr*k,np.full(n,sd*y),.43+np.sin(th*sd)*rr*k][::-1] for k,y in((1,.030),(1,.045),(.78,.062),(.4,.070))],(1,.36,.02,1),cap0=False)
    return g
def arrow():
    """导向灯牌：太阳能板、钢架、底部水泥配重；箭头由 LED 灯珠组成"""
    g=G(); rbox(g,"Paint",(0,0,1.75),(1.50,.06,.86),.012,BLK); [rbox(g,"Paint",(x,.03,z),(a,.03,b),.006,YEL) for x,z,a,b in((0,2.165,1.50,.03),(0,1.335,1.50,.03),(-.735,1.75,.03,.86),(.735,1.75,.03,.86))]
    D=[(x,0) for x in np.linspace(-.56,.44,9)]+[(.56-k*.115,s*k*.10) for k in range(0,4) for s in((1,-1) if k else (1,))]+[(.10-k*.115,s*k*.10) for k in range(1,4) for s in(1,-1)]
    for x,z in D: g.tube("Blink",(-x,.028,1.75+z),(-x,.046,1.75+z),.026,.020,n=10,col=(1,.42,.03,1));
    for x in(-.5,.5): g.tube("Metal",(x,-.02,1.33),(x,-.02,.25),.026,n=8,col=STL); g.tube("Metal",(x,-.02,1.15),(x,-.62,.22),.018,n=8,col=STL); rbox(g,"Concrete",(x,-.02,.12),(.46,.36,.24),.03,CON); rbox(g,"Concrete",(x,-.66,.11),(.40,.30,.22),.03,CON)
    g.tube("Metal",(-.5,-.02,.62),(.5,-.02,.62),.018,n=8,col=STL); rbox(g,"Paint",(0,-.14,.62),(.42,.20,.30),.02,(.45,.46,.46,.5)); A=[(-.42,-.28,2.24),(.42,-.28,2.24),(.42,.18,2.44),(-.42,.18,2.44)]; g.quad("Paint",*A,(.012,.018,.05,.2)); g.quad("Metal",*[(x,y,z-.02) for x,y,z in A[::-1]],STL); [g.tube("Metal",a,b,.012,n=6,col=STL) for a,b in zip(A,A[1:]+A[:1])]; g.tube("Metal",(0,-.03,2.18),(0,-.05,2.32),.02,n=8,col=STL)
    return g
def tower():
    """移动照明灯塔：发电机箱、拖车底盘与轮胎、支腿、三节桅杆、四只灯头"""
    g=G(); rbox(g,"Paint",(0,0,.78),(1.70,.95,.86),.05,YEL); [rbox(g,"Paint",(x,s*.478,.78),(.50,.012,.50),.008,BLK) for x in(-.42,.40) for s in(1,-1)]; [rbox(g,"Paint",(x,s*.487,.62+k*.07),(.44,.014,.028),.004,(.09,.09,.09,.6)) for k in range(6) for x in(-.42,) for s in(1,-1)]; rbox(g,"Metal",(0,0,.32),(2.1,.86,.08),.012,(.10,.10,.10,.6))
    for s in(1,-1): g.tube("Paint",(-.1,s*.44,.27),(-.1,s*.60,.27),.27,n=22,col=BLK); g.tube("Metal",(-.1,s*.60,.27),(-.1,s*.615,.27),.15,n=16,col=WHT); [ (g.tube("Metal",(x,s*.40,.32),(x*1.12,s*.86,.32),.03,n=8,col=STL),g.tube("Metal",(x*1.12,s*.86,.50),(x*1.12,s*.86,.02),.025,n=8,col=STL),rbox(g,"Metal",(x*1.12,s*.86,.015),(.20,.20,.03),.006,STL)) for x in(-.92,.92)]
    g.tube("Metal",(1.05,0,.32),(1.65,0,.34),.035,n=8,col=(.1,.1,.1,.6)); g.tube("Metal",(1.65,0,.34),(1.65,0,.02),.022,n=8,col=STL)
    for z0,z1,r in((1.2,2.9,.065),(2.8,4.4,.050),(4.3,5.6,.036)): g.tube("Metal",(-.70,0,z0),(-.70,0,z1),r,n=10,col=(.62,.64,.66,.4))
    g.tube("Metal",(-.70,-.62,5.55),(-.70,.62,5.55),.025,n=8,col=STL)
    for y in(-.52,-.18,.18,.52): rbox(g,"Paint",(-.62,y,5.55),(.12,.28,.26),.015,(.12,.12,.12,.5)); g.quad("Glow",(-.555,y-.12,5.44),(-.555,y+.12,5.44),(-.555,y+.12,5.66),(-.555,y-.12,5.66),(1,.90,.72,1))
    return g
def hut():
    """箱式板房：6.0×2.4×2.7 m，压型夹芯板、蓝色包边、角柱、防盗窗、门、空调外机、门灯、踏步"""
    g=G(); W,D,H=3.0,1.2,2.62; wall=(.70,.71,.70,.55); blue=(.03,.12,.34,.5)
    def corr(a,b,z0,z1):
        a,b=np.array(a,float),np.array(b,float); L=np.hypot(*(b-a)); u=(b-a)/L; o=np.array([u[1],-u[0]]); n=max(int(L/.19),1); s=[];h=[]
        for k in range(n): s+=[k/n,(k+.45)/n,(k+.55)/n,(k+.95)/n]; h+=[0,0,.012,.012]
        s=np.r_[s,1.]; h=np.r_[h,0.]; P=a+np.outer(s*L,u)+np.outer(h,o); g.strip("Paint",np.c_[P,np.full(len(P),z0)],np.c_[P,np.full(len(P),z1)],wall)
    corr((W,D),(-W,D),.18,2.5); corr((-W,D),(-W,-D),.18,2.5); corr((-W,-D),(W,-D),.18,2.5); corr((W,-D),(W,D),.18,2.5)
    for s in(1,-1): rbox(g,"Paint",(0,s*(D+.01),.11),(2*W+.06,.09,.18),.01,blue); rbox(g,"Paint",(0,s*(D+.02),2.56),(2*W+.12,.12,.16),.012,blue); rbox(g,"Paint",(s*(W+.01),0,.11),(.09,2*D+.06,.18),.01,blue); rbox(g,"Paint",(s*(W+.02),0,2.56),(.12,2*D+.12,.16),.012,blue); [rbox(g,"Paint",(s*W,t*D,1.33),(.11,.11,2.4),.012,blue) for t in(1,-1)]; [rbox(g,"Concrete",(s*2.6,t*.95,.0),(.35,.35,.20),.02,CON) for t in(1,-1)]
    g.quad("Metal",(-W-.06,-D-.06,2.63),(W+.06,-D-.06,2.63),(W+.06,D+.06,2.66),(-W-.06,D+.06,2.66),(.35,.38,.40,.5)); [rbox(g,"Metal",(x,0,2.665),(.04,2*D,.03),.006,(.38,.41,.43,.5)) for x in np.linspace(-W+.3,W-.3,10)]
    g.quad("Metal",(-W-.06,D+.06,2.63),(W+.06,D+.06,2.63),(W+.06,-D-.06,2.63),(-W-.06,-D-.06,2.63),(.35,.38,.40,.5)); g.quad("Paint",(-W,D,.18),(W,D,.18),(W,-D,.18),(-W,-D,.18),wall)      # 顶板与地板的底面
    y=D+.03
    for x in(1.75,-1.35): rbox(g,"Paint",(x,y,1.45),(1.34,.05,1.0),.008,(.62,.64,.65,.4)); [g.quad("Window",(x+c+.30,y+.028,1.02),(x+c-.30,y+.028,1.02),(x+c-.30,y+.028,1.88),(x+c+.30,y+.028,1.88)) for c in(-.315,.315)]; [g.tube("Metal",(x+b,y+.075,.98),(x+b,y+.075,1.92),.007,n=6,col=(.7,.7,.7,.4)) for b in np.linspace(-.62,.62,9)]; [g.tube("Metal",(x-.66,y+.075,z),(x+.66,y+.075,z),.008,n=6,col=(.7,.7,.7,.4)) for z in(.98,1.45,1.92)]
    rbox(g,"Paint",(.30,y,1.20),(.94,.06,2.04),.010,blue); rbox(g,"Paint",(.30,y+.02,1.20),(.82,.05,1.92),.010,(.56,.58,.60,.45)); rbox(g,"Paint",(.30,y+.035,.62),(.62,.035,.55),.02,(.50,.52,.54,.45)); rbox(g,"Paint",(.30,y+.035,1.58),(.62,.035,.80),.02,(.50,.52,.54,.45)); g.tube("Metal",(-.02,y+.10,1.12),(-.02,y+.10,1.30),.011,n=8,col=STL); rbox(g,"Concrete",(.30,D+.34,.07),(1.1,.55,.15),.02,CON)
    rbox(g,"Paint",(-2.55,D+.24,2.05),(.78,.32,.54),.02,(.74,.75,.74,.5)); g.tube("Paint",(-2.62,D+.40,2.05),(-2.62,D+.412,2.05),.20,n=20,col=(.08,.08,.08,.6)); [g.tube("Metal",(-2.62-.2*math.cos(t),D+.415,2.05-.2*math.sin(t)),(-2.62+.2*math.cos(t),D+.415,2.05+.2*math.sin(t)),.004,n=4,col=STL) for t in np.arange(6)*np.pi/6]; [rbox(g,"Metal",(-2.55+s*.3,D+.2,1.76),(.03,.42,.03),.004,STL) for s in(1,-1)]
    rbox(g,"Paint",(.30,D+.10,2.34),(.26,.14,.08),.015,(.2,.2,.2,.5)); rbox(g,"Glow",(.30,D+.10,2.292),(.20,.10,.02),.004,(1,.84,.60,1)); rbox(g,"Paint",(-2.10,y+.01,1.20),(.0,.0,.0) if False else (.02,.02,.02),.004,wall); card(g,"info",2.45,2.92,.95,1.80,y+.012)
    return g
def pipes():
    """水泥管堆：六根 DN800，三二一码放，承口可见，枕木垫底"""
    g=G(); R,r,L=.44,.35,1.15; n=28; th=np.arange(n)*2*np.pi/n
    for x,z in((-.92,0),(0,0),(.92,0),(-.46,.80),(.46,.80),(0,1.60)):
        z+=R+.10; C=lambda q,y:np.c_[x+np.cos(th)*q,np.full(n,y),z+np.sin(th)*q]; 
        for y0,y1,q,f in((-L,L-.16,R,0),(L-.16,L-.14,None,0),(L-.14,L,R+.045,0)):
            A,B=(C(R,y0),C(R+.045,y1)) if q is None else (C(q,y0),C(q,y1)); g.strip("Concrete",A,B,CON,closed=True,smooth=True,flip=True)
        g.strip("Concrete",C(r,-L),C(r,L),(.42,.41,.39,1),closed=True,smooth=True); g.strip("Concrete",C(R+.045,L),C(r,L),CON,closed=True,flip=True); g.strip("Concrete",C(R,-L),C(r,-L),CON,closed=True)
    for y in(-.75,.75): rbox(g,"Paint",(0,y,.05),(3.0,.16,.10),.012,(.24,.15,.08,.85)); [rbox(g,"Paint",(s*1.40,y,.17),(.13,.15,.15),.02,(.24,.15,.08,.85)) for s in(1,-1)]
    return g
def pallet():
    """托盘码放的袋装水泥：木托盘、五层交错袋、绑带"""
    g=G(); w=(.32,.21,.11,.85); [rbox(g,"Paint",(0,y,.135),(1.2,.11,.022),.004,w) for y in np.linspace(-.44,.44,6)]; [rbox(g,"Paint",(x,y,.07),(.10,.10,.09),.006,w) for x in(-.54,0,.54) for y in(-.42,0,.42)]; [rbox(g,"Paint",(x,0,.013),(.10,1.0,.022),.004,w) for x in(-.54,0,.54)]; r=np.random.default_rng(3)
    for k in range(5):
        z=.146+k*.125
        for x,y,a,b in(((-.3,-.31,.29,.145),(.3,-.31,.29,.145),(-.3,0,.29,.145),(.3,0,.29,.145),(-.3,.31,.29,.145),(.3,.31,.29,.145)) if k%2 else ((-.44,-.22,.14,.21),(-.14,-.22,.14,.21),(.16,-.22,.14,.21),(.45,-.22,.14,.21),(-.44,.22,.14,.21),(-.14,.22,.14,.21),(.16,.22,.14,.21),(.45,.22,.14,.21))):
            t=r.uniform(-.03,.03); c=r.uniform(.85,1.05); R=[rrect(a*q,b*q,.045,h,4) for q,h in((.90,0),(1,.03),(1.01,.07),(.93,.115),(.78,.128))]; R=[np.c_[p[:,0]*math.cos(t)-p[:,1]*math.sin(t)+x,p[:,0]*math.sin(t)+p[:,1]*math.cos(t)+y,p[:,2]+z] for p in R]; ring_loft(g,"Paint",R,(.50*c,.46*c,.38*c,.88))
    for x in(-.3,.3): g.quad("Paint",(x-.012,.475,.15),(x-.012,.475,.772),(x+.012,.475,.772),(x+.012,.475,.15),BLK); g.quad("Paint",(x+.012,-.475,.15),(x+.012,-.475,.772),(x-.012,-.475,.772),(x-.012,-.475,.15),BLK); g.quad("Paint",(x-.012,-.475,.772),(x+.012,-.475,.772),(x+.012,.475,.772),(x-.012,.475,.772),BLK)
    return g
# 类别：0 可撞飞 1 高能量才断 2 撞不动。质量为常见产品的大致数值，水马按只灌少量水估
SPEC=dict(J_njb=(2,0,900),J_horse0=(0,0,38),J_horse1=(0,0,38),J_cone=(0,0,3.2),J_rail=(0,0,16),J_hoard0=(1,2500,95),J_hoard1=(1,2500,95),J_hoard2=(1,2500,95),J_sign0=(0,0,24),J_sign1=(0,0,24),J_sign2=(0,0,17),J_sign3=(0,0,30),J_turn=(0,0,20),J_beacon=(0,0,2.4),J_arrow=(1,4000,210),J_tower=(2,0,780),J_hut=(2,0,2600),J_pipes=(2,0,4800),J_pallet=(2,0,1500))
def kit():
    return dict(J_njb=njb(),J_horse0=horse(RED),J_horse1=horse((.70,.69,.66,.5)),J_cone=cone(),J_rail=rail(),J_hoard0=hoard("safe"),J_hoard1=hoard("keep"),J_hoard2=hoard("none"),J_sign0=sign("close",1.5,.75,.62),J_sign1=sign("slow",1.5,.75,.62),J_sign2=sign("warn",.90,.90,.55),J_sign3=sign("info",.90,1.80,.40),J_turn=sign("turn",1.2,.60,.55),J_beacon=beacon(),J_arrow=arrow(),J_tower=tower(),J_hut=hut(),J_pipes=pipes(),J_pallet=pallet())
if __name__=="__main__":
    K=kit(); [print(k,g.tris(),{m:len(v) for m,v in g.d.items()}) for k,g in K.items()]; atlas(sys.argv[1] if len(sys.argv)>1 else "/tmp/T_work_D.png")
