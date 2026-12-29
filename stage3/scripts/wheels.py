"""参数化轮毂库 + 轮胎 + 刹车。局部系：轴 y（外侧 +y），圆心原点。返回 [(材质,V,N,UV,F,col)]；CarPart 的 UV.x=金属度，col.a=粗糙度。"""
import numpy as np
STY=dict(  # 名称: (辐条列表生成, 描述)
 multi11=dict(n=11,w=(.020,.013),d=.022),  star5=dict(n=5,w=(.062,.050),d=.030), wide5=dict(n=5,w=(.052,.082),d=.026), cup5=dict(n=5,w=(.045,.070),d=.034),
 wata8=dict(n=8,w=(.030,.034),d=.030), twin6=dict(n=6,w=(.020,.018),d=.026,twin=.17), twin5=dict(n=5,w=(.024,.020),d=.028,twin=.20), twin7=dict(n=7,w=(.018,.014),d=.024,twin=.13),
 volvo5=dict(n=5,w=(.026,.050),d=.024,twin=.31,hub=.13,rim=.30), mesh=dict(n=15,w=(.011,.009),d=.018,cross=.24), y5=dict(n=5,w=(.034,.018),d=.028,split=.21), steel=dict(n=12,w=(.05,.075),d=.012,cover=1), turbine=dict(n=16,w=(.018,.020),d=.022,sweep=.25))
STOCK=dict(e46gtr=("multi11",.62,(.58,.59,.6)),ae86=("wata8",.62,(.12,.12,.13)),e30m3=("mesh",.62,(.62,.63,.64)),santana=("steel",.60,(.5,.5,.51)),golf2=("mesh",.62,(.62,.63,.64)),r34=("twin6",.70,(.2,.21,.22)),supra=("wide5",.66,(.5,.51,.52)),fd3s=("star5",.66,(.55,.56,.57)),nsx=("cup5",.65,(.6,.61,.62)),evo9=("y5",.68,(.22,.22,.23)),p993=("cup5",.66,(.6,.61,.62)),r35=("twin7",.72,(.16,.16,.17)),f40=("star5",.69,(.6,.6,.6)),v60=("volvo5",.66,(.62,.63,.64)),p406=("wide5",.62,(.58,.59,.6)))
def lathe(P,n=72,uv=None):
    P=np.asarray(P,float); P=P[::-1] if P[0][0]<.01 else P; m=len(P); t=np.linspace(0,2*np.pi,n+1); V=np.stack([np.outer(P[:,0],np.cos(t)),np.repeat(P[:,1:2],n+1,1),np.outer(P[:,0],np.sin(t))],2)
    d=np.diff(P,axis=0); s=np.stack([d[:,1],-d[:,0]],1); s/=np.maximum(np.linalg.norm(s,axis=1),1e-9)[:,None]; Vs,Ns,Fs,Us=[],[],[],[]
    sm=[None]*m
    for i in range(m-1):                                                    # 折角<40°平滑
        a=s[i]; pa=s[i-1] if i and s[i-1]@a>.76 else a; pb=s[i+1] if i<m-2 and s[i+1]@a>.76 else a; na,nb=a+pa,a+pb; na/=np.linalg.norm(na); nb/=np.linalg.norm(nb); o=len(Vs)*2*(n+1)
        Vs.append(np.vstack([V[i],V[i+1]])); Ns.append(np.vstack([np.c_[na[0]*np.cos(t),0*t+na[1],na[0]*np.sin(t)],np.c_[nb[0]*np.cos(t),0*t+nb[1],nb[0]*np.sin(t)]])); j=np.arange(n); Fs.append(np.vstack([np.c_[j,j+1,n+2+j],np.c_[j,n+2+j,n+1+j]])+o)
    V=np.vstack(Vs); N=np.vstack(Ns); F=np.vstack(Fs); q=np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]])
    # 半径为零的一端是扇形极点，不保留另一半退化三角。
    ok=np.linalg.norm(q,axis=1)>1e-11
    fl=(q*N[F].mean(1)).sum()<0
    F=F[ok]
    return V,N,F[:,::-1] if fl else F
def flat(V,F):
    V=V[F.ravel()]; q=V.reshape(-1,3,3); n=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-12)[:,None]; return V,np.repeat(n,3,0),np.arange(len(V)).reshape(-1,3)
def spoke(r0,r1,a0,a1,w0,w1,d,yf,seg=10):
    """放样辐条：上窄下宽梯形截面、边缘倒角、向内凹"""
    S=[]
    for t in np.linspace(0,1,seg):
        r=r0+(r1-r0)*t; a=a0+(a1-a0)*t; w=(w0+(w1-w0)*t)/2; w*=1+.35*max(0,(t-.85)/.15)+.35*max(0,(.12-t)/.12); y=yf(r); b=min(.004,w*.35); c,s=np.cos(a),np.sin(a); P=np.array([(-w,-d),(-w,-b),(-w+b,0),(w-b,0),(w,-b),(w,-d)]); S.append(np.stack([r*c-P[:,0]*s,y+P[:,1],r*s+P[:,0]*c],1))
    S=np.array(S); V=S.reshape(-1,3); F=[]
    for i in range(seg-1):
        for j in range(5): p=i*6+j; F+=[(p,p+1,p+7),(p,p+7,p+6)]
    V,N,F=flat(V,np.array(F)); ctr=V.mean(0); 
    # 顶面朝外 +y 判定绕向
    top=np.abs(N[:,1])>.8; 
    if (N[top][:,1]).mean()<0: F=F[:,::-1]; N=-N
    return V,N,F
def wheel(R,width,sty,rr,col,rim_ratio_r=None,disc=(.33,"r")):
    """R 轮胎外半径，width 胎宽(米)，rr 轮圈半径/轮胎半径"""
    out=[]; Ri=R*rr; h=width/2; T=lambda:0
    def add(mat,V,N,F,c,metal=0.): out.append((mat,V,N,np.tile([metal,0],(len(V),1)),F,np.tile(c,(len(V),1))))
    # 轮胎：胎面沟槽 + 胎肩 + 胎侧字环（无文字）
    g=.007; P=[(Ri-.004,-h*.86),(Ri+.012,-h*.96),((R+Ri)/2,-h*1.03),(R-.022,-h*1.0),(R-.007,-h*.9),(R,-h*.80)]
    for c0 in(-.48,-.16,.16,.48): P+=[(R,h*(c0-.055)),(R-g,h*(c0-.045)),(R-g,h*(c0+.045)),(R,h*(c0+.055))]
    P+=[(R,h*.80),(R-.007,h*.9),(R-.022,h*1.0),((R+Ri)/2+.004,h*1.03),((R+Ri)/2,h*1.036),((R+Ri)/2-.004,h*1.03),(Ri+.012,h*.96),(Ri-.004,h*.86)]
    V,N,F=lathe(P,72); add("CarPart",V,N,F,(.018,.018,.019,.82))
    n=72                                                                    # 横向花纹块（胎肩刻槽，用深色小片）
    for s in(-1,1):
        for i in range(n):
            a=2*np.pi*i/n; c,q=np.cos(a),np.sin(a); e=.0035; r=R+.0006; pts=[]
            for y,da in((s*h*.60,0),(s*h*.82,.018)): 
                for k in(-1,1): t=a+da+k*e/R; pts.append((r*np.cos(t),y,r*np.sin(t)))
            v=np.array(pts); f=np.array([(0,1,3),(0,3,2)]); nn=np.tile([c,0,q],(4,1)); z=np.cross(v[1]-v[0],v[3]-v[0]); f=f if z@nn[0]>0 else f[:,::-1]; add("CarPart",v,nn,f,(.004,.004,.004,.95))
    m=(*col,.24)
    lip=h*.90; inn=-h*.88
    V,N,F=lathe([(Ri-.012,inn),(Ri+.003,inn-.004),(Ri+.004,inn+.012),(Ri-.016,inn+.02),(Ri-.024,0),(Ri-.020,lip-.03),(Ri-.013,lip-.008),(Ri-.006,lip+.002),(Ri+.004,lip+.002),(Ri+.004,lip-.012)][::-1]); add("CarPart",V,N,F,m,1.)
    S=STY[sty]; rh=.052; k=S["n"]; ctr=lip-min(.045,.17*width) if not S.get("cover") else lip-.018
    yf=lambda r: ctr+(lip-.012-ctr)*np.clip((r-rh)/(Ri-.02-rh),0,1)**1.7
    for i in range(k):
        a=2*np.pi*i/k; w0,w1=S["w"]; sc=Ri/.21; A=[]
        if "twin" in S: h_,r_=S.get("hub",S["twin"]*.55),S.get("rim",S["twin"]*.62); A=[(a-h_,a-r_),(a+h_,a+r_)]
        elif "cross" in S: A=[(a,a+S["cross"]),(a,a-S["cross"])]
        elif "split" in S: A=[(a-.05,a-S["split"]),(a+.05,a+S["split"])]
        elif "sweep" in S: A=[(a,a+S["sweep"])]
        else: A=[(a,a)]
        for a0,a1 in A: v,nn,f=spoke(rh*.8,Ri-.017,a0,a1,w0*sc,w1*sc,S["d"],yf); add("CarPart",v,nn,f,m,1.)
    V,N,F=lathe([(0,ctr+.004),(.022,ctr+.004),(.026,ctr-.002),(.060,ctr-.004),(.068,ctr-.012),(.068,ctr-.035)]); add("CarPart",V,N,F,m,1.)
    V,N,F=lathe([(0,ctr+.0105),(.018,ctr+.010),(.0215,ctr+.005)]); add("CarPart",V,N,F,(.03,.03,.032,.3),.6)
    for i in range(5):                                                      # 螺母
        a=2*np.pi*(i+.5)/5; V,N,F=lathe([(0,.012),(.007,.012),(.0085,.009),(.0085,-.004)],6); V=V+[.044*np.cos(a),ctr-.004,.044*np.sin(a)]; add("CarPart",V,N,F,(.35,.35,.36,.3),1.)
    return out
def brake(rd,front=True,cal=(.45,.02,.02),width=.235,cover=False):
    """轮辋口径、胎宽及偏距共同决定制动器可用空间。刹车盘随轮，卡钳不随轮滚转。
    卡钳跨越制动盘外缘，U 形截面两侧留摩擦片间隙和辐条扫过的净空。
    """
    from coach_shapes import loft,can
    ri=rd/.84
    rd=min(rd,ri-.043)
    cy=.22*width-.073
    centre=width*.45-(.018 if cover else min(.045,.17*width))
    seat=centre-.034
    dr=min(.011,.067*rd)
    ring=[];caliper=[]
    def turned(path,color,metal,n=72):
        v,nn,f=lathe(path,n)
        ring.append(('CarPart',v,nn,np.tile([metal,0],(len(v),1)),f,np.tile(color,(len(v),1))))
    # 法兰与摩擦环分材质。轮盘轴向位置服从轮毂和内辋，轮盘端面有倒角。
    hat=min(.074,rd*.53)
    turned([(.043,cy-dr),(.045,cy-dr-.002),(hat-.002,cy-dr-.002),(hat+.002,cy-dr),
            (hat+.002,cy+dr),(hat-.004,cy+dr+.003),(hat-.009,seat),(.046,seat),(.043,seat-.004),(.043,cy-dr)],
           (.14,.145,.15,.37),.76,56)
    turned([(hat+.002,cy-dr),(rd-.002,cy-dr),(rd,cy-dr+.002),(rd,cy+dr-.002),
            (rd-.002,cy+dr),(hat+.002,cy+dr)],(.35,.36,.375,.31),.95)
    # 盘面小盲孔在金属表面凹圈附近排列，远景并入制动盘。
    for i in range(32):
        a=2*np.pi*i/32; r=rd*(.70+.106*(i%3)); t=np.arange(7)*2*np.pi/7
        p=np.c_[r*np.cos(a)+.0027*np.cos(t),np.full(7,cy+dr+.00032),r*np.sin(a)+.0027*np.sin(t)]
        f=np.array([(0,j+1,j) for j in range(1,6)])
        ring.append(('CarPart',p,np.tile([0,1.,0],(7,1)),np.zeros((7,2)),f,np.tile((.025,.024,.025,.78),(7,1))))
    # 两块弧形铸件通过两座跨桥连接。摩擦面相向安装，端面有倒角。
    base=np.pi*.98 if front else -.03*np.pi
    half=.515 if front else .417
    inner=max(hat+.007,rd*.67)
    outer=rd+.008
    pad=dr+.0028
    shell=min(.037,.132*width)
    def polar(t,r,y):
        return [r*np.cos(t),cy+y,r*np.sin(t)]
    body=(*cal,.31)
    for side in (1,-1):
        rings=[]
        for q in np.linspace(-1.,1.,17):
            t=base+half*q
            a=inner+.010*q**4
            b=outer-.005*q**4
            lift=shell-.006*q**4
            path=[(a,pad+.002),(a+.002,pad),(b-.002,pad),(b,pad+.002),(b,lift-.004),
                  (b-.005,lift),(a+.009,lift),(a,lift-.006)]
            rings.append([polar(t,r,side*z) for r,z in path])
        caliper.append(loft(rings,body,.19,cap=True,avg=False))
        # 摩擦片背板和制动钳的端部螺栓。
        path=[(inner+.003,dr+.00145),(rd-.003,dr+.00145),(rd-.003,pad+.001),(inner+.003,pad+.001)]
        rings=[[polar(t,r,side*z) for r,z in path] for t in np.linspace(base-half*.83,base+half*.83,11)]
        caliper.append(loft(rings,(.045,.047,.05,.6),.31,cap=True,avg=False))
    for i in (-1,1):
        ts=base+half*(.60*i+np.linspace(-.22,.22,7))
        top=rd+.013
        path=[(rd+.0035,-shell+.008),(top-.003,-shell+.008),(top,-shell+.011),
              (top,shell-.011),(top-.003,shell-.008),(rd+.0035,shell-.008)]
        caliper.append(loft([[polar(t,r,y) for r,y in path] for t in ts],body,.18,cap=True,avg=False))
        caliper.append(can(polar(base+i*half*.66,inner+.017,shell-.004),[0,1,0],
                    [(0.,.0054),(.004,.0054),(.005,.0045)],(.14,.14,.15,.44),.7,n=8))
    return ring,caliper
