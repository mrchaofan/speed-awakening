"""行人构件（朝向 +x，脚底 z=0）。全部程序化雕刻：头部网格在眼鼻口处加密并按高斯位移成形；四肢为多截面放样带衣褶。
由 parts.py exec。UV.x=摆动符号（±1），UV.y=到髋/肩关节的距离，供 Ped 材质摆臂迈步。顶点色 a：1=上衣可染色，.55=皮肤，.5=头发，其余为布料。"""
def smn(V,F):
    fn=np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]); N=np.zeros_like(V); [np.add.at(N,F[:,k],fn) for k in range(3)]; return N/np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]
def grid(g,V,col,uv=None,wrap=True,flip=False):
    """V: 行×列×3 网格；列向闭合。法线整体平滑"""
    m,n=V.shape[:2]; i,j=np.meshgrid(np.arange(m-1),np.arange(n if wrap else n-1),indexing="ij"); i,j=i.ravel(),j.ravel(); k=(j+1)%n; F=np.vstack([np.c_[i*n+j,i*n+k,(i+1)*n+k],np.c_[i*n+j,(i+1)*n+k,(i+1)*n+j]]); F=F[:,::-1] if flip else F; P=V.reshape(-1,3)
    a=np.linalg.norm(np.cross(P[F[:,1]]-P[F[:,0]],P[F[:,2]]-P[F[:,0]]),axis=1); F=F[a>1e-10]; col=np.asarray(col,float); g.add("Ped",P,F,uv,col.reshape(-1,4) if col.ndim==3 else col,N=smn(P,F))
def gs(x,s): return np.exp(-(x/s)**2)
def sst(a,b,x): t=np.clip((x-a)/(b-a),0,1); return t*t*(3-2*t)
def head(g,c,s,skin,hair,style,seed,age=0,female=False):
    r=np.random.default_rng(seed); c=np.array(c,float); t=np.linspace(-np.pi,np.pi,38,endpoint=False); ph=t-.70*np.sin(t); q=np.linspace(0,1,29); th=np.pi*(q+.075*np.sin(2*np.pi*q)*1.0); TH,PH=np.meshgrid(th,ph,indexing="ij")
    dx,dy,dz=np.sin(TH)*np.cos(PH),np.sin(TH)*np.sin(PH),np.cos(TH); fr=np.clip(dx,0,1); lo=np.clip(-dz,0,1); jw=.30 if female else .22
    X=.092*dx*(1-.06*fr); Y=.078*dy*(1-jw*lo**1.6); Z=.116*np.sign(dz)*abs(dz)**.93; X=np.where(dx<0,X*(1-.42*lo**1.3),X); X+=.010*fr*sst(-.075,-.108,Z)                       # 下颌收窄、后脑内收、下巴略前
    f=fr>.25; ay=abs(Y); nw=1.12 if not female else .92
    X+=f*(.0235*nw*gs(Y,.0105+.006*sst(.02,-.022,Z))*np.where(Z>-.021,sst(.026,-.018,Z),sst(-.036,-.021,Z)))                                              # 鼻梁到鼻尖
    X+=f*(-.0085*gs(ay-.031,.015)*gs(Z-.014,.012)+.0045*gs(ay-.028,.022)*gs(Z-.034,.008)+.0035*gs(ay-.043,.016)*gs(Z+.018,.018))                            # 眼窝、眉弓、颧骨
    X+=f*(.0040*gs(Y,.027)*gs(Z+.0505,.0050)+.0044*gs(Y,.023)*gs(Z+.0610,.0060)-.0035*gs(Y,.026)*gs(Z+.0555,.0022)-.0025*gs(Y,.02)*gs(Z+.072,.006))        # 唇
    V=np.stack([X,Y,Z],-1); col=np.empty(V.shape[:2]+(4,)); col[:]=skin; base=np.array(skin[:3])
    def mix(w,cc): col[...,:3]=col[...,:3]*(1-w[...,None])+np.array(cc)*w[...,None]
    mix(f*.45*gs(ay-.043,.017)*gs(Z+.018,.017),base*[1.18,.80,.74]); mix(f*.35*gs(Y,.014)*gs(Z+.018,.012),base*[1.15,.82,.76]); mix(f*.55*gs(ay-.031,.017)*gs(Z-.015,.011),base*[.62,.52,.50])
    mix(f*np.clip(1.3*gs(Y,.0255)*(gs(Z+.0505,.0050)+gs(Z+.0610,.0058)),0,1)*(.85 if female else .6),(base*[1.15,.52,.50]) if female else base*[1.0,.62,.58]); mix(f*.75*gs(Y,.024)*gs(Z+.0555,.0022),base*.25); mix(f*.6*gs(ay-.0075,.004)*gs(Z+.031,.004),base*.3)
    mix(f*np.clip(1.5*gs(ay-.030,.0165)*gs(Z-.0335-.05*(ay-.03)*(ay<.045),.0042 if not female else .0030),0,1)*.92,np.array(hair[:3])*.8+.004)
    if not female and age<2: mix(f*.16*sst(-.035,-.06,Z),base*.45)
    if age>1: mix(f*.35*(gs(ay-.03,.018)*gs(Z+.004,.003)+gs(ay-.0335-.25*(-.03-Z),.0035)*sst(-.02,-.03,Z)*sst(-.075,-.06,Z)),base*.5)
    grid(g,c+V*s,col,flip=True)
    for y in(-1,1):                                                            # 眼球、虹膜、上眼睑、耳
        e=c+np.array([.0705,y*.0305,.0135])*s; ball(g,"Ped",e,np.array([.0122,.0135,.0068])*s,(.50,.47,.44,.5),n=10,k=7); ball(g,"Ped",e+np.array([.0093,y*-.0006,-.0004])*s,np.array([.0042,.0058,.0058])*s,(.018,.010,.007,.4),n=8,k=5)
        a=np.linspace(-1,1,7); L=np.stack([e+s*np.c_[.0135-.0045*a*a,y*.0148*a,.0054*(1-.75*a*a)],e+s*np.c_[.0085-.0045*a*a,y*.0165*a,.0100*(1-.6*a*a)]]); grid(g,L,(*(base*.42),.55),wrap=False,flip=y>0); grid(g,L,(*(base*.42),.55),wrap=False,flip=y<0)
        k=np.linspace(0,2*np.pi,11)[:-1]; R=[]
        for rr,dy_ in((1.,.0),(1.05,.010),(.80,.014),(.55,.007),(.2,.006)): R.append(c+s*np.c_[-.004+.0165*rr*np.cos(k)-.004*np.sin(k),y*(.0755+dy_)*np.ones(10),.000+.030*rr*np.sin(k)-.004*np.cos(k)])
        grid(g,np.stack(R),(*(base*[1.05,.86,.8]),.55),flip=y>0)
    # 头发：同一头型外扩成壳，发际线外沉入头皮
    zf={"short":.060,"part":.056,"long":.058,"bob":.054,"bun":.066,"grey":.070,"cap":.050,"tail":.062}[style]; HL=np.where(dx>.0,-.028+(zf+.028)*sst(.18,.62,dx),-.028-.034*sst(0,-.5,dx)); HL=HL-(.010*gs(PH-.55*(1 if seed%2 else -1),.35) if style=="part" else 0)
    if style in("short","part","grey","cap"): HL=np.where(dx>.0,.020+(zf+.006-.020)*sst(.22,.60,dx)-.034*gs(dx-.20,.10)*(style!="grey"),.034-.092*sst(.0,-.42,dx))      # 男发：露耳、有鬓角
    if style in("bob","long"): HL=np.where(dx>.0,-.095+(zf+.095)*sst(.28,.66,dx),-.12)
    m=sst(-.004,.010,Z-HL+.0016*np.sin(PH*23+seed)); th_={"short":.012,"part":.018,"long":.020,"bob":.024,"bun":.011,"grey":.009,"cap":.012,"tail":.013}[style]; str_=np.sin(PH*31+4*np.sin(TH*3+seed))*.5+np.sin(PH*57+seed)*.5
    D=np.stack([dx,dy,dz*.9],-1); O=-.010+(.010+th_*(1+.22*str_*(style!="cap")))*m+(.006*sst(.2,.9,dz)*(style in("part","short")))*m; HV=np.stack([.092*dx,.0785*dy*(1-.12*lo),.116*np.sign(dz)*abs(dz)**.93],-1); HV[...,0]=np.where(dx<0,HV[...,0]*(1-.25*lo),HV[...,0]*.985)
    hc=np.empty(col.shape); hc[:]=hair; hc[...,:3]*=(1+.35*str_)[...,None]; grid(g,c+(HV+D*O[...,None])*s,hc,flip=True)
    if style in("bob","long"):                                                 # 披发：耳后一整片
        L=.10 if style=="bob" else .24; a=np.linspace(.36*np.pi,1.64*np.pi,22); zz=np.linspace(.02,-L,9); R=[]
        for z in zz: u=(.02-z)/(.02+L); R.append(np.c_[(.098+.004*np.sin(a*19+seed)-.012*u*u)*np.cos(a)-.004,(.094+.004*np.sin(a*23+seed)+.006*u)*np.sin(a)*(1-.18*u*u),np.full(22,z)])
        R=np.stack(R); h2=np.empty(R.shape[:2]+(4,)); h2[:]=hair; h2[...,:3]*=(1+.4*np.sin(a*31))[None,:,None]; grid(g,c+R*s,h2,wrap=False,flip=True); grid(g,c+R*[.93,.93,1]*s,h2*[.5,.5,.5,1],wrap=False)
    if style=="bun": ball(g,"Ped",c+np.array([-.085,0,.085])*s,np.array([.038,.042,.038])*s,hair,n=12,k=8)
    if style=="tail":
        R=[]; k=np.arange(9)*2*np.pi/9
        for u in np.linspace(0,1,8): rr=.022*np.sin(np.pi*min(u*.9+.12,1))+.004; R.append(np.c_[-.098-.035*np.sin(u*2.2)+rr*np.cos(k),rr*1.1*np.sin(k),.045-.20*u+0*k])
        grid(g,c+np.stack(R)*s,hair,flip=True)
    if style=="cap":
        cc=(.05,.07,.12,.8); k=np.arange(20)*2*np.pi/20; R=[c+s*np.c_[(.104*w)*np.cos(k),(.090*w)*np.sin(k),np.full(20,z)] for w,z in((1.0,.048),(1.02,.066),(.97,.092),(.80,.118),(.45,.133),(.02,.137))]; grid(g,np.stack(R),cc)
        a=np.linspace(-1.05,1.05,11); B=np.stack([c+s*np.c_[.10*np.cos(a),.086*np.sin(a),.052+0*a],c+s*np.c_[.168*np.cos(a*.72),.082*np.sin(a),.036+.010*np.cos(a)]]); grid(g,B,cc,wrap=False,flip=True); grid(g,B-[0,0,.004*s],cc,wrap=False)
def path(g,P,Ra,Rb,col,sw=0,piv=0.,n=14,fold=0.,seed=0,cap=False):
    """沿折线 P 的多截面管；Ra 前后半径、Rb 左右半径；fold 衣褶幅度，在弯折处加密"""
    P=np.array(P,float); d=np.linalg.norm(np.diff(P,axis=0),axis=1); S=np.r_[0,np.cumsum(d)]; m=max(int(S[-1]/.030),4); u=np.linspace(0,S[-1],m+1); C=np.stack([np.interp(u,S,P[:,k]) for k in range(3)],-1)
    if len(P)>2: C[1:-1]=gaussian_filter1d(C,1.1,axis=0,mode="nearest")[1:-1]
    ra,rb=np.interp(u,S,Ra),np.interp(u,S,Rb); T=np.gradient(C,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]; yv=np.array([0,1,0.]); fx=np.cross(yv,T); fx/=np.maximum(np.linalg.norm(fx,axis=1),1e-9)[:,None]; sy=np.cross(T,fx); a=np.arange(n)*2*np.pi/n
    bend=sum(gs(u-S[k],.07) for k in range(1,len(P)-1)) if len(P)>2 else 0*u; w=fold*(.35+1.3*bend+.9*sst(S[-1]*.8,S[-1],u))
    r_=1+(w[:,None]*(np.sin(u[:,None]*88+1.8*np.sin(a*1+seed)+seed)*.6+np.sin(u[:,None]*51-2.1*np.cos(a+seed*.7))*.5))
    V=C[:,None]+fx[:,None]*(np.cos(a)[None,:,None]*(ra[:,None]*r_)[...,None])+sy[:,None]*(np.sin(a)[None,:,None]*(rb[:,None]*r_)[...,None])
    if cap: V=np.concatenate([V,C[-1:,None]+0*V[-1:]],0)
    c4=np.empty(V.shape[:2]+(4,)); c4[:]=np.asarray(col) if np.ndim(col)==1 else np.array([[np.interp(x,S,np.array(col)[:,k]) for k in range(4)] for x in list(u)+([u[-1]] if cap else [])])[:,None]
    if fold: k=min(len(r_),len(c4)); c4[:k,:,:3]*=np.clip(1+(r_[:k]-1)*3.2,.6,1.2)[...,None]
    uv=np.c_[np.full(V.shape[0]*V.shape[1],float(sw)),np.maximum(piv-V[...,2].ravel(),0)]; grid(g,V,c4,uv,flip=False)
def hand(g,p,y,s,skin,sw,piv,curl=.5,dirn=(0,0,-1)):
    p=np.array(p,float); d=np.array(dirn,float); d/=np.linalg.norm(d); sd=np.array([1.,0,0]) if abs(d[0])<.7 else np.array([0,0,1.]); n=np.cross(d,sd)*y; uv=lambda V:np.c_[np.full(len(V),float(sw)),np.maximum(piv-V[:,2],0)]
    def fin(pts,r): 
        k=np.arange(6)*np.pi/3; V=[]
        for j,q in enumerate(pts): V.append(q+np.outer(np.cos(k),sd)*r[j]+np.outer(np.sin(k),n)*r[j])
        V=np.stack(V); grid(g,V,skin,uv(V.reshape(-1,3)),flip=bool(np.dot(np.cross(sd,n),d)<0)); 
    k=np.arange(10)*2*np.pi/10; V=np.stack([p+d*z*s+np.outer(np.cos(k),sd)*a*s+np.outer(np.sin(k),n)*b*s for z,a,b in((-.02,.024,.021),(.01,.027,.017),(.045,.038,.015),(.078,.039,.013),(.086,.030,.006))]); grid(g,V,skin,uv(V.reshape(-1,3)),flip=bool(np.dot(np.cross(sd,n),d)<0))
    for i,(o,L) in enumerate(((.029,.062),(.010,.070),(-.010,.066),(-.028,.052))): b=p+(d*.078+sd*o)*s; m_=b+(d*(1-.3*curl)-n*curl*.55)*L*.5*s; e=m_+(d*(1-.9*curl)-n*curl*.9)*L*.5*s; fin([b,m_,e,e+d*.002],[.0088*s,.0080*s,.0066*s,.0015*s])
    b=p+(d*.022+sd*.030)*s; m_=b+(d*.030+sd*.018-n*.008)*s; fin([b,m_,m_+(d*.028+sd*.002-n*.012)*s,m_+(d*.030-n*.012)*s],[.0115*s,.0098*s,.0078*s,.0015*s])
def shoe(g,x,y,z,s,col,sw,piv,sole=(.55,.54,.50,.8)):
    n=14; k=np.arange(n)*2*np.pi/n
    def ring(w,zz,xo=0): L=.132*w; cx=np.cos(k); return np.c_[x+(.045+xo)*s+L*s*np.sign(cx)*abs(cx)**.75,y+(.046+.006*cx)*w*s*np.sign(np.sin(k))*abs(np.sin(k))**.8,np.full(n,z+zz*s)]
    for R,c in(((ring(.98,.0),ring(1.02,.006),ring(1.02,.024),ring(.97,.027)),sole),((ring(.97,.024),ring(.97,.042),ring(.86,.062,-.012),ring(.55,.085,-.05),ring(.42,.108,-.062)),col)): V=np.stack(R); grid(g,V,c,np.c_[np.full(V.shape[0]*n,float(sw)),np.maximum(piv-V[...,2].ravel(),0)])
def person(kind,h,skin,hair,leg,female=False,extra=None,style="short",seed=0,age=0,top="jacket",shoes=(.03,.03,.03,.8)):
    g=G(); s=h/1.72; SH=np.array([1,1,1,1.]); sit=kind=="sit"; z0=-.42*s if sit else 0; hp=.90*s+z0; sh=1.42*s+z0; w=(.140 if female else .163)*s; hv=1.0 if not female else .90
    skirt=top=="dress"; stoop=.035*s if age>1 else 0
    for y in(-1,1):
        sw=y if kind=="walk" else 0; hy=y*.088*s; lc=skin if skirt else leg; f_=0 if skirt else .035
        if sit:
            path(g,[(-.03*s,hy,hp),(.21*s,hy*1.3,hp+.015),(.43*s,hy*1.5,hp-.01),(.425*s,hy*1.5,hp-.22*s),(.41*s,hy*1.5,.085)],np.array([.088,.082,.062,.056,.060])*s*hv,np.array([.09,.082,.064,.056,.056])*s*hv,lc,0,0,fold=f_,seed=seed+y); shoe(g,.40*s,hy*1.5,0,s,shoes,0,0)
        else:
            path(g,[(0,hy*.96,hp+.02),(.012*s,hy,.70*s),(.022*s,hy,.47*s),(.0,hy,.25*s),(-.004*s,hy,.075*s)],np.array([.090,.086,.064,.060,.062])*s*hv,np.array([.074,.078,.060,.055,.056])*s*hv,lc,sw,hp,fold=f_,seed=seed+y) if not skirt else path(g,[(0,hy*.9,hp-.1),(.018*s,hy,.47*s),(-.012*s,hy,.30*s),(0,hy,.06*s)],np.array([.08,.053,.050,.034])*s,np.array([.075,.050,.047,.033])*s,skin,sw,hp)
            shoe(g,-.01*s,hy,0,s,shoes,sw,hp)
        a0=np.array([stoop,y*w,sh-.052*s]); as_=-sw*.8
        if kind=="phone" and y>0: P=[a0,(.055*s,y*(w+.055*s),1.14*s+z0),(.235*s,y*.075*s,1.20*s+z0)]; hd=(.75,-.35*y,.55)
        elif sit: P=[a0,(.06*s,y*(w+.05*s),1.14*s+z0),(.27*s,y*(w-.02),1.00*s+z0)]; hd=(1,0,-.25)
        elif extra=="umbrella" and y>0: P=[a0,(.02*s,y*(w+.05*s),1.13*s),(.20*s,y*(w-.02),1.24*s)]; hd=(.5,0,.85); as_=0
        elif extra=="bang" and y>0: P=[a0,(.12*s,y*(w+.03),1.22*s),(.20*s,y*(w-.02),1.43*s)]; hd=(0,-.4,1); as_=0
        else: P=[a0,(.0+stoop,y*(w+.045*s),1.14*s+z0),(.055*s+stoop,y*(w+.052*s),.885*s+z0)]; hd=(.12,0,-1)
        P=np.array(P); short=top in("tee","dress"); piv=sh; ra=np.array([.064,.049,.040])*s*hv
        pre=P[0]+np.array([0,-y*.062*s,.040*s])                       # 肩头收进躯干，避免袖口缺角
        if short: m_=P[0]*.42+P[1]*.58; path(g,[pre,P[0],m_],np.r_[ra[0]*.62,ra[[0,1]]*[.97,1.12]],np.r_[ra[0]*.62,ra[[0,1]]*[.95,1.12]],SH,as_,piv,n=12,fold=.02,seed=seed+3*y); path(g,[P[0]*.5+P[1]*.5,P[1],P[2]],np.array([.043,.038,.026])*s*hv,np.array([.043,.038,.028])*s*hv,skin,as_,piv,n=12)
        else: path(g,np.vstack([pre,P]),np.r_[ra[0]*.62,ra*[.98,1.05,1.0]],np.r_[ra[0]*.62,ra*[.95,1.02,1.0]],SH,as_,piv,n=12,fold=.045,seed=seed+3*y); path(g,[P[2]-(P[2]-P[1])*.05,P[2]+(P[2]-P[1])/np.linalg.norm(P[2]-P[1])*.03*s],np.array([.026,.025])*s,np.array([.028,.026])*s,skin,as_,piv,n=10)
        ball(g,"Ped",a0+[0,-y*.012*s,.0],np.array([.064,.052,.056])*s*hv,SH,(as_,.0),n=12,k=7)
        e=P[2]+(P[2]-P[1])/np.linalg.norm(P[2]-P[1])*.022*s; hand(g,e,y,s*(.92 if female else 1),skin,as_,piv,.75 if (extra in("umbrella","bang") and y>0) or kind=="phone" else .42,hd)
    n=26; t=np.arange(n)*2*np.pi/n; ct,sn=np.cos(t),np.sin(t)                    # 躯干（上衣）：下摆外翻、腰线、胸背、肩斜
    bust=.018 if female else .006; low=-.20 if top=="coat" else (-.44 if skirt else -.075); low=low if not sit else -.02
    prof=[(low,.150 if skirt or top=="coat" else .118,.215 if skirt else .185 if top=="coat" else .168),(low*.45,.128,.178),(.06,.108,.150 if not female else .140),(.18,.104,.146 if not female else .126),(.30,.112,.164 if not female else .146),(.40,.114,.180 if not female else .158),(.475,.098,.180 if not female else .156),(.515,.076,.135),(.545,.058,.074),(.572,.052,.058)]
    zz=np.array([p[0] for p in prof]); zq=np.linspace(zz[0],zz[-1],24 if not skirt else 30); A_=np.interp(zq,zz,[p[1] for p in prof]); B_=np.interp(zq,zz,[p[2] for p in prof]); A_=gaussian_filter1d(A_,.8,mode="nearest"); B_=gaussian_filter1d(B_,.8,mode="nearest"); V=np.zeros((len(zq),n,3)); c4=np.ones((len(zq),n,4))
    for i,z in enumerate(zq):
        fo=(.030 if top!="tee" else .018)*(gs(z-.10,.09)+.5*gs(z-low,.06))*np.sin(z*95+2.2*np.sin(t+seed)+seed)+(.045*sst(.05,low,z)*np.sin(t*7+seed) if skirt else 0)
        V[i]=np.c_[A_[i]*ct*(1+fo)+bust*np.clip(ct,0,1)*(gs(abs(sn)-.42,.33)*gs(z-.335,.06))+stoop/s*sst(.2,.5,z)+.004*(1-ct)*0,B_[i]*np.sign(sn)*abs(sn)**.92*(1+fo*.6),np.full(n,z)]*s; c4[i,:,:3]*=np.clip(1+fo*3.4,.65,1.15)[:,None]
    V[...,2]+=hp; 
    if top in("jacket","shirt","coat"): zpw=(abs(sn)<.13)&(ct>0); c4[:,zpw]=(.32,.32,.32,1.) if top!="shirt" else (.8,.8,.8,1.)
    if top=="tee": c4[(zq>.24)&(zq<.36)][:,:]*=1
    c4[-2:]=(.55,.55,.55,1.) if top!="tee" else c4[-2:]; grid(g,V,c4); u_=V[0]; grid(g,np.stack([u_*[1,1,1],np.c_[u_[:,:2]*.80,u_[:,2]+.03*s]]),(.10,.10,.10,1.),flip=True)
    if top in("jacket","coat","shirt"):                                          # 翻领
        a=np.linspace(.13*np.pi,1.87*np.pi,20); R=np.stack([np.c_[.062*np.cos(a)+stoop/s,.066*np.sin(a),np.full(20,.585)],np.c_[.080*np.cos(a)+stoop/s+.012*(np.cos(a)>.5),.092*np.sin(a),.545-.035*np.clip(np.cos(a),0,1)]])*s+[0,0,hp]; grid(g,R,(.72,.72,.72,1.),wrap=False,flip=True); grid(g,R,(.4,.4,.4,1.),wrap=False)
        for y in(-1,1):
            if top!="shirt" and __import__("os").environ.get("SA_RAW_PEOPLE"): g.box("Ped",(.112*s,y*.085*s,hp+.055*s),(.012,.075*s,.012),(.35,.35,.35,1.),yaw=y*.42)
    if not skirt and not sit: path(g,[(0,0,hp-.055*s),(0,0,hp+.06*s)],np.array([.100,.096])*s*hv,np.array([.148,.138])*s*hv,leg,n=18)
    if sit: ball(g,"Ped",(-.02*s,0,hp+.01),(.125*s,.165*s,.09*s),leg if not skirt else SH,n=14,k=8)
    nk=np.array([stoop+.004*s,0,sh]); path(g,[nk-[.01*s,0,.02*s],nk+[.012*s+stoop*.4,0,.115*s]],np.array([.055,.050])*s*hv,np.array([.054,.048])*s*hv,(*(np.array(skin[:3])*.86),.55),n=14)
    head(g,(.020*s+stoop*1.5,0,sh+.212*s),s*(1.12 if h<1.35 else 1.),skin,hair,style,seed,age,female)
    nh=len(g.d["Ped"]) if extra in("umbrella","bang","cane") else 0               # 伞、扁担、手杖不参与真人贴图
    if extra in("bag","kid"):                                                    # 双肩包：包身圆角、前袋、肩带
        cc=(.05,.08,.16,.8) if extra=="bag" else (.60,.10,.07,.8); k=np.arange(16)*2*np.pi/16; sq=lambda v:np.sign(v)*abs(v)**.45; R=np.stack([np.c_[(-.195+.072*wx*sq(np.cos(k)))*s,.145*wx*sq(np.sin(k))*s,np.full(16,sh-zz_*s)] for wx,zz_ in((.02,.02),(.75,.022),(.95,.05),(1.,.14),(1.02,.30),(.95,.41),(.02,.42))]); grid(g,R,cc,flip=True); g.box("Ped",(-.275*s,0,sh-.29*s),(.035,.20*s,.17*s),tuple(np.array(cc[:3])*.7)+(.8,)); g.box("Ped",(-.292*s,0,sh-.215*s),(.006,.17*s,.008),(.4,.4,.4,.6))
        for y in(-1,1):
            q=[(-.13,.075,-.03),(-.03,.090,.036),(.055,.092,.012),(.112,.098,-.09),(.112,.115,-.20),(.02,.158,-.30)]; q=np.array(q)*s*[1,y,1]+[stoop,0,sh]
            for a_,b_ in zip(q,q[1:]): g.tube("Ped",a_,b_,.013*s,n=5,col=cc,cap=False)
    if extra=="tote":
        g.box("Ped",(.05*s,-(w+.075*s),.62*s),(.30,.085,.27),(.55,.08,.06,.8)); g.box("Ped",(.05*s,-(w+.075*s),.765*s),(.31,.09,.02),(.35,.05,.04,.8)); [g.tube("Ped",(x_,-(w+.075*s),.765*s),(.05*s,-(w+.06*s),.86*s),.007,n=5,col=(.35,.05,.04,.8),cap=False) for x_ in(-.05,.15)]
    if extra=="shop": [g.box("Ped",(.06*s,y*(w+.07*s),.60*s),(.20,.13,.26),c_) for y,c_ in((1,(.75,.12,.10,.7)),(-1,(.86,.86,.84,.7)))]; [g.tube("Ped",(.06*s,y*(w+.07*s),.73*s),(.06*s,y*(w+.055*s),.83*s),.02,.008,n=6,col=(.8,.8,.78,.7),cap=False) for y in(-1,1)]
    if extra=="apron":
        a=np.linspace(-1.15,1.15,13); R=np.stack([np.c_[(aa+.012)*np.cos(a)*s,bb*np.sin(a)*s,np.full(13,hp+z*s)] for z,aa,bb in((-.36,.135,.20),(-.2,.13,.19),(.0,.122,.172),(.12,.112,.156))]); grid(g,R,(.60,.10,.08,.8),wrap=False); a=np.linspace(-.75,.75,9); R=np.stack([np.c_[(aa+.014)*np.cos(a)*s,bb*np.sin(a)*s,np.full(9,hp+z*s)] for z,aa,bb in((.11,.110,.155),(.26,.116,.166),(.40,.120,.150))]); grid(g,R,(.60,.10,.08,.8),wrap=False)
    if kind=="phone": g.box("Ped",(.305*s,.045,1.285*s),(.010,.074,.152),(.02,.02,.025,.6)); g.box("Glow",(.299*s,.045,1.285*s),(.003,.066,.140),(.45,.60,.85,.5))
    if extra=="umbrella":
        b=np.array([.235*s,w-.02,1.30*s]); tp=np.array([.05*s,.02,2.12*s]); g.tube("Metal",b-(tp-b)*.12,tp,.007,n=6,col=(.5,.5,.5,.4)); k=np.arange(16)*2*np.pi/16; R=np.stack([tp+np.c_[r_*np.cos(k)*(1-.05*(np.arange(16)%2)),r_*np.sin(k)*(1-.05*(np.arange(16)%2)),np.full(16,z)-.02*(np.arange(16)%2)*(r_>.4)] for r_,z in((.01,.02),(.18,-.008),(.36,-.065),(.50,-.15),(.56,-.215))]); c5=np.empty(R.shape[:2]+(4,)); c5[:]=(.07,.10,.16,.7); c5[-1]=(.5,.5,.48,.7); grid(g,R,c5,flip=True); grid(g,R,c5*[.5,.5,.5,1],flip=False)
        for q in range(0,16,2): g.tube("Metal",R[1][q]-[0,0,.012],R[4][q]-[0,0,.008],.003,n=3,col=(.4,.4,.4,.4),cap=False)
    if extra=="bang":                                                            # 棒棒：竹棒挑两筐货
        bz=sh+.055*s; q=np.array([(-.95,.0,-.10),(-.5,0,-.02),(0,0,0),(.5,0,-.02),(.95,0,-.10)])+[0,w*.70,bz]; [g.tube("Ped",a_,b_,.021,n=8,col=(.42,.28,.12,.7)) for a_,b_ in zip(q,q[1:])]
        for x_,cc in((-.9,(.50,.36,.17,.8)),(.9,(.46,.33,.15,.8))):
            c_=np.array([x_,w*.70,.42]); k=np.arange(18)*2*np.pi/18; R=np.stack([c_+np.c_[r_*np.cos(k),r_*np.sin(k),np.full(18,z)] for r_,z in((.02,-.17),(.17,-.17),(.20,-.05),(.225,.09),(.21,.10),(.02,.04))]); c5=np.empty(R.shape[:2]+(4,)); c5[:]=cc; c5[:,::2,:3]*=.7; grid(g,R,c5); [g.tube("Ped",c_+[.2*np.cos(a_),.2*np.sin(a_),.09],(x_,w*.70,bz-.09),.006,n=4,col=(.55,.48,.35,.8),cap=False) for a_ in(.7,2.3,3.9,5.5)]
            for j in range(9): a_=j*2.4; ball(g,"Ped",c_+[.11*np.cos(a_)*(j>0),.11*np.sin(a_)*(j>0),.10+.03*(j%3)],(.062,.062,.055),((.75,.22,.03,.6),(.55,.03,.02,.6),(.16,.32,.06,.6))[j%3 if x_>0 else 2],n=8,k=5)
    if extra=="cane": g.tube("Ped",(.13*s,w+.05*s,0),(.10*s,w+.05*s,.80*s),.011,n=6,col=(.16,.08,.04,.6))
    L_=g.d.pop("Ped"); nh=nh or len(L_); g.d["Human"]=L_[:nh]; g.d.update({"Ped":L_[nh:]} if L_[nh:] else {})
    return g
SK=[(.50,.30,.205,.55),(.40,.225,.145,.55),(.58,.37,.27,.55)]; BK,BR,GY=(.014,.011,.010,.5),(.045,.022,.012,.5),(.33,.32,.31,.5); LG=[(.035,.05,.095,.8),(.022,.022,.025,.8),(.20,.165,.115,.8),(.10,.14,.20,.8)]; WHs=(.62,.62,.60,.8)
for i,a in enumerate((dict(h=1.74,skin=SK[0],hair=BK,leg=LG[0],extra="bag",style="short",shoes=WHs),dict(h=1.63,skin=SK[2],hair=BR,leg=LG[1],female=True,extra="tote",style="long",top="coat"),dict(h=1.70,skin=SK[1],hair=GY,leg=LG[2],style="grey",age=2,top="shirt"),dict(h=1.60,skin=SK[0],hair=BK,leg=LG[3],female=True,style="tail",top="tee",shoes=WHs),
    dict(h=1.66,skin=SK[1],hair=BK,leg=LG[1],extra="bang",style="cap",age=2,top="shirt"),dict(h=1.64,skin=SK[2],hair=BK,leg=LG[0],female=True,extra="umbrella",style="bob",top="dress"),dict(h=1.24,skin=SK[2],hair=BK,leg=LG[3],extra="kid",style="part",top="jacket",shoes=WHs),dict(h=1.77,skin=SK[0],hair=BR,leg=LG[2],extra="shop",style="part",top="tee",shoes=WHs))): PARTS[f"H_walk{i}"]=person("walk",seed=11+i,**a)
for i,(k,a) in enumerate((("stand",dict(h=1.72,skin=SK[1],hair=BK,leg=LG[1],extra="apron",style="short",top="tee")),("phone",dict(h=1.63,skin=SK[2],hair=BR,leg=LG[0],female=True,style="bob",top="jacket",shoes=WHs)),("phone",dict(h=1.75,skin=SK[0],hair=BK,leg=LG[3],extra="bag",style="part",top="jacket")),("stand",dict(h=1.58,skin=SK[0],hair=GY,leg=LG[2],female=True,style="bun",age=2,top="shirt")),("stand",dict(h=1.68,skin=SK[1],hair=GY,leg=LG[1],style="cap",age=2,extra="cane",top="jacket")),("stand",dict(h=1.65,skin=SK[2],hair=BR,leg=LG[0],female=True,style="long",top="dress")))): PARTS[f"H_stand{i}"]=person(k,seed=31+i,**a)
for i,a in enumerate((dict(h=1.72,skin=SK[0],hair=BK,leg=LG[0],style="short",top="tee"),dict(h=1.62,skin=SK[2],hair=BR,leg=LG[1],female=True,style="tail",top="jacket"),dict(h=1.70,skin=SK[1],hair=GY,leg=LG[2],style="grey",age=2,top="shirt"),dict(h=1.61,skin=SK[2],hair=BK,leg=LG[3],female=True,style="bob",top="tee"))): PARTS[f"H_sit{i}"]=person("sit",seed=51+i,**a)
import os as _os
if _os.path.exists("stage2/tex/T_people_D.png") and not _os.environ.get("SA_RAW_PEOPLE"):                       # 真人贴图：按可见性投影四视图；结果缓存在 baked.pkl，脚本一改就并行重算
    import pickle,subprocess,sys as _sys,people_sheets as _ps; _c="stage2/people/baked.pkl"; _d=pickle.load(open(_c,"rb")) if _os.path.exists(_c) else {}
    if _d.get("h")!=_ps.sheet_hash(): subprocess.run([_sys.executable,"stage2/scripts/people_sheets.py","bake"],check=True); _d=pickle.load(open(_c,"rb"))
    for n in _ps.NAMES: PARTS[n].d["Human"]=_d[n]
