"""灰模阶段的白车身内结构。隔板、内轮罩、塔顶、门槛、行李厢盆与舱口。
附件装配点由同一组轮心、轮胎断面以及可求值外皮反求，长度单位 m。
看不到的焊接层与加强筋布局按安装空间推定，并非厂家维修数据。
"""
import numpy as np
from coach_shapes import (loft,mesh,can,sweep,casting,mirror,transformed,spline,
                          RUBBER,STEEL,TRIM,SILVER,FABRIC,PAINT)
from trim_design import side
from assemble import track,tyre
from shell import sst

def level(c,x,y,up=True):
    x,y=np.broadcast_arrays(np.asarray(x,float),np.asarray(y,float))
    if not x.ndim:return float(level(c,x[None],y[None],up)[0])
    # 取上下覆盖面，初始点处于侧板之间。
    lo=np.full(x.shape,.39)
    hi=np.full(x.shape,c.H+.075 if up else .015)
    for _ in range(16):
        z=.5*(lo+hi);ok=c.f(x,y,z)<0
        lo=np.where(ok,z,lo);hi=np.where(ok,hi,z)
    return (lo+hi)*.5

def bounds(c):
    """前、后舱隔板所在的纵剖面。前轴靠近防火墙的车型给横置缸体留余量。"""
    a,b=c.wx
    rear=dict(f40=1.727,nsx=1.636,p993=1.240,golf2=1.025,v60=1.304)
    return rear.get(c.k,a+.235),min(c.ws[1]+.022,b-.307)

def low(c):
    return float(level(c,sum(c.wx)*.5,0,False))+.022

def axle_width(c,ax):
    # 转向首尾扫过的区域在轮心前后较宽。避让内胎壁，保留上方减振支座。
    t='f' if ax else 'r'
    h=tyre(c.k,t)*.518+.003
    a=np.radians(38. if ax else 0.)
    projection=h*np.cos(a)+(c.R[ax]+.002)*np.sin(a)
    return track(c.k,t,{})-projection-(.023 if ax else .026)

def clearance(c,ax,x):
    """轮胎扫过的横向内界。前舱按正负舵角的包络，后轮按直行。
    转动矩形在给定纵向站位的最内点，局部装配距已计入。"""
    t='f' if ax else 'r'
    r=c.R[ax]+.012
    w=tyre(c.k,t)*.52+.011
    d=abs(np.asarray(x,float)-c.wx[ax])
    angle=np.linspace(0.,np.radians(38. if ax else 0.),21)
    co,si=np.cos(angle),np.sin(angle)
    dx=d[...,None]
    reach=np.maximum(np.minimum((r+dx*co)/np.maximum(si,1e-8),(w-dx*si)/co),
                     np.minimum((r-dx*co)/np.maximum(si,1e-8),(w+dx*si)/co))
    reach=np.maximum(reach.max(-1),0.)
    return track(c.k,t,{})-reach-.017+.25*sst(np.hypot(r,w),np.hypot(r,w)+.11,d)

def arch(c,add):
    for ax,(x,r) in enumerate(zip(c.wx,c.R)):
        # 周向母线由轮心决定。轮口一圈、叶子板内回边、轮罩横向拱顶、侧壁向下落至底板。
        from arches import radius
        ext=radius(c,ax)
        zbase=float(np.max(level(c,np.array([x-ext,x+ext]),.52,False)))+.023
        theta=np.arcsin(np.clip((r-zbase-.048)/ext,.015,.71))
        # 轮口圆弧在轮心以下拉直，端部的两道截面过渡到底板。
        t=np.r_[np.linspace(-theta,0.,6),np.linspace(0.,np.pi,39),np.linspace(np.pi,np.pi+theta,6)]
        drop=np.r_[np.full(6,.048),np.zeros(39),np.full(6,.048)]
        X=x+np.cos(t)*ext; Z=r+np.sin(t)*ext-drop
        outer=side(c,X,Z)-(.034 if c.k=='f40' else .014)
        inner=axle_width(c,ax)
        # 圆拱在内部展开，确保可用空间。顶部受低车头、跳灯底盒约束。
        q=np.array([0.,.04,.20,.60,.92,.986,1.])
        y=outer[:,None]+(inner-outer[:,None])*q
        delta=np.array([0.,.008,.029,.044,.044,.035,.020])
        rr=ext+delta[None]
        if ax and c.k=='e46gtr':
            # 前轮罩上前方冲出灯壳让位。内外两层同步收浅，保留轮口折边和内侧隔板。
            shoulder=sst(.25,.47,t)*(1.-sst(.56,.78,t))
            span=sst(.04,.20,q)*(1.-sst(.60,.92,q))
            rr=rr-.007*shoulder[:,None]*span[None]
        xh=x+np.cos(t[:,None])*rr
        zh=r+np.sin(t[:,None])*rr-drop[:,None]
        cap=level(c,xh,y)-(.023 if ax and c.k=='f40' else .030)
        if ax and c.k=='fd3s':
            # 跳灯底部位于轮罩前沿。将内轮罩前侧沿轮胎扫掠包络收进灯井之后。
            xh-=.033*sst(x+.31,x+.37,xh)*(1.-sst(.50,.592,y))
        zh=np.maximum(np.minimum(zh,cap),level(c,xh,y,False)+.012)
        # 轮缘到舱内形成有厚度的双层曲面，沿内侧终止于竖向隔板。
        surface=np.stack([xh,y,zh],2)
        inside=surface.copy()
        inside[:,:,1]-=.0045*q[None]**5
        inside[:,:,0]+=.004*np.cos(t[:,None])
        inside[:,:,2]+=.004*np.sin(t[:,None])
        for j,skin in enumerate((surface,inside)):
            # 两个面逐渐延展到轮缘，法向相反。壳内表面是吸音衬，外侧为压制金属。
            outward=1 if j else -1
            normal=[0.,0.,outward]
            trim=RUBBER if not j else STEEL if ax or c.k in ('f40','nsx','p993') else FABRIC
            add('Floor',loft(skin,trim,.0 if not j else .12,loop=False,normal=normal),True)
            edge=skin[:,-1]
            centre=[x,edge[0,1],r]
            ring=edge
            i=np.arange(len(ring));f=np.c_[np.full(len(i),len(i)),i,(i+1)%len(i)]
            add('Floor',mesh(np.vstack([ring,centre]),f[:,::-1] if not j else f,trim,.1*j),True)
        add('Floor',loft(np.stack([surface[:,0],inside[:,0]],1),RUBBER,0.,loop=False,normal=[0,1,0]),True)
        # 上控制臂、轮毂座与弹簧支柱简化表示，座圈固定在内轮罩上。
        ty=track(c.k,'f' if ax else 'r',{})
        yi=ty-tyre(c.k,'f' if ax else 'r')*.5
        damper=yi-(.163 if ax else .095)
        arm=max(r-.067,float(level(c,x,inner,False))+.028)
        for sign in (-1,1):
            add('Floor',sweep([(x+sign*.152,inner-.048,arm),(x,yi-.028,arm+.023)],.013,STEEL,.58,n=8),True)
        add('Floor',sweep([(x,yi-.031,r-.044),(x,damper,r+.086),(x,damper-.008,r+.29)],.021,TRIM,.45),True)
        if ax or c.k in ('nsx','f40'):
            ts=np.linspace(0,np.pi*9,63)
            spring=np.c_[x+.048*np.sin(ts),damper+.048*np.cos(ts),np.linspace(r+.085,r+.281,len(ts))]
            add('Floor',sweep(spring,.006,STEEL,.48,n=6),True)
            for z in (r+.084,r+.280):
                add('Floor',can([x,damper,z],[0,0,1],[(-.006,.053),(0,.059),(.005,.058)],TRIM,.42,n=16),True)

def bulkhead(c,add,x,front,cap):
    """隔板按车顶曲线收头，带冲压凹槽和上沿压边。"""
    sign=1 if front else -1
    ax=int(front);w=min(c.W*.5-.135,float(np.min(clearance(c,ax,x+np.linspace(-.045,.045,10))))-.028)
    y=np.linspace(-w,w,37)
    high=np.minimum(level(c,x,y)-.036,cap-.034*(y/w)**4)
    bottom=level(c,x,y,False)+.011
    q=np.array([0,.10,.135,.17,.82,.865,.91,1.])
    shift=np.array([0.,-.004,-.016,-.017,-.017,-.005,-.002,0.])
    z=bottom[:,None]+(high-bottom)[:,None]*q
    xs=x+sign*(shift[None]+(.008*np.cos(25*y[:,None])-.009)*(np.sin(q*np.pi))**2)
    Y=np.broadcast_to(y[:,None],xs.shape)
    faces=np.stack([xs,Y,z],2)
    add('Body',loft(faces,TRIM,.14,loop=False,normal=[sign,0,0]))
    add('Interior',loft(faces-[sign*.009,0,0],FABRIC,0.,loop=False,normal=[-sign,0,0]))
    add('Body',sweep(np.c_[x+0*y,y,high-.009],.013,STEEL,.44,n=9))
    add('Body',sweep(np.c_[x+.007*sign+0*y,y,high],.006,RUBBER,0.,n=8))

def compartment(c,add):
    rear,front=bounds(c)
    is_mid=c.k in ('f40','nsx','p993')
    floor=low(c)
    # 中央地板的左右门槛，外侧向下翻折。中段抬起以容纳传动与排气。
    xr,xf=c.wx
    a,b=xr+c.R[0]+.073,xf-c.R[1]-.070
    x=np.linspace(a,b,23)
    sill=c.design['doors'][0]*.001 if c.k!='v60' else .29
    sidewall=side(c,x,sill+.004)-.035
    base=level(c,x,sidewall,False)+.017
    top=np.maximum(sill-.011,base+.035)
    q=[]
    for xx,h,t,y in zip(x,base,top,sidewall):
        q.append([(xx,y-.11,h),(xx,y-.104,t-.010),(xx,y-.095,t),
                  (xx,y-.022,t),(xx,y,t-.016),(xx,y-.006,h)])
    add('Body',loft(q,TRIM,.21,cap=True),True)
    add('Body',sweep(np.c_[x,sidewall-.071,top+.002],.006,RUBBER,0.,n=8),True)
    y=np.array([-.96,-.85,-.67,-.22,-.15,-.115,-.085,0,.085,.115,.15,.22,.67,.85,.96])*c.W*.5
    y=np.clip(y,-min(sidewall)+.06,min(sidewall)-.06)
    y=np.unique(y)
    x=np.linspace(a-.012,b+.012,13)
    X,Y=np.meshgrid(x,y,indexing='ij')
    Z=level(c,X,Y,False)+.024+.075*(1-sst(.064,.15,abs(Y)))
    add('Interior',loft(np.stack([X,Y,Z],2),FABRIC,0.,loop=False,normal=[0,0,1]))
    bulkhead(c,add,front,True,c.zbelt-.035)
    cab_height=(c.zbelt-.071 if not is_mid else c.zbelt+.015)
    if c.k in ('v60','golf2'):cab_height=c.zbelt-.135
    bulkhead(c,add,rear,False,cab_height)
    # 后舱。普通车铺设行李厢地毯和冲压地板，中后置车保留动力总成舱底与纵梁。
    if not is_mid:
        tray(c,add,.300 if c.k=='v60' else .205,rear+.010,False)
    else:
        cradle(c,add,.240,rear,False)
    if is_mid:
        tray(c,add,front,c.L-.296,True)
    else:
        cradle(c,add,front,c.L-.245,True)

def tray(c,add,start,end,front):
    ax=int(front)
    w,r=c.wx[ax],c.R[ax]
    width=axle_width(c,ax)+.005
    # 车尾护板和侧围跨过后轮罩，在尾门口处形成门槛。前置行李厢同法朝前收口。
    yout=(c.W*.5-.211 if not front else min(c.W*.5-.31,.49))
    if front and c.k in ('nsx','f40'):
        yout=min(yout,.368 if c.k=='nsx' else .488)
    if front and c.k=='p993':
        # 前备厢内衬的外翻边在圆灯后壳内侧收口。
        yout=min(yout,.455)
    floor=(.430 if c.k in ('golf2','v60') else .339) if not front else .297
    x=np.linspace(start,end,27)
    q=np.clip((np.abs(x-w)-.33)/.18,0,1)
    wy=np.minimum(yout,width+(yout-width)*sst(0,1,q))
    wy=np.minimum(wy,side(c,x,np.minimum(c.zbelt-.091,level(c,x,wy)-.083))-.085)
    wy=np.minimum(wy,side(c,x,floor+.02)-.088)
    # 行李厢盆的翻边宽 67 mm，一并收在轮罩内侧。离开轮拱才向两翼扩展。
    wy=np.minimum(wy,axle_width(c,ax)-.077+.26*sst(r+.045,r+.205,abs(x-w)))
    z=np.maximum(floor,level(c,x,wy,False)+.058)
    t=np.linspace(-1,1,13)
    X=np.broadcast_to(x[:,None],(len(x),len(t)))
    Y=wy[:,None]*t
    Z=z[:,None]+.013*t**8+.038*sst(.70,.98,abs(t))
    col=FABRIC if c.k!='f40' else TRIM
    add('Interior',loft(np.stack([X,Y,Z],2),col,.0,loop=False,normal=[0,0,1]))
    # 盆状内衬的左右肩部与轮拱相切。收口高度由尾灯与门槛上沿共同限定。
    high=np.minimum(level(c,x,wy+.081)-.064,c.zbelt-.078)
    high=np.maximum(high,z+.065)
    wall=[]
    for xx,y,b,h in zip(x,wy,z,high):
        wall.append([(xx,y-.025,b-.009),(xx,y+.008,b+.068),(xx,y+.006,h-.072),
                     (xx,y+.012,h-.015),(xx,y+.038,h),(xx,y+.067,h-.008),(xx,y+.065,b-.008)])
    add('Interior',loft(wall,col,.01,cap=True,avg=False),True)
    edge=end if front else start
    lip=wy[-1] if front else wy[0]
    zz=np.linspace(-lip,lip,21)
    h0=(.514 if front else dict(v60=.526,golf2=.565,ae86=.724,supra=.726,
        fd3s=.665,r35=.809,r34=.730,evo9=.634,p406=.564,e46gtr=.575,e30m3=.555,santana=.554).get(c.k,.553))
    h=np.minimum(h0,level(c,edge,zz)-.067)
    ss=1 if front else -1
    rim=[]
    for y,h1 in zip(zz,h):
        rim.append([(edge-ss*.01,y,floor-.012),(edge-ss*.013,y,h1-.018),(edge,y,h1),
                    (edge+ss*.028,y,h1),(edge+ss*.037,y,h1-.019),(edge+ss*.026,y,floor-.015)])
    add('Interior',loft(rim,TRIM,.10,cap=True))
    add('Body',sweep(np.c_[edge+ss*.016+zz*0,zz,h+.001],.007,RUBBER,0.,n=8))
    add('Interior',casting([edge-ss*.006,0,h[len(h)//2]-.009],[.042,.113,.033],.007,STEEL,.62))
    # 底板检修盖与提拉环。后排车型的两个绑带锚点固定于内轮罩侧。
    mid=(start+end)/2
    add('Interior',casting([mid,0,floor+.003],[(end-start)*.73,1.20*width,.013],.033,col,.0))
    anchor_x=edge-ss*(end-start)*.21
    add('Interior',casting([anchor_x,0,floor+.009],[.048,.118,.014],.013,RUBBER,.0))
    add('Interior',sweep([[anchor_x,-.04,floor+.014],[anchor_x,.04,floor+.014]],.006,STEEL,.41,n=8))
    for xp in [start+.12,end-.145]:
        yy=np.interp(xp,x,wy)-.017
        add('Interior',sweep([[xp-.021,yy+.01,floor+.094],[xp-.021,yy-.016,floor+.118],
                              [xp+.021,yy-.016,floor+.118],[xp+.021,yy+.01,floor+.094]],.0035,SILVER,.9,n=7),True)

def cradle(c,add,start,end,front):
    """前后纵梁、发动机托底、上横梁和内侧加强板。"""
    ax=int(front);w,r=c.wx[ax],c.R[ax]
    y=axle_width(c,ax)
    x=np.linspace(start,end,25)
    z=level(c,x,y,False)+.034
    # 托盘只占两纵梁之间，轮罩完全开放。
    plate=[]
    for xx,h in zip(x,z):
        plate.append([(xx,-y,h+.025),(xx,-y+.026,h),(xx,-.23,h),(xx,-.205,h-.010),
                      (xx,.205,h-.010),(xx,.23,h),(xx,y-.026,h),(xx,y,h+.025)])
    add('Floor',loft(plate,STEEL,.21,loop=False,normal=[0,0,1]))
    rail=[]
    for xx,h in zip(x,z):
        rail.append([(xx,y-.091,h-.016),(xx,y-.091,h+.070),(xx,y-.079,h+.086),
                     (xx,y-.018,h+.086),(xx,y-.01,h+.078),(xx,y-.01,h-.016)])
    add('Body',loft(rail,STEEL,.44,cap=True),True)
    endx=end if front else start
    cap=level(c,x,y)
    zh=np.minimum(c.zbelt-.07,cap-.079)
    edge=np.maximum(zh,z+.122)
    t=np.clip((np.abs(x-w)-.285)/.195,0,1)
    yy=y+np.minimum(.09,.11*sst(0,1,t))
    yy=np.minimum(yy,side(c,x,edge)-.11)
    # 外翻边和回折边的最外点须在全舵轮胎的扫掠面以里。
    yy=np.minimum(yy,clearance(c,ax,x)-.104)
    edge=np.minimum(edge,level(c,x,yy+.096)-.060)
    if front and c.k in ('ae86','fd3s'):
        # 跳灯井处纵梁直接转入散热器支架内缘。保留铰轴后的宽肩。
        t=sst(c.L-(.415 if c.k=='ae86' else .620),c.L-(.329 if c.k=='ae86' else .555),x)
        yy=yy+(np.minimum(yy,.253 if c.k=='ae86' else .385)-yy)*t
        edge=edge+(np.minimum(edge,.413)-edge)*t
    # 纵梁前端转入水箱框架，折边须从主灯和后壳下方经过。
    lamp_clearance_mm={'e46gtr':520,'p406':550,'golf2':600,'evo9':570,'supra':510,'r35':600}
    if front and c.k in lamp_clearance_mm:
        edge+=np.minimum(lamp_clearance_mm[c.k]*.001-edge,0.)*sst(c.L-.520,c.L-.392,x)
    if front and c.k=='evo9':
        # 上方避开大灯，最前端同时往车内收，给下方制动风道留出截面。
        yy+=np.minimum(.389-yy,0.)*sst(c.L-.409,c.L-.298,x)
    apron=[]
    for xx,lo,up,lateral in zip(x,z,edge,yy):
        apron.append([(xx,y-.035,lo+.017),(xx,y-.027,up-.159),
                      (xx,lateral-.028,up-.035),(xx,lateral,up-.015),
                      (xx,lateral+.068,up-.018),(xx,lateral+.087,up-.051),
                      (xx,y+.006,lo+.03)])
    add('Body',loft(apron,STEEL,.36,cap=True,avg=False),True)
    # 上水箱横梁留出机盖锁口，前置散热器与中后置动力舱分别处理。
    a=1 if front else -1
    wcap=min(y+.052,{'ae86':.338,'fd3s':.442,'e46gtr':.338,
                       'p406':.390,'evo9':.390,'golf2':.270}.get(c.k,1.))
    y0=np.linspace(-wcap,wcap,25)
    hz=np.minimum(c.zbelt-.132,np.minimum(level(c,endx,y0),level(c,endx+.043*a,y0))-.066)
    path=[]
    bottom=float(z[-1] if front else z[0])
    for yq,zq in zip(y0,hz):
        # Supra 两端的前翻边在灯后壳处收窄，沿原下表面回切，保留散热器安装面和中央锁座。
        # 下表面沿 64 mm 跨距下降 4 mm，回切时下角相应抬升 inset/16。
        inset=.015*sst(.240,.360,abs(yq)) if front and c.k=='supra' else 0.
        path.append([(endx-.036*a,yq,zq-.035),(endx-.038*a,yq,zq-.018),(endx-.027*a,yq,zq),
            (endx+.018*a-inset,yq,zq),(endx+.028*a-inset,yq,zq-.012),
            (endx+.028*a-inset,yq,zq-.039+inset/16)])
    add('Body',loft(path,TRIM,.26,cap=True))
    add('Body',casting([endx,0,hz[len(hz)//2]-.014],[.055,.107,.048],.012,STEEL,.71))
    if not front:
        for s in (-1,1):
            add('Body',sweep([[endx,s*y,bottom+.016],[endx,s*y,hz[0]-.014]],.026,STEEL,.63,n=12))
        add('Body',sweep([[endx,-y,bottom+.016],[endx,y,bottom+.016]],.032,STEEL,.63,n=12))

def fit(c,emit):
    from heat_exchanger import front_pack
    front_pack(c,emit)
    def add(name,piece,both=False):
        emit(name,*piece)
        if both:emit(name,*mirror(piece))
    arch(c,add)
    compartment(c,add)
