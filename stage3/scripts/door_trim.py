"""车门、内饰板、内拉手及后视镜。上端与窗洞共边，所有门附件固定在本扇门上。"""
import numpy as np
from panel_mesh import boundary,edgebasis,strip,move_ring,norm
from coach_shapes import (loft,mesh,spline,can,casting,sweep,mirror,
                          RUBBER,TRIM,SILVER,STEEL,PAINT,FABRIC)
from trim_design import side
from lamps import rr
from shell import sst

# 门镜沿车长的中心、壳长、宽、高、圆角、镜面中心离地高度、材质。
# 取自侧/前/俯视共同可见尺寸。外侧需给车门、窗封与折叠支架留空间。
MIRRORS={
 'e46gtr':(2764,156,169,106,48,978,'paint'),
 'r35':(2688,166,186,120,48,1020,'paint'),
 'p406':(2941,173,184,110,45,974,'paint'),
 'r34':(2750,146,180,113,47,1007,'paint'),
 'supra':(2548,148,186,106,48,959,'paint'),
 'ae86':(2582,116,160,106,22,960,'dark'),
 'p993':(2562,174,163,105,51,960,'paint'),
 'f40':(2821,148,161,92,38,822,'paint'),
 'nsx':(2828,152,182,116,49,839,'paint'),
 'fd3s':(2396,187,175,108,50,893,'paint'),
 'evo9':(2905,145,188,103,37,1013,'paint'),
 'e30m3':(2719,127,169,116,31,957,'paint'),
 'golf2':(2541,105,161,108,19,990,'dark'),
 'santana':(3070,117,180,110,20,990,'dark'),
 'v60':(2947,179,194,122,46,1060,'paint')
}
# 俯视外缘站（mm）。参考镜壳与侧窗重叠时，以实际壳体和门窗间距为下限。
MIRROR_REACH=dict(e46gtr=952,r35=1008,p406=990,r34=935,supra=960,ae86=893,p993=904,
                  f40=1028,nsx=974,fd3s=946,evo9=1002,e30m3=915,golf2=912,santana=968,v60=1014)
for _k,_d in MIRROR_REACH.items():
    MIRRORS[_k]=(*MIRRORS[_k],_d)
FRAMED={'p406','e30m3','golf2','santana','ae86','evo9','p993','f40'}

def belt(c,x):
    if c.k=='v60':return c.bz(x)
    a=c.design['doors']
    t=np.clip((x-a[1][-1]*.001)/((a[2][-1]-a[1][-1])*.001),-.55,1.2)
    return (a[3]+(a[4]-a[3])*t)*.001

def window_channel(c,emit,name,V,N,F):
    if c.k not in FRAMED or not name.startswith(('Window','FrontVent','RearVent')):return
    part=('DoorR' if name.startswith(('WindowR','RearVent')) else 'Door')+name[-1]
    # 玻璃本体为独立零件。框架是压在固定柱外侧、随门转动的窗槽与外饰盖。
    e=boundary(F,len(V))
    b,p,n,s=edgebasis(V,N,e)
    w=.013 if c.k in ('e30m3','santana','golf2','p406','evo9') else .008
    # 外盖条从玻璃开口以内起卷。门框不能穿过整根固定 A/B 柱。
    profile=[(.001,-.007),(.0006,-.001),(.001,.0026),(w*.78,.0031),(w,.0016),(w+.0005,-.0041)]
    paths=[move_ring(p,b,x*s+z*n) for x,z in profile]
    for i,((x,z),(u,h)) in enumerate(zip(profile,profile[1:])):
        nor=norm(s*(z-h)+n*(u-x))
        color=TRIM if i<3 else RUBBER
        strip(emit,part,'CarPart',b,paths[i],paths[i+1],nor,nor,color,rev=True)

def mirror_pair(c,emit,spec):
    xc,long,wide,high,rf,zc=np.asarray(spec[:6],float)*.001
    painted=spec[6]=='paint'
    x=xc+.032
    # 第 9 个量是安装座中心低于窗台的距离。座越高越贴近座舱，镜壳可以收得更近。
    z=float(belt(c,x))-(spec[8]*.001 if len(spec)>8 else .036)
    y=float(side(c,np.array([x]),np.array([z]))[0])
    # 门外板和玻璃之间的三角安装座。压向外板，避免透过侧窗看见悬空底座。
    def pair(piece):
        emit('MirrorL',*piece);emit('MirrorR',*mirror(piece))
    zc=max(z+.086,zc)
    edge=(spec[7] if len(spec)>7 else MIRROR_REACH[c.k])*.001
    xs=xc+np.linspace(-.42,.56,5)*long
    zs=zc+np.array([-.54,-.38,-.15,.05,.26,.45])*high
    width=side(c,xs[None,:],zs[:,None])
    # 镜片与壳体沿 Y 的截面向下角收窄，支架外端要进入转轴。
    band=wide*np.array([.32,.44,.48,.505,.49,.36])
    ys=max(edge-wide*.503,(width+band[:,None]).max()+.009,y+.037)
    poly=rr(.107,.046,.017,5)
    px=x+poly[:,0]; pz=z+poly[:,1]
    py=side(c,px,pz)
    base=np.c_[px,py,pz]
    rings=[base+[0,-.004,0],base+[0,.009,0],
           np.c_[x+poly[:,0]*.80,py+.018,z+.005+poly[:,1]*.79]]
    pair(loft(rings,TRIM,.07,cap=True))
    # 下支臂截面从底座过渡到转轴，无悬浮镜壳。E46 采用双支臂。
    arms=[-.026,.026] if c.k=='e46gtr' else [0.]
    for dx in arms:
        path=spline([[x+dx,y+.005,z],[x+dx-.006,y+.037,z+.021],
                     [xc+dx,max(y+.028,ys-.059),zc-high*.46],[xc+dx,ys-.032,zc-high*.26]],7)
        aa=rr(.025 if len(arms)>1 else .057,.021 if len(arms)>1 else .029,.009,4)
        section=np.c_[aa[:,0],-.33*aa[:,1],aa[:,1]]
        rings=[q+section*(.91+.20*np.cos(2*np.pi*t)) for t,q in zip(np.linspace(0,1,7),path)]
        pair(loft(rings,PAINT if c.k in ('f40','nsx','e46gtr','fd3s') else TRIM,
                  0.,'CarBody' if c.k in ('f40','nsx','e46gtr','fd3s') else 'CarPart',cap=True))
    pair(can([xc,ys-.031,zc-high*.43],[0.,0.,1.],[(-.012,.032),(-.004,.040),(.006,.038)],RUBBER,0.,16))
    # 镜壳、唇口与内凹曲面镜片共用一圈轮廓。镜片独立金属参数，外罩朝前收尖。
    outline=rr(wide,high,rf,8)
    q=outline[:,0]/wide
    def ring(fx,scale,move=0.):
        yy=outline[:,0]*scale
        zz=outline[:,1]*(1.-.12*q)*scale+move*high+.015*q*scale
        xx=xc+long*fx-.21*yy+.05*zz
        return np.c_[xx,ys+yy,zc+zz]
    prof=[(-.36,1.,0),(-.24,1.006,.01),(.00,.968,.026),(.244,.824,.063),(.442,.503,.088),(.49,.185,.096),(.502,.036,.098)]
    if c.k in ('santana','golf2','ae86','e30m3'):
        prof=[(-.36,1.,0),(.12,.992,0),(.36,.931,.02),(.421,.815,.03),(.46,.405,.034),(.472,.068,.035)]
    skin=[ring(*q) for q in prof]
    pair(loft(skin,PAINT if painted else TRIM,0.,'CarBody' if painted else 'CarPart',cap=True))
    # 内外唇边分出一圈橡胶。
    lips=[ring(*q) for q in [(-.359,1.),(-.429,1.001),(-.451,.981),(-.454,.928),(-.449,.897),(-.392,.886)]]
    pair(loft(lips,RUBBER,.10))
    glass=[ring(*q) for q in [(-.402,.894),(-.412,.68),(-.422,.32),(-.423,.06)]]
    pair(loft(glass,(.46,.53,.59,.072),1.,cap=False,normal=[-1,0,0]))
    a=glass[-1];i=np.arange(len(a))
    pair(mesh(np.vstack([a,a.mean(0)]),np.c_[np.full(len(a),len(a)),(i+1)%len(a),i],(.46,.53,.59,.072),1.))
    if c.k in ('r35','v60'):
        xx=np.linspace(ys-.045,ys+wide*.41,12)
        pts=np.c_[xc+long*.335-.20*(xx-ys)-.027*((xx-ys)/wide)**2,xx,zc-.019+.079*(xx-ys)]
        pair(sweep(pts,.0046,(.62,.64,.69,.22),.36,n=8))

def door_cards(c,emit,V,F,owners):
    """沿车门实际前/后边裁切内板，后门靠轮眉一侧也随真实曲线内收。"""
    for n in ('DoorL','DoorRL'):
        f=F[owners==n]
        if not len(f):continue
        edge=boundary(f,len(V))
        a,b=V[edge].transpose(1,0,2)
        zbase=float(min(a[:,2]))+(.055 if c.k=="fd3s" else .031)
        centre=(a[:,0].min()+a[:,0].max())*.5
        zhigh=float(belt(c,centre))-.062
        def ends(z):
            take=(a[:,2]>z)!=(b[:,2]>z)
            s,t=a[take],b[take]
            if not len(s):raise ValueError((c.k,n,z))
            x=s[:,0]+(t[:,0]-s[:,0])*(z-s[:,2])/(t[:,2]-s[:,2])
            return x.min(),x.max()
        def pair(piece):
            emit(n,*piece);emit(n[:-1]+'R',*mirror(piece))
        # 压制门板，窗台与底部都收回到与门内板相接的深度。
        plain=c.k in ('e46gtr','f40')
        skin=TRIM if plain else FABRIC
        levels=[(0,.016,.052),(.025,.049,.038),(.078,.062,.031),
                (.25,.065,.031),(.45,.058,.031),(.68,.055,.031),
                (.76,.063,.031),(.87,.074,.031),(.97,.069,.033),(1.,.019,.038)]
        rows=[];dep=[]
        for t,d,margin in levels:
            z=zbase+t*(zhigh-zbase)
            x0,x1=ends(z)
            l,r=x0+margin,x1-margin
            x=np.r_[l,l+.015,np.linspace(l+.052,r-.052,10),r-.015,r]
            z=z+sst(.67,1.,t)*(belt(c,x)-belt(c,centre))
            rows.append(np.c_[x,np.zeros(len(x)),z])
            dep.append(.016+(d-.016)*np.r_[0.,.87,np.ones(10),.87,0.])
        Q=np.array(rows)
        Q[:,:,1]=side(c,Q[:,:,0],Q[:,:,2])-np.asarray(dep)
        pair(loft(Q,skin,.02,loop=False,normal=[0,-1,0]))
        def cut(q,t):
            z=zbase+(zhigh-zbase)*t
            aa,bb=ends(z)
            return aa+q*(bb-aa),z
        def on(q,t,d):
            x,z=cut(q,t)
            return np.array([x,float(side(c,np.array([x]),np.array([z]))[0])-d,z])
        # 上饰条与软垫扶手沿车门曲率放样。
        x0,x1=ends(zhigh)
        x=np.linspace(x0+.048,x1-.049,24)
        z=belt(c,x)-.095
        y=side(c,x,z)
        path=np.c_[x,y-.071,z]
        pair(sweep(path,.009,TRIM if plain else STEEL,.16 if plain else .49,n=8,cap=True))
        x0,z=cut(.20,.475)
        x1,_=cut(.758,.475)
        x=np.linspace(x0,x1,17)
        z=z+.026*sst(x0+.63*(x1-x0),x1,x)
        y=side(c,x,z)
        aa=rr(.094,.050,.019,4)
        arm=[]
        for j,pt in enumerate(np.c_[x,y-.080,z]):
            scale=.56+.44*np.sin(np.pi*j/16)**.48
            sec=pt+np.c_[0*aa[:,0],aa*scale]
            arm.append(sec)
        pair(loft(arm,TRIM,.08,cap=True))
        # 拉手两端埋入扶手及卡座。内开锁扣、窗控台、扬声器网与下储物袋。
        p0=on(.53,.47,.092);p1=on(.697,.718,.065)
        pair(sweep(spline([p0,p0+[.037,-.027,.026],p1-[.034,.042,.023],p1+[0,.022,0]],14),.017,TRIM,.12,n=10,cap=True))
        p=on(.755,.75,.058)
        pair(casting(p,[.145,.040,.058],.017,RUBBER,.04,n=3))
        pair(casting(p-[.006,.023,-.001],[.094,.014,.017],.006,SILVER,.84,n=3))
        if not plain:
            p=on(.452,.525,.103)
            for j in (-1,1):pair(casting(p+[.023*j,0,.001],[.031,.021,.013],.006,BLACK,.11,n=3))
            a0,z=cut(.15,.22); a1,_=cut(.63,.22)
            x=np.linspace(a0,a1,13);y=side(c,x,0*x+z)
            pocket=[]
            for i,(xx,yy) in enumerate(zip(x,y)):
                d=.046*np.sin(np.pi*i/(len(x)-1))**.65+.013
                pocket.append([(xx,yy-.052,z-.063),(xx,yy-.060-d*.76,z-.049),
                    (xx,yy-.068-d,z+.039),(xx,yy-.059-d,z+.051),(xx,yy-.044-d,z-.042)])
            pair(loft(pocket,TRIM,.05,cap=True,avg=False))
        p=on(.824,.234,.045)
        r=.064 if n=='DoorL' else .052
        pair(can(p,[0,-1,0],[(0,r),(.018,r),(.026,.94*r),(.027,.83*r)],RUBBER,.04,n=22))
        for k in range(-4,5):
            dz=k*r*.148
            dx=(r*r*.72-dz*dz)**.5
            pair(sweep([p+[-dx,-.028,dz],p+[dx,-.028,dz]],.0018,STEEL,.29,n=5))

BLACK=(.014,.016,.022,.39)
