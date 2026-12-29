"""尾翼按侧视弦长和后视截面放样。下脚直接求交后盖，翼梁不从像素蒙版求交。
截面站位从左安装脚沿立柱、上转角、翼梁到中心，再镜像延续到右脚。
"""
import numpy as np
from scipy.interpolate import PchipInterpolator
from coach_shapes import loft,can,sweep,casting,mirror,mesh,STEEL,TRIM,PAINT,RUBBER,SILVER
from structure import level
from lamps import rr, lens

# x 后缘、x 前缘、y、z、外法线仰角、厚度，mm/度。
# z=None 的基脚沿外板下沉 3.5 mm。中间截面的断面形状在翼尖内侧转为机翼。
BRIDGE={
 'f40':[
  (144,522,795,None,0,92),(143,512,801,850,0,72),(113,437,798,920,7,63),
  (69,329,773,1040,14,58),(52,290,758,1083,27,52),(44,279,739,1105,59,48),
  (42,275,702,1114,86,43),(38,271,650,1115,90,41),(34,263,363,1119,90,41),(34,262,0,1121,90,41)],
 'supra':[
  (247,487,564,None,0,86),(231,482,575,938,0,87),(200,431,602,981,-8,85),
  (139,340,630,1085,0,78),(96,281,617,1160,26,77),(79,273,582,1192,60,69),
  (69,271,520,1206,87,57),(68,270,393,1208,90,54),(69,272,0,1212,90,53)],
 'fd3s':[
  (233,444,541,None,0,99),(209,426,543,817,7,103),(181,378,533,851,16,100),
  (144,340,513,891,40,81),(119,319,472,907,69,68),(106,313,422,913,88,57),
  (93,296,298,921,90,54),(85,283,0,933,90,52)],
 'nsx':[
  (245,399,532,None,0,65),(203,394,548,824,1,62),(148,377,561,842,17,54),
  (129,361,559,863,49,49),(123,352,533,871,78,36),(119,344,491,873,89,33),
  (109,332,242,877,90,33),(106,327,0,878,90,33)],
 'r35':[
  (254,530,447,None,0,100),(228,511,463,1024,-2,97),(203,468,542,1044,-43,72),
  (179,432,599,1058,-18,66),(153,406,610,1076,17,70),(133,390,592,1101,51,66),
  (120,376,555,1113,76,58),(113,360,495,1117,89,51),(104,336,264,1121,90,48),(103,334,0,1122,90,47)],
 'e30m3':[
  (164,445,584,None,0,53),(160,438,585,937,0,53),(123,359,576,1007,11,49),
  (96,306,568,1037,30,52),(79,285,546,1054,68,52),(73,278,516,1057,88,47),
  (62,267,406,1058,90,44),(56,260,0,1062,90,44)],
 'evo9':[
  (187,446,594,None,0,74),(175,451,596,1069,0,78),(120,430,597,1120,5,74),
  (65,335,591,1250,5,55),(29,291,584,1313,18,51),(23,268,563,1334,57,47),
  (26,252,538,1339,89,39),(31,243,411,1340,90,37),(34,243,0,1341,90,36)]}

def foil_outline(n=32,exponent=2.45):
    t=2*np.pi*np.arange(n)/n
    u,v=np.cos(t),np.sin(t)
    s=(np.abs(u)**exponent+np.abs(v)**exponent)**(-1/exponent)
    return np.c_[u*s,v*s]

def bridge(c,table):
    rings=[]
    wing=foil_outline(36,2.6)
    root=foil_outline(36,4.6 if c.k in ('evo9','f40','e30m3') else 3.1)
    for a,b,y,z,deg,th in table:
        t=np.radians(deg)
        mix=max(np.sin(t),0.)
        u,v=(root+(wing-root)*mix).T
        # 弦长中部拱度随翼梢收束，下表面与上表面通过两个圆鼻连为一体。
        h=(v*.5*th*(1.+.16*u*mix)+(.085*u*u-.13*u-.036)*mix*th)*.001
        X=(a+(b-a)*(.5+.5*u))*.001
        Y=y*.001+h*np.cos(t)
        if z is None:
            Z=level(c,X,Y)
            rings.append(np.c_[X,Y,Z-.0035])
            rings.append(np.c_[X,Y,Z+.0055])
        else:
            rings.append(np.c_[X,Y,z*.001+h*np.sin(t)])
    # 防止底板曲线在前缘高于下一截面，端部沿真实落脚位置上弯。
    for i in range(2,min(4,len(rings))):
        rings[i][:,2]=np.maximum(rings[i][:,2],rings[i-1][:,2]+.005)
    q=np.array(rings)
    q=np.concatenate([q,q[-2::-1]*[1.,-1.,1.]])
    length=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=2).mean(1))]
    samples=np.r_[np.concatenate([np.linspace(a,b,3,endpoint=False) for a,b in zip(length,length[1:])]),length[-1]]
    spline=PchipInterpolator(length,q,axis=0)
    color=(.077,.082,.090,.24) if c.k=='r35' else PAINT
    yield loft(spline(samples),color,.41 if c.k=='r35' else 0.,'CarPart' if c.k=='r35' else 'CarBody',cap=True)

def stop_strip(x,y,z,w,h,rise=0.,bracket=False):
    """条状高位刹车灯。外框、发光片和带棱镜法线的透镜分别生成。"""
    centre=np.array([x,y,z])
    if bracket:yield casting(centre+[.019,0.,0.],[.043,w+.024,h+.016],.009,TRIM,.06)
    a=rr(w,h,h*.45,6)
    b=np.c_[np.zeros(len(a)),a]+centre
    b[:,0]+=rise*(a[:,0]/(w*.5))**2
    yield loft([b+[.006,0,0],b+[.0003,0,0]],(.36,.009,.006,.48),0.,'CarLampT',cap=True)
    m,V,N,U,F,C=loft([b+[.001,0,0],b+[-.002,0.,0.]],TRIM,0.,'CarLens',cap=True)
    U,C=lens(V,N,'R',2,np.full(len(V),.88),False)
    yield m,V,N,U,F,C

def shoe(c,start,end,y,hw,t=.012,paint=False):
    """随落脚处纵向、横向双曲率变化的基座。平底支架在坡尾上会悬空。"""
    pos=np.linspace(start,end,13)
    r=rr(2*hw,t,min(hw*.62,t*.4),4)
    x=pos[:,None]+np.zeros_like(r[:,0])
    width=.74+.26*np.sin(np.linspace(0,np.pi,len(pos)))**.65
    yy=y+r[:,0]*width[:,None]
    z=level(c,x,yy)+r[:,1]+t*.5-.0035
    return loft(np.stack([x,yy,z],axis=2),PAINT if paint else STEEL,.0 if paint else .53,'CarBody' if paint else 'CarPart',cap=True)

def gt_brackets(c,x,z,post,start,end,sport=False):
    """赛用翼立柱和外露螺钉。开两条槽的细板用两条承力肋及首尾横向连接表示。"""
    for side in [1,-1]:
        y=side*post
        yield shoe(c,start,end,y,.033)
        lower=level(c,np.array([start+.026,end-.026]),y)+.005
        for j,x0 in enumerate([start+.026,end-.026]):
            xf=x+(-.047 if j==0 else .052);zz=lower[j]
            top=z-(.020 if not j else .034)
            q=rr(.039 if sport else .036,.012,.004,3)
            panel=[]
            for v,wt in [(0,1.19),(.034,1.19),(.19,.83),(.81,.70),(.96,1.07),(1.,1.07)]:
                panel.append(np.c_[x0+(xf-x0)*v+q[:,0]*wt,y+q[:,1]*wt,zz+(top-zz)*v+q[:,0]*.17])
            yield loft(panel,STEEL,.85,cap=True)
            yield can([x0,y+side*.017,zz+.006],[0,0,1],[(-.005,.008),(.002,.008),(.004,.007)],SILVER,.9,6)
            yield can([xf,y,top-.012],[0,side,0],[(-.009,.008),(.008,.008),(.011,.006)],SILVER,.92,8)
        yield casting([x,y,z-.032],[.148,.025,.022],.009,TRIM,.42,bevel=.003)

def r34(c):
    # R34 中翼、可调黑色襟翼、底脚和左右端板。
    y=np.linspace(-.728,.728,25)
    u,v=foil_outline().T
    for nose,w,h,z,col,m in [(.351,.245,.055,1.147,PAINT,'CarBody'),(.157,.073,.019,1.181,TRIM,'CarPart')]:
        ring=[np.c_[nose+.5*w*(u-1)+.006*(a/.728)**2,a+u*0,z+.5*h*v-.010*u-.005*(a/.728)**2] for a in y]
        yield loft(ring,col,.0,m,cap=True)
    for side in [1,-1]:
        q=foil_outline(32,3.2)
        x=.207+.155*q[:,0];z=1.151+.052*q[:,1]-.014*q[:,0]
        yield loft([np.c_[x+(.207-x)*f,np.full(len(x),a*side),z+(1.15-z)*f] for a,f in [(.717,.055),(.722,0.),(.752,0),(.759,.16),(.762,.61)]],PAINT,0.,'CarBody',cap=True)
        y=.459*side
        yield shoe(c,.231,.451,y,.052,.015,True)
        t=rr(.215,.044,.016,5)
        base=level(c,.344,y)+.006
        yield loft([np.c_[xc+t[:,0]*sy,y+t[:,1]*sw,np.full(len(t),z0)] for xc,z0,sy,sw in [(.338,base-.017,.96,1.63),(.338,base+.012,.95,1.22),(.304,1.056,.82,.86),(.279,1.128,.75,.89),(.276,1.14,.80,1.)]],PAINT,0.,'CarBody',cap=True)
        for s in [-1,1]:
            yy=y+s*.031
            yield can([.263,yy,level(c,.263,yy)+.013],[0,0,1],[(-.006,.008),(.002,.008),(.006,.007)],SILVER,.86,8)

def lip(c):
    """AE86 的橡胶小鸭尾在玻璃下方。后唇与下脚沿实际掀背盖弧度变化。"""
    y=np.linspace(-.628,.628,39)
    dx=.036*(y/.628)**4
    rear=.179+dx
    front=.304+dx
    knots=np.array([[0,.0],[.10,-.003],[1.,-.003],[1.,.007],[.34,.032],[-.46,.050],[-.61,.047],[-.67,.033],[-.54,.022]])
    x=rear[:,None]+(front-rear)[:,None]*knots[:,0]
    yy=y[:,None]+0*x
    z0=level(c,np.maximum(x,rear[:,None]),yy)
    ztop=level(c,rear,y)+.080
    z=z0+knots[:,1]
    z[:,4:]=ztop[:,None]+(knots[4:,1]-.042)[None]
    z[:,3]=np.minimum(z[:,3],z[:,4]-.002)
    yield loft(np.stack([x,yy,z],axis=2),TRIM,.02,cap=True)

def gtr(c):
    """E46 赛用双翼。侧视图决定端板、弦长和角度，后视图确定翼展与两支脚的间距。"""
    from partlib import foil
    spec=c.design.setdefault('gtr_aero',dict(span=1692,center_x=199,height=1215,
            chord=319,feet_y=390,base=[184,390],incidence_deg=7.))
    half=spec['span']*.0005
    x,z,chord,post=np.array([spec[t] for t in ('center_x','height','chord','feet_y')])*.001
    deck_a,deck_b=np.asarray(spec['base'])*.001
    graphite=(.074,.082,.092,.29)
    for secondary in (False,True):
        ch=chord*(.30 if secondary else 1.)
        a=np.radians(spec['incidence_deg']+(14. if secondary else 0.))
        u,v=foil(ch,th=.124 if not secondary else .11,camber=.058,n=25).T
        dx=ch*.5-u
        xx=x+dx*np.cos(a)+v*np.sin(a)-(.527*chord if secondary else 0.)
        zz=z-dx*np.sin(a)+v*np.cos(a)+(.040 if secondary else 0.)
        rings=[]
        for y in np.linspace(-half+.002,half-.002,29):
            bow=.006*(1.-(y/half)**2)
            rings.append(np.c_[xx,np.full_like(xx,y),zz+bow])
        yield loft(rings,graphite,.30)
    # 端板带平顶、下缘收圆、厚度与内外缘小倒角。紧固件与两片翼型的弦线同时调整。
    u,v=rr(chord*1.267,.149,.016,6).T
    s=(u/(chord*.6335))**2
    zz=z+.008+v+.031*s*np.clip(.49-v/.149,0.,1.)
    for side in (1,-1):
        rings=[]
        for h,shrink in [(-.005,.966),(-.004,.996),(-.003,1.),(.003,1.),(.004,.996),(.005,.966)]:
            rings.append(np.c_[x+u*shrink,np.full_like(u,side*(half+h)),z+(zz-z)*shrink])
        yield loft(rings,(.19,.205,.22,.32),.53,cap=True)
        for dx,dz in [(-.516,.040),(-.39,.029),(-.277,-.011),(.237,-.025),(.329,-.025)]:
            yield can([x+dx*chord,side*(half+.004),z+dz],[0,side,0],
                      [(-.002,.009),(.002,.009),(.003,.006),(.005,.006)],STEEL,.82,8)
        y=side*post
        yield shoe(c,deck_a,deck_b,y,.035,.015)
        # 立板下脚与后盖不是平行面，从实际后盖逐站求高。上夹板穿入翼下表面约 3 mm。
        section=rr(.130,.013,.004,4)
        centre=.5*(deck_a+deck_b)
        base=level(c,centre+section[:,0],y+section[:,1])+.007
        rings=[]
        for t,w in [(0.,1.10),(.043,1.10),(.091,.97),(.65,.94),(.92,1.),(1.,1.)]:
            rings.append(np.c_[centre+(x-centre)*t+section[:,0]*w,y+section[:,1],
                base*(1-t)+(z-.030-section[:,0]*.115)*t])
        yield loft(rings,STEEL,.79,cap=True)
        yield casting([x,y,z-.035],[.161,.029,.025],.008,TRIM,.32,bevel=.0025)
        for anchor in (deck_a+.026,deck_b-.026):
            yield can([anchor,y+side*.019,level(c,anchor,y)+.011],[0,0,1],
                [(-.006,.009),(.002,.009),(.005,.0075)],SILVER,.87,6)
        for u0 in (-.048,.048):
            yield can([x+u0,y,z-.039],[0,side,0],
                [(-.017,.007),(.015,.007),(.019,.006)],SILVER,.94,8)

def stock(c):
    k=c.k
    if k in BRIDGE:
        shape=c.design.setdefault('wing_sections',BRIDGE[k])
        yield from bridge(c,shape)
        if k=='r35':
            q=rr(.083,.043,.014,4)
            z=level(c,.315,0.)
            yield shoe(c,.261,.369,0.,.039)
            yield loft([np.c_[x+q[:,0]*scale,q[:,1]*scale,z+0*q[:,1]+h] for x,h,scale in [(.315,.004,1.12),(.313,.026,.75),(.265,1.106-z,.91)]],TRIM,.18,cap=True)
            yield from stop_strip(.097,0.,1.117,.352,.019,.012,True)
        elif k=='nsx':yield from stop_strip(.102,0.,.872,.995,.012,.011,False)
    elif k=='ae86':yield from lip(c)
    elif k=='r34':yield from r34(c)
    elif k=='e46gtr':yield from gtr(c)

def racing(c,x,z,post,span,deck_start,deck_end):
    from partlib import gtwing
    return list(gtwing(span=span,chord=.27,z=z,x=x,deck=None,post=post))+list(gt_brackets(c,x,z,post,deck_start,deck_end))

def duck(c,rear,fore,post):
    """低尾唇前后接触线与后盖同曲率。"""
    half=.432 if c.k=='nsx' else post+(.062 if c.k=='p993' else .074)
    y=np.linspace(-half,half,39)
    p=(y/half)**4
    a=rear+.016*p
    b=fore-.008*p
    w=b-a
    xa=np.array([.00,.035,.31,.73,.968,1.,.74,.30,-.04,-.16,-.17,-.05])
    dh=np.array([-.003,-.003,-.003,-.003,-.003,.001,.009,.026,.061,.064,.058,.012])
    x=a[:,None]+w[:,None]*xa[None]
    yy=y[:,None]+np.zeros_like(x)
    z=level(c,np.maximum(a[:,None],x),yy)+dh*(1.-.78*p[:,None])
    yield loft(np.stack([x,yy,z],2),PAINT,0.,'CarBody',cap=True)
