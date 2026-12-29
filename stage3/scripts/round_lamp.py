"""嵌入式圆灯。与周围壳件使用同一圆心和净空，按灯座而非翼板表面法线定向。
毫米剖面控制后桶、压圈和光学玻璃，支承胶圈沿车身周界连续回卷。"""
import numpy as np
from coach_shapes import mesh,mirror,TRIM,RUBBER,STEEL,SILVER
from lamps import bowl,lens
from front_intake import closed_ring,depth,unit

def light(c,mm,seat=False):
    y,z,r,rb=np.asarray(mm[:4],float)*.001
    t=np.linspace(0.,2*np.pi,73)[:-1]
    radial=np.c_[np.cos(t),np.sin(t)]
    ring=[y,z]+radial*r
    x=depth(c,*ring.T)
    # 用灯座圆周拟合安装面，配光玻璃另有自身凸度。外部挡圈才贴到翼子板上。
    fit=np.linalg.lstsq(np.c_[np.ones(len(t)),ring-[y,z]],x,rcond=None)[0]
    base=fit[0]+(.006 if seat else .002)
    grad=fit[1:]
    def edge(radius,d,lock=0.):
        yz=radial*radius
        xf=base+yz@grad
        if lock:
            skin=depth(c,*(yz+[y,z]).T)
            xf=xf+(skin-xf)*lock
        return np.c_[xf+d*.001,yz+[y,z]]
    def rim(steps,col,metal=.06):
        v=np.stack([edge(r+s[0]*.001,*s[1:]) for s in steps],axis=1)
        return closed_ring(v,col,metal)
    if seat:
        # 911 圆灯位于高起的翼子板灯座内，带向翼子板渐薄的外胶圈和内亮框。
        yield rim([(-11.,-50.),(-11.,-7.),(-5.,-3.),(3.,1.7,.6),(9.,.9,1.),
                   (11.5,-1.7,1.),(11.,-6.,1.),(-1.,-9.,.7),(-3.,-50.)],RUBBER)
    # 向后收小的罩壳与压接槽。竖直投影截面控制圆度，避免深腔法向挤到邻灯。
    # 993 的翼板内翻边在压接槽后方掠过灯桶。保留槽口，在其后 6 mm 内
    # 将桶肩半径收小 3.8 mm，再以轻微拔模斜度延续到后盖，尾端壁厚 2 mm。
    shell=[(-3.5,-10.),(-4.,-74.)] if seat else [(-.1,-46.),(-2.3,-74.)]
    yield rim([(-6.,-74.),(-6.,-4.),(-4.5,.2),(-.7,.5),(.08,-.6),(.3,-4.),
               *shell],TRIM,.23)
    yield rim([(-6.,-3.),(-6.,.2),(-5.,1.4),(-3.2,1.9),(-1.2,1.2),(-.3,-.4),
               (-.4,-4.5),(-2.5,-5.)],SILVER if seat else STEEL,.78)
    # 单块弧面玻璃和包边，径向导数给出连续外法线。
    radius=r-.0047
    rings=12
    unit_marks=np.arange(1,rings+1)/rings
    g=radial[None]*unit_marks[:,None,None]
    pos=np.vstack([np.zeros((1,2)),g.reshape(-1,2)])
    h=.011 if seat else .007
    glass=np.c_[base+radius*pos@grad+(1.-np.sum(pos**2,axis=1))*h+.0009,[y,z]+pos*radius]
    n=unit(np.c_[np.ones(len(pos)),-grad+pos*(2*h/radius)])
    a=np.arange(len(radial))+1;b=np.roll(a,-1)
    out=[np.c_[0*a,a,b]];step=len(radial)
    for i in range(rings-1):
        l=a+i*step;q=b+i*step
        out.extend([np.c_[l,l+step,q],np.c_[q,l+step,q+step]])
    uv,colour=lens(glass,n,"W",1,np.zeros(len(pos)),True)
    yield "CarLens",glass,n,uv,np.vstack(out),colour
    # 向前照射的碗体和发光芯。只让碗口过渡至斜置的安装面，深部沿车身纵轴对齐。
    for mat,v,n,u,f,col in bowl(np.zeros(3),rb,'h'):
        v=v.copy();n=n.copy()
        v[:,0]+=v[:,1:]@grad+base-.007
        v[:,1:]+=[y,z]
        n[:,1:]-=n[:,0,None]*grad
        yield mat,v,unit(n),u,f,col
    # 封装后壳与检修盖。
    from coach_shapes import can
    q=can([base,y,z],[1.,0.,0.],[(-.096,.45*r),(-.092,.50*r),
              (-.085,.89*r),(-.074,.968*r),(-.071,.958*r)],RUBBER,.08,n=40)
    m,v,n,u,f,col=q
    v[:,0]+=(v[:,1:]-[y,z])@grad
    n[:,1:]-=n[:,0,None]*grad
    yield m,v,unit(n),u,f,col

def install(c,layout,emit):
    lights=[item for mouth in layout.mouths for item in mouth.spec.get('round_lamps',[])]
    if c.k=='p993':lights=[c.design['headlamp_pod'][:4]]
    for mm in lights:
        for part in light(c,mm,c.k=='p993'):
            emit('LampF',*part)
            emit('LampF',*mirror(part))
    return lights
