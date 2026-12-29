"""进气口成型。支架、网栅、导流片与包边沿同一孔口和车身母面放样。单位 m。"""
import numpy as np
import shapely
from scipy.interpolate import RectBivariateSpline
from coach_shapes import loft, mesh, RUBBER, TRIM, PAINT, STEEL, SILVER
from lamps import rr

DARK=(.015,.017,.020,.48)
FIN=(.031,.034,.037,.32)
BLACK=(.009,.010,.012,.51)
WIRE=(.039,.043,.047,.38)

def outline(spec):
    """把压制模口定义为带指定半径的圆角多边形，保留原设计直段和斜度。"""
    from front_intake import unit
    poly=shapely.Polygon(np.asarray(spec['poly'])*.001)
    r=spec['round']*.001
    shape=poly.buffer(-r,quad_segs=9).buffer(r,quad_segs=9)
    if not shape.is_valid or shape.is_empty or shape.geom_type!='Polygon':
        raise ValueError('开口周界不闭合 '+str(spec))
    # 直边分段以随前脸俯视外凸，倒圆处保持每 10° 一个断面。
    p=np.asarray(shape.exterior.coords)[:-1]
    p=p[np.linalg.norm(np.roll(p,1,axis=0)-p,axis=1)>.00039]
    if not shapely.LinearRing(p).is_ccw:p=p[::-1]
    out=[]
    for a,b in zip(p,np.roll(p,-1,axis=0)):
        n=max(1,int(np.ceil(np.linalg.norm(a-b)/.017)))
        out.append(np.linspace(a,b,n,endpoint=False))
    q=np.vstack(out)
    tangent=unit(q-np.roll(q,1,axis=0))
    inward=unit(tangent+np.roll(tangent,-1,axis=0))[:,::-1]*[-1.,1.]
    inner=q+inward*spec['width']*.001
    return q,inner

class Face:
    """只在该入口包围盒内缓存由车身求得的 X(y,z)。栅条长段也按车头弧度采样。"""
    def __init__(self,c,p):
        from front_intake import depth
        self.low=p.outline.min(0)
        self.high=p.outline.max(0)
        self.size=self.high-self.low
        self.cy,self.cz=(self.low+self.high)/2.
        self.shift=p.spec.get('shift',0)*.001
        margin=.012
        y,z=[np.linspace(a-margin,b+margin,max(17,int(np.ceil((b-a)/.006))+5)) for a,b in zip(self.low,self.high)]
        a,b=np.meshgrid(y,z,indexing='ij')
        grid=depth(c,a,b)
        self.field=RectBivariateSpline(y,z,grid,kx=3,ky=3)
        self.c=c
    def x(self,q):
        y,z=np.moveaxis(q,-1,0)
        return self.field.ev(y,z)
    def place(self,q,off=0.,recess=False):
        x=self.x(q)+off
        if recess:x-=self.shift*(.5-(q[...,0]-self.cy)/self.size[0])
        return np.concatenate([x[...,None],q],axis=-1)

def rim(f,p,profile,rgb,metal=.16,material='CarPart',recess=False):
    from front_intake import closed_ring
    pieces=[]
    for pair in profile:
        r,d=pair[:2]
        q=p.section(r)
        # 导风口内侧的折角在后部逐渐伸出，形成斜风道。
        if recess:
            factor=np.clip(-d*.001/max(.001,p.spec['seat']*.001),0,1)
            d-=f.shift*1000*factor*(.5-(q[:,0]-f.cy)/f.size[0])
        pieces.append(f.place(q,np.asarray(d)*.001))
    return closed_ring(np.stack(pieces,axis=1),rgb,metal,material)

def roll(f,p):
    """与前杠同色的唇边或独立嵌件。成形面从外板切线过渡到倾斜的入风壁。"""
    s=p.spec
    trim=s['trim']
    d=s['seat']
    if trim=='bright':
        # 格栅亮条是外包边，内侧消光的安装桶单独折回。
        yield rim(f,p,[(-.095,-2.7),(-.105,.1),(-.045,1.3),(.13,1.4),
                       (.20,-1.6),(.83,-2.5),(1.01,-1.8),(1.12,-5.7),
                       (1.18,-d-4.),(.68,-d-5.),(.64,-5.8),(-.02,-5.5)],BLACK,.065)
        shape=[(.04,-2.1),(0.,1.9),(.065,4.5),(.19,6.4),(.52,7.2),(.8,6.2),
               (.93,4.7),(1.,1.4),(.99,-4.9),(.78,-6.1),(.68,-.3),(.18,-.8)]
        rgb=(.67,.698,.74,.18);metal=.94;mat='CarPart'
    elif trim=='paint':
        rgb=PAINT;metal=0.;mat='CarBody'
        if f.c.k in ('ae86','santana','golf2'):mat='CarPart';rgb=(.022,.024,.026,.45)
        shape=[(-.23,-1.4),(-.135,.018),(.01,.225),(.168,.13),(.353,-.86),
               (.555,-2.56),(.74,-5.9),(.89,-10.),(.995,-d*.66),
               (1.025,-d-3.),(.755,-d-4.),(.62,-10.),(.30,-3.5)]
    else:
        rgb=FIN if trim=='satin' else RUBBER
        metal=.32 if trim=='satin' else 0.
        mat='CarPart'
        shape=[(-.20,-2.8),(-.158,.8),(-.016,2.0),(.15,2.67),(.40,2.72),
               (.72,2.22),(.91,.62),(.995,-3.8),(1.,-d-2.),(.60,-d-2.),(.46,-5.),(.20,-2.8)]
    yield rim(f,p,shape,rgb,metal,mat,True)
    # 后座的可见内壁与压边。截面向后扩张，留给叶片一段有效安装面。
    seat=[(.79,-d+4.),(.96,-d+5.),(1.08,-d+5.),(1.11,-d+3.),
          (1.1,-d-12.),(.84,-d-20.),(.59,-d-20.),(.62,-d+1.)]
    yield rim(f,p,seat,BLACK,.08,'CarPart',True)

def rod(face,path,zoff,width,depth,rgb=FIN,metal=.16,mat='CarPart',recess=False,fan=0.):
    """沿曲面导轨挤出扁圆叶片。加厚前缘，背面闭合。"""
    from front_intake import unit
    t=unit(np.gradient(path,axis=0))
    norm=t[:,::-1]*np.array([-1.,1.])
    sec=np.array([[.0,-.19],[-.055,-.39],[-.16,-.49],[-.75,-.5],
                  [-1.,-.38],[-1.,.38],[-.75,.50],[-.16,.49],[-.055,.39],[0.,.19]])
    v=face.place(path,zoff,recess)
    ribs=np.repeat(v[:,None,:],len(sec),axis=1)
    ribs[:,:,0]+=sec[:,0]*depth
    ribs[:,:,1:]+=norm[:,None,:]*(sec[:,1]*width+fan*sec[:,0])[None,:,None]
    return loft(ribs,rgb,metal,mat,cap=True)

def span(p,normal,value,width=.001):
    from front_intake import ends,unit
    ab=ends(p.section(1.065),normal,value)
    if ab is None:return None
    a,b=ab
    n=unit(b-a)
    return np.linspace(a-n*width,b+n*width,max(4,int(np.ceil(np.linalg.norm(a-b)/.032))+1))

def net(f,p,gate=None):
    """两层有截面、厚度和弧度的菱形金属网。各网条按自己的孔口截断，再连到内壁。"""
    pitch=p.spec.get('pitch',23)*.001
    w=.0022 if pitch<.022 else .00295
    thick=.0043
    inset=p.spec['seat']*.001
    hull=p.section(1.07)
    # 非凸 RX-7 下唇中心有一个收口，截线允许分成两段。
    if gate is not None:
        hull=shapely.Polygon(hull).intersection(shapely.Polygon(gate))
    else:hull=shapely.Polygon(hull)
    if not hull.is_valid or hull.is_empty:raise ValueError('格网上下边越过压边内侧')
    vs=[];ns=[];fs=[];base=0
    for i,sg in enumerate((1.,-1.)):
        direction=np.array([1.,sg*.635]);direction/=np.linalg.norm(direction)
        across=direction[::-1]*[1.,-1.]
        # pitch 指同一行的节距，两个方向以同一纵向中心排布。
        step=pitch*.635/np.sqrt(1+.635**2)
        count=int(np.ceil(np.max(np.abs((p.inner-[f.cy,f.cz])*across).sum(1))/step))+1
        origins=np.array([f.cy,f.cz])+np.arange(-count,count+1)[:,None]*step*across
        lines=shapely.linestrings(np.stack([origins-2.*direction,origins+2.*direction],axis=1))
        segs=shapely.get_parts(shapely.intersection(lines,hull))
        for line in segs:
            if line.geom_type!='LineString' or line.length<.006:continue
            a,b=np.array(line.coords)[[0,-1]]
            ss=max(2,int(np.ceil(np.linalg.norm(b-a)/.055))+1)
            path=np.linspace(a-direction*.00155,b+direction*.00155,ss)
            v=f.place(path,-inset-i*.00335,True)
            q=np.c_[np.ones(ss),np.zeros((ss,2))]
            normal=np.cross(np.gradient(v,axis=0),np.r_[0.,across])
            normal/=np.linalg.norm(normal,axis=1)[:,None]
            if normal[0,0]<0.:normal=-normal
            wide=np.broadcast_to(np.r_[0.,across],v.shape).copy()
            wide[:,0]=-(normal[:,1:]*across).sum(1)/np.maximum(normal[:,0],.12)
            wide/=np.linalg.norm(wide,axis=1)[:,None]
            # 梯形金属条四壁与两端封口，装配端插入型材内。各自保留硬边。
            profile=[(-1.,-1.),(0.,-.80),(0.,.80),(-1.,1.),(-1.,-1.)]
            h=np.arange(ss-1)
            for j in range(4):
                l,r=profile[j:j+2]
                u=v+l[0]*thick*q+l[1]*.50*w*wide
                t=v+r[0]*thick*q+r[1]*.50*w*wide
                m=np.cross(np.gradient(v,axis=0),t-u)
                m/=np.maximum(np.linalg.norm(m,axis=1)[:,None],1.e-9)
                z=np.r_[np.c_[h,h+1,h+ss],np.c_[h+1,h+1+ss,h+ss]]
                correct=[-wide,normal,wide,-normal][j]
                if np.sum(correct*m)<0:m=-m;z=z[:,::-1]
                vs.extend([u,t]);ns.extend([m,m]);fs.append(z+base)
                base+=2*ss
            for t,direction_end in [(0,v[0]-v[1]),(-1,v[-1]-v[-2])]:
                cap=np.asarray([v[t]+a*thick*q[t]+b*.5*w*wide[t] for a,b in profile[:-1]])
                m=np.cross(cap[1]-cap[0],cap[2]-cap[0])
                m=m/np.linalg.norm(m)
                z=np.array([[0,1,2],[0,2,3]])
                if m@direction_end<0:m=-m;z=z[:,::-1]
                vs.append(cap);ns.append(np.tile(m,(4,1)));fs.append(z+base)
                base+=4
    if not vs:raise ValueError('缺少格网 '+p.name)
    yield 'CarPart',np.vstack(vs),np.vstack(ns),np.tile([.45,0.],(base,1)),np.vstack(fs),np.tile(WIRE,(base,1))

def vanes(f,p):
    s=p.spec
    seat=s['seat']*.001
    for z in s.get('bars',[]):
        q=span(p,[0,1],z*.001,.003)
        if q is None:raise ValueError((s['name'],z,'叶片超出周界'))
        yield rod(f,q,-seat+.006,s.get('blade',7)*.001,.018,FIN,.33,recess=True,fan=.0025)
        if s.get('silver'):
            yield rod(f,q,-seat+.009,.004,.004,SILVER,.88,recess=True)
    for y in s.get('posts',[]):
        q=span(p,[1,0],y*.001,.002)
        if q is not None:
            yield rod(f,q,-seat-.007,s.get('post_width',7)*.001,.012,DARK,.04,recess=True)

def brake_air(f,p):
    """F40 前制动风道。从格网后座的四边形收口为轮罩内侧的圆管接口。"""
    from front_intake import closed_ring
    end_y,end_x,end_z=.574,3.945,.235
    q=p.section(1.04)
    origin=np.array([f.cy,f.cz])
    delta=q-origin
    ray=delta/np.linalg.norm(delta,axis=1)[:,None]
    inlet=f.place(q,-.001*(p.spec['seat']+17.),True)
    out=[]
    for depth in [0,.0025]:
        guides=[]
        for t in (0.,.20,.44,.64,.84,1.):
            w=t*t*(3.-2.*t)
            u=delta*(1-w)+.043*ray*w
            yz=u+ray*depth+origin+(np.array([end_y,end_z])-origin)*w
            guides.append(np.c_[inlet[:,0]*(1.-t)+t*end_x,yz])
        out.extend(guides if depth==0 else guides[::-1])
    return closed_ring(np.stack(out,axis=1),BLACK,.10)

def finish(c,p):
    f=Face(c,p)
    s=p.spec
    yield from roll(f,p)
    if c.k=='f40' and p.name=='Duct':yield brake_air(f,p)
    style=s['style']
    if style=='vertical':
        limit=p.section(1.15)[:,0].max()-.022
        for y in np.linspace(-limit,limit,int(s['count'])):
            path=span(p,[1.,0.],y,.005)
            if path is None:raise ValueError(('竖栅超出框',y))
            sag=.012*np.sin(np.linspace(0,np.pi,len(path)))
            yield rod(f,path,-.013-sag,.011,.029,FIN,.33)
            yield rod(f,path,-.011-sag,.0051,.0045,(.17,.185,.203,.24),.81)
        for z in (.562,.706):
            yield rod(f,span(p,[0.,1.],z,.002),-.039,.005,.010,DARK,.12)
    elif style=='net':
        if s.get('brace')=='gtr_upper':
            # 小梯形中网的两翼是深黑导流壁，不能让面网穿过 U 形肋。
            gate=[[-.392,.654],[-.336,.586],[-.321,.571],[-.287,.565],[.287,.565],[.321,.571],[.336,.586],[.392,.654]]
            yield from net(f,p,gate)
            for sign in (-1,1):
                yield rod(f,np.array([[.310,.572],[.349,.611],[.375,.644]])*[sign,1.],-.039,.027,.029,DARK,.08)
        else:yield from net(f,p)
    elif style=='vane':yield from vanes(f,p)
    elif style=='classic':yield from classic(f,p)
    elif style=='cooler':yield from cooler(f,p)
    else:raise ValueError(style)
    if 'fog' in s:
        from lamps import bowl
        from coach_shapes import can
        y,z,r=np.asarray(s['fog'])*.001
        centre=f.place(np.array([y,z]),-.040)
        axis=np.array([1.,0.,0.])
        yield can(centre,axis,[(-.064,r+.002),(-.058,r+.007),(-.045,r+.007)],RUBBER,.08)
        for piece in bowl(centre,r,'h'):yield piece
    yield from braces(f,p)

def braces(f,p):
    kind=p.spec.get('brace')
    if not kind:return
    if kind in ('supra','nsx'):
        z=.293 if kind=='supra' else .262
        path=span(p,[0,1],z,.010)
        yield rod(f,path,-.016,.015,.041,PAINT,0.,'CarBody')
        for y in ([0.] if kind=='supra' else [-.174,.174]):
            path=span(p,[1.,0.],y,.006)
            yield rod(f,path,-.049,.009,.018,TRIM,.15)
    elif kind=='evo':
        yield rod(f,span(p,[1.,0.],0.,.009),-.008,.048,.032,TRIM,.16)
    elif kind=='gtr_upper':
        path=np.array([[-.374,.642],[-.343,.591],[-.324,.576],[-.284,.572],
                       [-.16,.571],[0,.571],[.16,.571],[.284,.572],[.324,.576],[.343,.591],[.374,.642]])
        yield rod(f,path,-.012,.020,.044,TRIM,.22)
    elif kind=='gtr_lower':
        for side in (1.,-1.):
            path=np.array([[.392,.221],[.377,.272],[.352,.361],[.339,.38],[.306,.392]])*[side,1.]
            yield rod(f,path,-.011,.024,.05,TRIM,.23)
    else:raise ValueError(kind)

def cooler(f,p):
    # Evo 的铝芯、压扁管、两侧封头及后面承载板有各自的厚度。
    from coach_shapes import casting
    x=f.place(np.asarray([0.,.307]))[0]
    yield casting([x-.084,0.,.307],[.026,.709,.219],.012,DARK,.15)
    for z in np.linspace(.208,.406,16):
        yield casting([x-.062,0.,z],[.027,.680,.0066],.003,STEEL,.68,bevel=.001)
    for y in (-.345,.345):
        yield casting([x-.059,y,.307],[.045,.025,.218],.011,STEEL,.57)

def classic(f,p):
    """四圆灯前围。横叶在灯杯背板边缘截断，E30 中间总成单独压入，GTI 使用嵌入式红饰条。"""
    from intake_shapes import P
    from front_intake import Mouth
    s=p.spec
    keep=shapely.Polygon(p.section(.96))
    if s.get('red_trim'):
        yield rim(f,p,[(.19,1.),(.18,3.),(.24,4.),(.46,4.7),(.65,4.),
                       (.72,3.),(.71,1.)],(.59,.018,.012,.29),.16)
    else:
        cy,cz,w,h,r,b,n=s['kidneys']
        keep=keep.difference(shapely.box(-.001*(cy+w/2-b/2),0,.001*(cy+w/2-b/2),1.))
        for side in (1,-1):
            x=cy*side
            a=Mouth(P('Insert',[[x-w/2,cz-h/2],[x+w/2,cz-h/2],[x+w/2,cz+h/2],[x-w/2,cz+h/2]],
                    r,b,'vane',32,trim='satin'))
            yield rim(f,a,[(-.13,-30.),(-.17,-5.),(-.10,2.),(.015,2.7),(.73,-1.),
                           (1.03,-1.),(1.13,-8.),(1.12,-35.),(.50,-42.),(-.08,-41.)],BLACK,.06)
            yield rim(f,a,[(.01,-2.),(-.01,3.5),(.06,7.1),(.23,9.5),(.64,9.8),
                          (.89,8.5),(1.,6.),(1.,-4.),(.78,-5.),(.77,.65),(.16,.41)],(.66,.681,.71,.176),.94)
            for u in np.linspace(x-w/2+b+11,x+w/2-b-11,n):
                line=span(a,[1.,0.],u*.001,.003)
                yield rod(f,line,-.005,.0065,.027,FIN,.35)
            for v in (.564,.663):
                yield rod(f,span(a,[0.,1.],v,.003),-.027,.005,.008,TRIM)
    # 外部套筒与外壳一并成型，玻璃、灯壳和光学件可整组向前抽出。
    for y,z,r,_ in s['round_lamps']:
        for sign in (1,-1):
            centre=np.array([sign*y,z])*.001
            t=np.arange(72)*(2.*np.pi/72.)
            radial=np.c_[np.cos(t),np.sin(t)]
            def ring_at(profile,colour,metal):
                from front_intake import closed_ring
                return closed_ring(np.stack([f.place(centre+radial*((r+dr)*.001),dx*.001) for dr,dx in profile],1),colour,metal)
            yield ring_at([(2.3,-39.),(2.0,-8.),(2.4,-2.),(3.1,2.),(4.7,3.),
                           (7.6,2.8),(10.7,.4),(12.3,-5.),(12.6,-42.),(9.,-47.),(4.,-47.)],BLACK,.21)
            yield ring_at([(3.6,1.),(3.4,3.),(4.1,4.),(5.2,4.2),(6.1,3.),(6.1,1.)],STEEL,.69)
            keep=keep.difference(shapely.Point(centre).buffer((r+11)*.001,quad_segs=24))
    for direction,heights in enumerate((s['bars'],s['posts'])):
        for level in heights:
            line=np.array([[-1.,level*.001],[1.,level*.001]])[:,::1 if not direction else -1]
            for segment in shapely.get_parts(keep.intersection(shapely.LineString(line))):
                if segment.length<.010:continue
                a,b=np.asarray(segment.coords)[[0,-1]]
                q=np.linspace(a,b,max(4,int(np.ceil(segment.length/.024))+1))
                if direction:yield rod(f,q,-.032,.006,.013,DARK,.17)
                else:yield rod(f,q,-.012,.001*s['blade'],.024,FIN,.31,fan=.003)
