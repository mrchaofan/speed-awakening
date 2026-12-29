"""车库下围套件。基于实际保险杠和门槛的截线放样，距离使用米。
取左侧装配坐标，前/后/侧的局部外向分别是 +X、−X、+Y。
"""
import numpy as np
from scipy.ndimage import gaussian_filter1d,median_filter
from coach_shapes import loft,sweep,can,mirror,STEEL
from assemble import tyre
import arches

CF=(.022,.026,.030,.29)

def rail(items,stations,axis,sign=1,drop=.018):
    """横站精确截取低处的三角面。极小值定安装高，在其上 drop 范围内找最外端。
    一小段底护板翻边会低于整个门槛，取低频导轨以免把网格噪声转录到改件上。
    """
    tri=np.vstack([v[f] for m,v,n,u,f,c in items if m in ('CarBody','CarPart','CarBlack')]).astype(float)
    tri=tri[tri[:,:,2].min(1)<.38]
    if axis==0:tri=tri[tri[:,:,1].max(1)>.35]
    lo,hi=tri[:,:,axis].min(1),tri[:,:,axis].max(1)
    path=[]
    for station in stations:
        q=tri[(lo<=station)&(hi>station)]
        if not len(q):
            path.append([np.nan,np.nan])
            continue
        a,b=q,np.roll(q,-1,axis=1)
        mask=(a[:,:,axis]>station)!=(b[:,:,axis]>station)
        a,b=a[mask],b[mask]
        h=(station-a[:,axis])/(b[:,axis]-a[:,axis])
        edge=(a+h[:,None]*(b-a)).reshape(-1,2,3)
        xy=sign*edge[:,:,1-axis]
        z=edge[:,:,2]
        bottom=z.min()
        # 在局部剖面的低段上取最外端，补上向上穿过取样带边缘的线段。
        high=bottom+drop
        ix=(z.min(1)<=high)&(z.max(1)>high)
        outer=xy[z<=high].max()
        if ix.any():
            t=(high-z[ix,0])/(z[ix,1]-z[ix,0])
            outer=max(outer,((1-t)*xy[ix,0]+t*xy[ix,1]).max())
        path.append([outer,bottom])
    v=np.array(path)
    valid=np.isfinite(v[:,0])
    if valid.mean()<.78:raise ValueError('安装区域与轮口不吻合')
    v[~valid]=np.stack([np.interp(stations[~valid],stations[valid],x[valid]) for x in v.T],1)
    v=median_filter(v,size=(3,1),mode='nearest')
    v=gaussian_filter1d(v,.94,axis=0,mode='nearest')
    return v.T

def clearance(c):
    # 同时给胎肩、自转步长误差与左右满舵留空间。
    return (c.wx[0]+max(arches.radius(c,0)+.011,c.R[0]+.034),
            c.wx[1]-max(arches.radius(c,1)+.012,np.hypot(c.R[1]+.003,.53*tyre(c.k,'f'))+.020))

def guides(c,parts):
    start,end=clearance(c)
    x=np.linspace(start,end,43)
    side=rail(parts['SkirtL'],x,0)
    fy=np.linspace(0,c.W*.458,43)
    front=rail(parts['BumperF'],fy,1)
    ry=np.linspace(0,min(c.W*.369,.68),35)
    aft=rail(parts['BumperR'],ry,1,-1)
    return (fy,*front),(x,*side),(ry,-aft[0],aft[1])

def both(q):
    return np.r_[q[:0:-1],q]

def splitter(c,guide,items):
    y,x,z=guide
    # 让底边跨过进气口的局部上凹，转角收至轮罩前方，禁止横穿轮井。
    depth=c.wx[1]+np.hypot(c.R[1]+.003,.53*tyre(c.k,'f'))+.018
    last=np.flatnonzero((x>depth+.028)&(z<np.median(z)+.036))[-1]
    y=y[:last+1]; x=x[:last+1]; z=z[:last+1]
    z0=np.minimum(z,np.median(z)+.006)
    z=gaussian_filter1d(z0,1.35,mode='nearest')
    x=gaussian_filter1d(x,1.,mode='nearest')
    x=np.minimum.accumulate(x)
    edge=np.maximum(x+.059-.026*(y/y[-1])**6,depth+.036)
    back=np.maximum(x-.131,depth)
    q=np.stack([np.c_[xx,y,z+h] for xx,h in [
            (back,.006),(edge-.019,.004),(edge-.004,.001),(edge,-.003),
            (edge-.004,-.009),(edge-.021,-.012),(back,-.009)]],1)
    yield loft(np.concatenate([q[:0:-1]*[1,-1,1],q]),CF,.19,cap=True,avg=False)
    # 拉杆的上铰耳落在前围实体上。格栅横条不能当安装座。
    from contact import Surface
    tri=np.vstack([v[f] for m,v,n,u,f,color in items if m in ('CarBody','CarPart')])
    for sign in [-1,1]:
        i=np.argmin(abs(y-.446*y[-1]))
        start=np.array([edge[i]-.016,sign*y[i],z[i]+.0025])
        q=start+[.017,sign*.035,.088]
        target=Surface(tri).nearest(q[None])[0][0]
        if np.linalg.norm(target-q)>.129 or target[2]<z[i]+.040:continue
        direction=target-start
        direction=direction/np.linalg.norm(direction)
        yield can(start,[0,0,1],[(-.004,.012),(.005,.012),(.008,.008)],STEEL,.78,n=12)
        yield sweep([start,target],.0037,STEEL,.82,10,cap=True)
        yield can(target,[1,0,0],[(-.008,.011),(.004,.012),(.007,.009)],STEEL,.77,n=12)
        for pos in (start+.011*direction,target-.010*direction):
            yield can(pos,direction,[(-.006,.005),(.005,.005)],STEEL,.87,n=6)

def sill(c,guide):
    x,y,z=guide
    # 整块板沿门槛的纵向下沿升降，两端顺轮口逐渐收窄。
    t=(x-x[0])/(x[-1]-x[0])
    outside=y+.047-.019*(2*t-1)**8+.012*np.exp(-((t-.09)/.12)**2)
    sections=np.stack([np.c_[x,pos,z+h] for pos,h in [
        (y-.084,.008),(outside-.007,.004),(outside,.001),
        (outside,-.006),(outside-.009,-.011),(y-.084,-.006)]],1)
    main=loft(sections,CF,.19,cap=True,avg=False)
    yield main
    yield mirror(main)
    # 外侧向上翻起的后端片，以外圆角内侧为根，避免悬空。
    edge=[]
    for xx,h in [(x[0]+.022,.033),(x[0]+.048,.059),(x[0]+.102,.058),
                 (x[0]+.191,.035),(x[0]+.239,.012),(x[0]+.264,.005)]:
        yy=np.interp(xx,x,outside)-.010
        zz=np.interp(xx,x,z)
        edge.append([(xx,yy+dw,zz+dz) for dw,dz in
                     [(-.003,-.003),(.003,-.003),(.002,h),(-.002,h)]])
    fin=loft(edge,CF,.19,cap=True,avg=False)
    yield fin
    yield mirror(fin)

def venturi(c,guide):
    """中置扩散板。对左右不对称排气，宽度按较窄一侧设置。
    原厂已配有扩散器的车替换对应总成，保留原厂安装位和尾管的穿出口。
    """
    from tailpipe import locations
    from fascia_detail import diffuser
    if c.k in ('e46gtr','r35'):
        group=[]
        diffuser(c,lambda part,*mesh:group.append(mesh),sport=True)
        yield from group
        return
    y,x,z=guide
    width=y[-1]
    if locations(c) and c.k!='f40':
        width=min(width,min(abs(y)-r-.034 for x,y,z,r in locations(c)))
    if c.k=='v60':width=min(width,.461)
    half=np.linspace(0,width,23)
    # 在开口两端支承，跨过牌照凹位。使曲面在中心线对称光顺。
    zz=gaussian_filter1d(np.interp(half,y,z),2.)
    xx=gaussian_filter1d(np.interp(half,y,x),1.6)
    xx=np.clip(xx,xx.min(),xx.min()+.077)
    zz=np.clip(zz,np.median(zz)-.029,np.median(zz)+.012)
    if c.k=='f40':
        zz[half<.158]=.193
        zz=gaussian_filter1d(zz,1.1)
    yf=np.r_[-half[:0:-1],half]
    tail=both(xx)-.055
    upper=both(zz)+.007
    inner=np.minimum(c.wx[0]-c.R[0]-.028,tail+.489)
    bed=np.maximum(.076,upper-np.clip((inner-tail)*.162,.043,.077))
    section=np.stack([np.c_[a,yf,b] for a,b in [
        (tail+.002,upper-.007),(tail+.009,upper),(tail+.108,upper),
        (inner,bed),(inner,bed-.010),(tail+.103,upper-.013),(tail+.007,upper-.014)]],1)
    yield loft(section,CF,.17,cap=True,avg=False)
    for station in np.linspace(-.956*width,.956*width,5):
        a,z0,b,z1=[np.interp(station,yf,t) for t in (tail,upper,inner,bed)]
        zmin=max(.062,z1-.022)
        rows=[]
        for xx,lo,hi in [(a-.016,z0-.034,z0-.027),(a+.002,zmin+.016,z0-.008),
                         (a+.068,zmin,z0-.005),(a+.101,zmin,z0-.005),
                         (b-.027,z1-.017,z1-.002)]:
            rows.append([(xx,station+d,h) for d,h in
                         [(-.003,lo),(.003,lo),(.003,hi),(-.003,hi)]])
        yield loft(rows,CF,.17,cap=True,avg=False)

def kit(c,parts):
    front,side,rear=guides(c,parts)
    return dict(Lip_cf=list(splitter(c,front,parts['BumperF'])),Skirt_cf=list(sill(c,side)),
                Diff_cf=list(venturi(c,rear)))
