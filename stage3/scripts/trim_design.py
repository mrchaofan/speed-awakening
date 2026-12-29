"""车侧/保险杠的附属零件。所有设计点单位 mm，与 body_design 采用相同坐标。
开口在裁剪之前定义，外缘以母面上的实测共边为截面导轨。"""
from copy import deepcopy
import numpy as np
from scipy.interpolate import CubicSpline
from shell import ID,sst,smax

# 局部多边形只定义一个开口的轮廓，按有向距离平滑角点。格栅叶片独立放样。
# 类型、轮廓、圆角过渡、腔深、衬条宽、横向叶片数。
SIDE_INTAKE={
    'e46gtr':[('fender',[(3090,721),(3375,717),(3327,630),(3091,639)],24,26,4,4)],
    'r35':[('fender',[(3063,729),(3270,731),(3079,399),(3046,389),(3049,518)],29,39,7,2)],
    'r34':[('bumper',[(4111,499),(4189,493),(4219,298),(4129,300)],22,38,5,0)],
    'evo9':[('bumper',[(4004,492),(4043,490),(4092,304),(4057,303)],20,32,6,0)],
    'supra':[('quarter',[(1433,456),(1511,465),(1488,357),(1461,329),(1432,341),(1417,413)],26,42,5,5)],
    'nsx':[('quarter',[(1464,611),(1616,644),(1584,438),(1544,315),(1495,350),(1454,513)],40,57,6,0)],
    'f40':[('trunk',[(x,758),(x+42,757),(x+59,524),(x+16,526)],10,25,3,0) for x in (84,144,205,266)]+[
        ('quarter',[(1663,712),(1812,741),(1792,569),(1680,603)],20,46,4,0),
        ('skirt',[(1458,428),(1820,349),(1485,237)],21,48,5,6)],
}
SIDETAGS={label:39+i for i,label in enumerate(['fender','bumper','quarter','trunk','skirt'])}
# 后/前门腰饰条中心高度、全高、凸出量、材质、轮拱收尾退距
MOULD={
    'e46gtr':(544,507,28,8,'paint',110),
    'e30m3':(518,506,26,7,'paint',69),
    'santana':(513,512,74,14,'rubber',48),
    'ae86':(521,519,38,10,'rubber',56),
    'p406':(548,494,47,12,'rubber',58),
    'golf2':(498,494,32,11,'rubber',98),
    'r34':(522,516,22,5,'paint',59),
    'evo9':(551,521,19,5,'paint',121),
    'f40':(452,436,13,4,'rubber',57),
}
# 杠上防擦条/压筋的高度、宽度、凸出、材质、车牌或格栅避空半宽、侧面末端到车头或尾的距离
BANDS={
 'p406':([(487,51,12,'rubber',246,470)],[(559,60,13,'rubber',0,511)]),
 'e46gtr':([(475,24,8,'paint',345,402)],[(531,37,11,'paint',0,527)]),
 'e30m3':([(476,30,10,'rubber',205,404)],[(514,31,11,'rubber',0,526)]),
 'santana':([(492,39,10,'rubber',0,413)],[(501,45,12,'rubber',0,542)]),
 'ae86':([(529,18,9,'rubber',0,334)],[(516,37,11,'rubber',0,457)]),
 'golf2':([(488,24,11,'rubber',0,343)],[(495,28,10,'rubber',0,359)]),
 'f40':([(345,13,6,'rubber',0,621)],[(438,14,6,'rubber',0,512)]),
 'r35':([(179,32,13,'rubber',0,457)],[]),
 'r34':([(135,19,13,'rubber',0,422)],[]),
 'evo9':([(161,16,10,'paint',0,566)],[]),
}
# 小型转向/示宽灯。车侧的半椭圆灯座和带纹灯罩，不从材质高光猜造型。
REPEATERS={
 'r35':('BumperF',4242,583,154,37,'amber'),
 'r34':('Fender',3205,692,71,33,'clear'),
 'p406':('Fender',3307,647,65,31,'amber'),
 'evo9':('Fender',3184,692,74,33,'amber'),
 'f40':('Hood',3829,481,39,39,'amber'),
 'p993':('Fender',2930,687,71,35,'amber'),
 'fd3s':('Fender',2890,573,88,41,'amber'),
 'supra':('Fender',3049,602,74,37,'amber'),
}
# 侧门镜底座位置和镜壳尺寸另由 mirror_kit 定义。
COL={'rubber':(.020,.022,.026,.50),'paint':(1,1,1,1),'satin':(.32,.34,.35,.29),'red':(.32,.004,.003,.36)}
def parameters(k):
    return deepcopy(dict(intakes=SIDE_INTAKE.get(k,[]),mould=MOULD.get(k),
                         bands=BANDS.get(k,([],[])),repeater=REPEATERS.get(k)))

def polycut(x,z,points,fillet):
    """凸轮廓的 C2 圆滑半平面交。传入米制局部坐标。"""
    t=np.asarray(points)*.001
    a,b=t.T; sg=np.sign(np.sum(a*np.roll(b,-1)-b*np.roll(a,-1)))
    r=-np.inf
    for (x0,z0),(x1,z1) in zip(t,np.roll(t,-1,0)):
        u,v=x1-x0,z1-z0
        d=sg*(v*(x-x0)-u*(z-z0))/np.hypot(u,v)
        r=smax(r,d,fillet*.001)
    return r

def cut(p,n,L,spec):
    x,y,z=p.T
    for kind,outline,fillet,*_ in spec['intakes']:
        span=np.array(outline)*.001
        lo,hi=span.min(0),span.max(0)
        j=np.flatnonzero((x>lo[0])&(x<hi[0])&(z>lo[1])&(z<hi[1])&
                         (np.abs(y)>.55)&(L==ID[kind])&(np.sign(y)*n[:,1]>.22))
        if len(j):
            take=polycut(x[j],z[j],outline,fillet)<0
            L[j[take]]=SIDETAGS[kind]

def side(c,x,z):
    """从整车纵剖面沿正 Y 射线取横向曲面位置。"""
    x,z=np.broadcast_arrays(x,z)
    a=np.full(x.shape,.32);b=np.full(x.shape,c.W*.5+.12)
    for _ in range(17):
        m=(a+b)*.5;hit=c.f(x,m,z)<0
        a=np.where(hit,m,a);b=np.where(hit,b,m)
    return (a+b)*.5

def mirrored(emit,part,mesh):
    m,V,N,U,F,C=mesh
    for sign in [1,-1]:
        key=part+('L' if sign>0 else 'R') if part in ('Door','DoorR','Fender','Skirt','Mirror') else part
        emit(key,m,V*[1,sign,1],N*[1,sign,1],U,F if sign>0 else F[:,::-1],C)

def mould_section(points,normal,profile,w,h,mat):
    """沿外法线与局部竖向构造带包边的防擦条。首尾在覆盖面下方终止。"""
    from partlib import _loft
    from panel_mesh import norm
    tangent=norm(np.gradient(points,axis=0))
    up=norm(np.cross(tangent,normal))
    if np.mean(up[:,2])<0:up=-up
    s=normal
    arclen=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    cap=np.minimum(arclen,arclen[-1]-arclen)
    fade=sst(0.,min(.017,arclen[-1]*.16),cap)
    scale=.66+.34*fade
    path=[]
    for a,b in profile:
        path.append(points+up*scale[:,None]*a*w+s*((b*h+.0035)*(.20+.80*fade)-.0035)[:,None])
    return _loft(np.stack(path,axis=1),'CarBody' if mat=='paint' else 'CarPart',COL[mat],.69 if mat=='satin' else 0.)
BEAD=[(-.5,-.38),(-.5,.38),(-.42,.87),(-.29,1.),(.28,1.),(.40,.92),(.5,.45),(.5,-.38)]
def side_mould(c,layout,emit,spec):
    if not spec['mould']:return
    z0,z1,h,d,mat,pad=spec['mould']
    lo,hi=c.wx[0]+c.R[0]+pad/1000,c.wx[1]-c.R[1]-pad/1000
    if c.k=='f40':lo=1.845
    def waist(x):return (z0+(z1-z0)*np.clip((x-lo)/(hi-lo),0,1))*.001
    # 饰条在每条车门边上收口，绝不跨越两件的开合缝。
    def cuts(edge,p,dz=0.):
        x=float(edge(.48))
        for _ in range(5):x=float(edge(np.clip((waist(x)+dz-layout.sill)/(p-layout.sill),0,1)))
        return x
    # 半高范围内取最内位置，斜穿后轮眉的门边尤其不能只在中线处断开。
    xa=max(lo,*(cuts(layout.aft,layout.p0,dz) for dz in (-h*.0005,0.,h*.0005)))
    xb=min(hi,*(cuts(layout.fore,layout.p1,dz) for dz in (-h*.0005,0.,h*.0005)))
    zones=[(lo,min(xa,*(cuts(layout.aft,layout.p0,dz) for dz in (-h*.0005,h*.0005))),'Body'),(max(xb,*(cuts(layout.fore,layout.p1,dz) for dz in (-h*.0005,h*.0005))),hi,'Fender' if c.k!='f40' else 'Hood')]
    if layout.four:
        mid=float(layout.split(waist((lo+hi)/2)))
        zones.extend([(xa,mid,'DoorR'),(mid,xb,'Door')])
    else:zones.append((xa,xb,'Door'))
    from shell import grad
    from panel_mesh import norm
    for a,b,part in zones:
        if b-a<.041:continue
        t=np.linspace(0,1,4+int((b-a)/.035))
        x=a+.004+(b-a-.008)*(.5-.5*np.cos(t*np.pi))
        z=waist(x);y=side(c,x,z)
        p=np.c_[x,y,z]
        normal=norm(grad(c.f,p)[1])
        mirrored(emit,part,mould_section(p,normal,BEAD,.001*h,.001*d,mat))

def fascia(c,emit,spec):
    """防擦条随包角过渡到侧面。沿轴向/横向联合射线求交，不将前视图拉伸到翼板。"""
    from shell import grad
    from panel_mesh import norm
    for sign,bands in zip([1,-1],spec['bands']):
        for height,w,d,mat,cutback,side_end in bands:
            org=c.L-side_end*.001 if sign>0 else side_end*.001
            count=139
            t=np.linspace(0,np.pi/2,count)
            vx=sign*np.cos(t);vy=np.sin(t)
            z=np.full(count,height*.001)
            if c.k=='f40':z+=.001
            lo=np.zeros(count);hi=np.full(count,1.3)
            for _ in range(17):
                m=(lo+hi)*.5
                take=c.f(org+m*vx,m*vy,z)<0
                lo=np.where(take,m,lo);hi=np.where(take,hi,m)
            x,y=org+lo*vx,lo*vy
            if c.k=='f40' and sign>0:
                z=.339+.075*np.clip((c.L-x)/.7,0,1)-.014
                lo=np.zeros(count);hi=np.full(count,1.3)
                for _ in range(17):
                    m=(lo+hi)*.5
                    take=c.f(org+m*vx,m*vy,z)<0
                    lo=np.where(take,m,lo);hi=np.where(take,hi,m)
                x,y=org+lo*vx,lo*vy
            p=np.c_[x,y,z]
            ok=(np.abs(c.f(x,y,z))<.002)&(y>=cutback*.001)
            if not ok.any(): continue
            ix=np.flatnonzero(ok)
            cuts=np.where(np.diff(ix)>1)[0]+1
            for segment in np.split(ix,cuts):
                if len(segment)<8:continue
                q=p[segment]; part='BumperF' if sign>0 else 'BumperR'
                if segment[0]==0:q=np.r_[q[:0:-1]*[1,-1,1],q]
                mesh=mould_section(q,norm(grad(c.f,q)[1]),BEAD,w*.001,d*.001,mat)
                if segment[0]==0:emit(part,*mesh)
                else:mirrored(emit,part,mesh)

def intake_edges(emit,part,tag,V,N,f,depth):
    from panel_mesh import edgebasis,boundary,strip,move_ring,norm
    # 嵌件的卷边和叶片以切口本身为导轨。向里翻折到独立腔壁上。
    e=boundary(f,len(V)); b,p,n,s=edgebasis(V,N,e)
    clr=(.040,.045,.051,.35)
    w=.006 if tag in (SIDETAGS['fender'],SIDETAGS['quarter']) else .0038
    profile=[(-.65,-.003),(-.40,.0018),(.05,.0028),(.78,.0015),(1.,-.002),(1.,-min(.019,depth*.7))]
    if tag==ID['grille']:
        # 格栅框的脚向格栅内部压入，不能越过灯与机盖间的短边。
        profile=[(.05,-.002),(.08,.001),(.27,.0018),(.80,.0014),(1.,-.002),(1.,-min(.019,depth*.7))]
    ring=[move_ring(p,b,s*(r*w)+n*h) for r,h in profile]
    for j,((u,v),(a,z)) in enumerate(zip(profile,profile[1:])):
        d=norm(s*(v-z)+n*(a-u)*w)
        strip(emit,part,'CarPart',b,ring[j],ring[j+1],d,d,clr,rev=True)

def intake_blades(c,emit,spec):
    from partlib import _loft
    for kind,outline,fillet,depth,bezel,count in spec['intakes']:
        if not count:continue
        q=np.array(outline)*.001
        a,b=q.min(0);d,e=q.max(0)
        zz=np.linspace(b,e,count+2)[1:-1]
        x=np.linspace(a,d,220)
        spans=[]
        for z in zz:
            g=x[polycut(x,z,outline,fillet)<0]
            if len(g)>3:spans.append((g.min(),g.max(),z))
        if not spans:continue
        X=np.array([np.linspace(aa-.001,bb+.001,10) for aa,bb,m in spans])
        Z=np.broadcast_to(np.array([m for aa,bb,m in spans])[:,None],X.shape)
        Y=side(c,X,Z)
        target=dict(fender='Fender',skirt='Skirt',quarter='Body',bumper='BumperF',trunk='Trunk')[kind]
        for x,y,z in zip(X,Y,Z):
            h=min(.0034,(e-b)/(count+1)*.19)
            path=np.stack([np.c_[x,y+v,z+t*h] for v,t in [(-.019,-1.35),(-.004,-1.),(-.0022,-.5),(-.0022,.7),(-.004,1.),(-.019,.55)]],axis=1)
            mirrored(emit,target,_loft(path,'CarPart',(.035,.038,.043,.39),.24))

def arch_edge(c,emit):
    """Golf Mk2 注塑轮眉、赛车宽体轮口贴边。沿弧长求交，轮口下端停在包围接缝。"""
    if c.k not in ('golf2','e46gtr','e30m3','santana'):return
    from partlib import _loft
    for axle,(w,r) in enumerate(zip(c.wx,c.R)):
        limit=(.528,.528) if c.k=='golf2' else (.59,.515) if c.k=='e46gtr' else (.55,.519) if c.k=='e30m3' else (.553,.562)
        h=.052 if c.k=='golf2' else .015 if c.k=='santana' else .025
        from arches import radius
        ext=radius(c,axle)
        t0=np.arcsin(np.clip((limit[axle]-r)/ext,0,1))
        t=np.linspace(t0,np.pi+.015,74) if axle else np.linspace(-.015,np.pi-t0,74)
        dr=np.array([.001,.004,.015,.65,.88,1.,1.01])
        top=(.015 if c.k=='golf2' else .006)
        a=np.c_[dr,[0,.48,1.,.9,.6,.23,-.31]]
        R=ext+.001+dr[None]*h
        x=w+R*np.cos(t[:,None]);z=r+R*np.sin(t[:,None])
        y=side(c,x,z)+a[None,:,1]*top-.001
        path=np.stack([x,y,z],2)
        mt=c.k=='golf2'
        mirrored(emit,'Fender' if axle else 'Body',_loft(path,'CarPart' if mt else 'CarBody',COL['rubber'] if mt else COL['paint']))

def repeater(c,emit,spec):
    if not spec['repeater']:return
    from partlib import pad
    part,x,z,w,h,col=spec['repeater']
    X,Z,W,H=np.array([x,z,w,h])*.001
    for margin,d,mt,rgb in [(1.09,.0035,'CarPart',(.018,.020,.024,.40)),(1.,.007,'CarLens',(.85,.285,.030,.045) if col=='amber' else (.70,.020,.015,.095) if col=='red' else (.69,.72,.75,.04)),(.84,.004,'CarChrome',(.60,.53,.26,.21))]:
        v,n,f=pad(c,X,Z,W*margin,H*margin,d,4 if W>.056 else 2)
        mirrored(emit,part,(mt,v,n,np.c_[v[:,0]+10,v[:,2]],f,np.tile(rgb,(len(v),1))))

def decorate(c,emit,layout):
    spec=c.design['trims']
    side_mould(c,layout,emit,spec)
    fascia(c,emit,spec)
    intake_blades(c,emit,spec)
    arch_edge(c,emit)
    repeater(c,emit,spec)
    markers=spec.setdefault('markers',{
        'fd3s':[('BumperR',371,402,154,38,'red')],
        'nsx':[('Body',338,527,117,36,'red')]
    }.get(c.k,[]))
    for q in markers:repeater(c,emit,dict(repeater=q))
    if c.k=='r35':vent_bridge(c,emit)
    if c.k=='e46gtr':gt_trim(c,emit)

def vent_bridge(c,emit):
    """GT-R 前翼子板进气道上方的拉丝金属压盖，前侧为斜收的导风边。"""
    from coach_shapes import loft,SILVER,TRIM
    t=np.linspace(0,1,17)
    x=3.061+.240*t
    z=.735-.003*t+.006*np.sin(np.pi*t)
    y=side(c,x,z)
    rows=[]
    for a,b,d,u in zip(x,y,z,t):
        drop=.021*(1.-.52*sst(.75,1.,u))
        rows.append([[a,b-.004,d+drop],[a,b+.007,d+drop],[a,b+.011,d+drop-.004],
                     [a,b+.015,d-drop+.004],[a,b+.012,d-drop],[a,b-.009,d-drop]])
    mirrored(emit,'Fender',loft(rows,SILVER,.81,cap=True,avg=False))
    t=np.linspace(0,1,24)
    x=3.075+.191*t
    z=.399+.323*t
    y=side(c,x,z)
    rows=[[(xx-.011,yy-.010,zz),(xx-.011,yy+.003,zz),(xx-.005,yy+.006,zz),
           (xx+.006,yy+.006,zz),(xx+.014,yy+.001,zz),(xx+.014,yy-.007,zz)] for xx,yy,zz in zip(x,y,z)]
    mirrored(emit,'Fender',loft(rows,TRIM,.22,cap=True,avg=False))

def gt_trim(c,emit):
    """E46 前唇与阶梯侧裙，按前围底线、两轮口及车门下边取得安装位置。"""
    from structure import level
    from coach_shapes import loft,PAINT,TRIM,RUBBER
    from lamps import surfx
    import arches
    y=np.linspace(-.811,.811,61)
    x=surfx(c.f,y,0*y+.151,c.L,True)
    z=level(c,x-.090,y,False)
    for path,mat,rgb in [([(-.129,.037),(-.012,.031),(.009,.022),(.014,.012),(.005,.002),(-.095,.002)],'CarBody',PAINT),
                         ([(-.130,.007),(.021,.006),(.027,.002),(.027,-.006),(.020,-.009),(-.130,-.007)],'CarPart',RUBBER)]:
        # 安装边在车角随轮弧收短，防止转向并下伸的胎肩碰到前唇背部。
        foot=c.wx[1]+arches.radius(c,1)-.002
        rows=np.stack([np.c_[np.maximum(x+a,foot+(.006 if a>-.10 else 0.)),y,z+h] for a,h in path],axis=1)
        emit('BumperF',*loft(rows,rgb,.0,mat,cap=True,avg=False))
    x=np.linspace(c.wx[0]+arches.radius(c,0)+.018,c.wx[1]-arches.radius(c,1)-.02,45)
    base=level(c,x,0*x+.718,False)
    y=side(c,x,base+.069)
    rise=sst(x[-1]-.22,x[-1],x)*.045+.058*(1.-sst(x[0],x[0]+.338,x))
    for path,mat,rgb in [([(-.054,.119),(-.001,.097),(.008,.079),(.023,.051),(.033,.046),(.029,.023),(.011,.011),(-.081,.021)],'CarBody',PAINT),
                          ([(-.083,.031),(.020,.027),(.030,.010),(.027,.001),(-.076,.002)],'CarPart',TRIM)]:
        q=np.stack([np.c_[x,y+dy,base+dz+rise*sst(.026,.10,dz)] for dy,dz in path],axis=1)
        mirrored(emit,'Skirt',loft(q,rgb,.0,mat,avg=False,cap=True))
    # 牌照上方的外拉手与下方照明遮檐，整件随行李厢盖升起。
    y=np.linspace(-.253,.253,36)
    z=.831-.007*(y/.253)**2
    x=surfx(c.f,y,z,c.L,False)
    fade=1.-.66*sst(.211,.253,abs(y))
    path=[(.003,.009),(-.008,.010),(-.020,.005),(-.022,-.005),(-.018,-.010),(.003,-.010)]
    rows=np.stack([np.c_[x+dx*fade,y,z+dz] for dx,dz in path],axis=1)
    emit('Trunk',*loft(rows,PAINT,.0,'CarBody',cap=True,avg=False))
