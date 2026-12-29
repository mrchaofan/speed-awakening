"""按真实跳灯开口装配灯箱，收起为绑定姿态。车头 +X，车左 +Y，单位 m。
轴高、左右侧板、前框和固定灯井由盖板采样导出，灯具宽高来自各车型的灯具表。
"""
import numpy as np
from scipy.interpolate import LinearNDInterpolator,NearestNDInterpolator
from lamps import rr,rlamp,rloft
from coach_shapes import loft,mirror,transformed,can,PAINT,TRIM,STEEL,RUBBER
from panel_mesh import boundary,safe_shift,strip
from lampdef import POP

# 实测灯盖横向范围扣除翼子板和盖板卷边的安装空间。灯井留 12~25 mm 空间容纳转轴。
BAY={
    'ae86':(.370,.600,.015,.020),
    'fd3s':(.481,.657,.026,.030),
    'nsx':(.450,.660,.017,.032),
    'f40':(.601,.804,.018,.032),
}

# 固定灯后盖及其分腔隔板的避让截面。每个站位为从井口向井底的深度比例和
# 最前沿后退量（毫米）。AE86 在转向灯上方折回，F40 连井口也要让开横卧灯桶。
WELL_PROFILE={
    'ae86':((0.,0),(.40,70),(1.,90)),
    'nsx': ((0.,0),(1.,24)),
    'f40': ((0.,20),(.32,49),(1.,70)),
}

def well_sections(k,top,floor):
    if k=='f40':
        # 翻罩前端向下收。用渐缩的斜肩绕开保险杠固定座，避免直接截宽把
        # 井底外排顶点挤在同一条线上。越过起点后余宽始终为正。
        for rim,max_width in [(top,.830),(floor,.814)]:
            half=max_width+.10*np.maximum(0,4.05-rim[:,0])
            q=np.maximum(0.,abs(rim[:,1])-half+.012)
            rim[:,1]-=np.sign(rim[:,1])*q*q/(q+.012)
    if k in ('ae86','nsx'):
        # 内侧绕过水箱横梁或前行李厢侧衬，仍留出升灯两侧的安装间隙。
        inside=.349 if k=='ae86' else .440
        for rim in (top,floor):
            q=np.maximum(0.,inside+.012-abs(rim[:,1]))
            rim[:,1]+=np.sign(rim[:,1])*q*q/(q+.012)
        if k=='nsx':
            # 顶边下放让开固定止口，后侧井底顺轮罩上提。
            top[:,2]-=.012
            floor[:,2]+=.035*np.clip(1.-(floor[:,0]-floor[:,0].min())/.085,0.,1.)**2
    if k not in WELL_PROFILE:
        return [top,floor]
    sections=[]
    for t,back in WELL_PROFILE[k]:
        rim=(1.-t)*top+t*floor
        # 铰轴一侧固定。沿车长从后向前逐渐加大退距，井底与最后一圈共边。
        x=rim[:,0]
        span=np.ptp(x)
        if 1.3*back*.001>=span:
            raise ValueError(k+' 灯井纵向空间不足')
        x-=back*.001*((x-x.min())/span)**1.3
        sections.append(rim)
    return sections

def rotation(theta):
    c,s=np.cos(theta),np.sin(theta)
    return np.array([[c,0,-s],[0.,1.,0.],[s,0,c]])

def attach(c,emit,V,N,F):
    k=c.k
    opt=POP[k]
    a=np.radians(opt['a'])
    y0,y1,margin,under=BAY[k]
    u,inv=np.unique(F,return_inverse=True)
    f=inv.reshape(-1,3)
    p,n=V[u],N[u]
    left=p[p[:,1]>0]
    hx=left[:,0].min()-(.043 if k=='f40' else .028)
    hz=left[:,2].max()+.011
    # 这是等效四连杆的瞬时中心，实体转轴在灯盖下。
    pivot=np.array([hx,0.,hz])
    up=rotation(a)
    # 取实物盖板下表面，在灯箱开启坐标系采样。无需重新投影视图。
    inside=safe_shift(p,n,f,-n*.006)
    emit('PopUp','CarBlack',inside,-n,np.zeros((len(p),2)),f[:,::-1])
    closed=inside[p[:,1]>0]
    opened=(closed-pivot)@up.T+pivot
    h=LinearNDInterpolator(opened[:,:2],opened[:,2])
    closest=NearestNDInterpolator(opened[:,:2],opened[:,2])
    def ceiling(x,y):
        z=h(x,y)
        return np.where(np.isfinite(z),z,closest(x,y))-.0006
    b=boundary(f,len(p))
    P,Q=p[b].transpose(1,0,2)
    def bounds(y):
        hit=(P[:,1]<y)!=(Q[:,1]<y)
        q,r=P[hit],Q[hit]
        t=(y-q[:,1])/(r[:,1]-q[:,1])
        points=q+(r-q)*t[:,None]
        return points[:,0].min(),points[:,0].max(),points[points[:,0].argmax(),2]
    yy=np.linspace(y0,y1,25)
    lo,hi,lip=np.array([bounds(y) for y in yy]).T
    xf=hi.min()-margin
    zc=ceiling(xf,yy)
    zt=min(zc)-.004
    zb=np.median(lip)-under
    face=PAINT if opt['side'] else TRIM
    material='CarBody' if opt['side'] else 'CarPart'
    bx=[]
    # 厚 2.8 mm 的侧颊沿盖板逐渐收束，下端包覆反光碗。
    near=max(lo)+.039
    for y,sgn in [(y0,1),(y1,-1)]:
        x=np.linspace(xf,near,25)
        z=ceiling(x,y)
        bottom=np.minimum(z-.005,zb+.012+.80*np.maximum(xf-x-.075,0.))
        # 侧板在铰链侧按反旋后的实际 X 界限斜切，保证收起时不进入后侧井壁。
        end=hz+(bounds(y)[0]+.012-hx-np.cos(a)*(x-hx))/np.sin(a)
        bottom=np.minimum(z-.004,np.maximum(bottom,end))
        prof=[[(xx,y,zz),(xx,y,bb),(xx,y+sgn*.0028,bb),(xx,y+sgn*.0028,zz)] for xx,zz,bb in zip(x,z,bottom)]
        bx.append(loft(prof,face,0.,material,cap=True,avg=False))
    bx.append(loft([[(xf,y,z),(xf,y,zt-.002),(xf-.003,y,zt-.002),(xf-.003,y,z)] for y,z in zip(yy,zc)],
                   face,0.,material,cap=True,avg=False))
    # 圆角框开洞。独立曲面透镜、反光杯和灯泡由各车的分腔表给出。
    lamp=dict(opt['lamp'])
    lamp['w']=min(lamp['w'],y1-y0-.027)
    lamp['h']=min(lamp['h'],zt-zb-.027)
    if lamp['h']<.05:raise ValueError((k,'灯箱开孔高度不足',lamp))
    ym=(y0+y1)*.5
    zm=zt-lamp['h']*.5-.013
    inner=rr(lamp['w']+.015,lamp['h']+.015,lamp['rc']+.007)+[ym,zm]
    origin=np.array([ym,(zb+zt)*.5])
    direction=inner-origin
    scale=np.min((np.array([y1-y0,zt-zb])*.5)/np.maximum(abs(direction),1e-9),1)
    outer=origin+direction*scale[:,None]
    bx.append(rloft([(xf,outer),(xf,inner),(xf-.011,inner)],material,face,0.,np.zeros(3)))
    bx.extend(rlamp(np.array([xf-.005,ym,zm]),**lamp))
    bx.append(loft([[(xf-.077,y,zb+.035),(xf-.074,y,zb+.035),(xf-.074,y,zt),(xf-.077,y,zt)] for y in [y0+.002,y1-.002]],
                   TRIM,.0,cap=True,avg=False))
    def pair(host,piece):
        emit(host,*piece)
        emit(host,*mirror(piece))
    low=[]
    for part in bx:
        piece=transformed(part,up.T,pivot-up.T@pivot)
        low.append(piece[1])
        pair('PopUp',piece)
    # 灯井的后端爬升至转轴处，前方按箱体收起的实际包络下沉，避开轮罩及常亮灯腔。
    # F40 的井与跳灯座随整体前罩翻起，其它车的井固定在前围。
    body='Hood' if k=='f40' else 'Floor'
    v=np.vstack(low)
    low_z=np.min(v[:,2])-.021
    floor=p.copy()
    rise=np.maximum(0.,np.min(v[v[:,2]<low_z+.055,0])-.011-p[:,0])
    floor[:,2]=np.minimum(p[:,2]-.048,low_z+.90*rise)
    top=p.copy();top[:,2]-=.028
    # 灯井侧壁压在供灯板装配的开口内侧。
    mid=np.array([(left[:,0].min()+left[:,0].max())*.5,(y0+y1)*.5])
    direction=np.c_[mid[0]-p[:,0],np.sign(p[:,1])*mid[1]-p[:,1],p[:,2]*0]
    direction/=np.maximum(1e-6,np.linalg.norm(direction,axis=1,keepdims=True))
    top-=.003*direction
    floor-=.004*direction
    sections=well_sections(k,top,floor)
    up_normal=np.tile([0.,0.,1.],(len(p),1))
    if k in WELL_PROFILE:
        import decim
        # 锁住井底与侧壁共边。将左右井分开输出，防止分段单独重采样造成裂缝。
        lock=np.zeros(len(p),np.uint8)
        lock[b]=1
        base=sections[-1]
        f,_=decim.run(base,up_normal,f,tol=.0004,lam=.012,ang=25.,lock=lock)
        for sign in (-1,1):
            edge=b[p[b[:,0],1]*sign>0.]
            for a0,a1 in zip(sections,sections[1:]):
                strip(emit,body,'CarBlack',edge,a0,a1,direction,direction,rev=True)
        emit(body,'CarBlack',base,up_normal,np.zeros((len(p),2)),f)
    else:
        strip(emit,body,'CarBlack',b,top,floor,direction,direction,rev=True)
        emit(body,'CarBlack',floor,up_normal,np.zeros((len(p),2)),f)
    print(k,'灯盒 mm',np.round(np.array([lamp['w'],lamp['h'],xf,zb,zt,low_z])*1000).astype(int))
    return float(hx),float(hz),float(opt['a'])
