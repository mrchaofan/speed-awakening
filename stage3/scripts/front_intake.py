"""前脸灰模。用同一条连续导线构造母面的孔、嵌件外圈、压入式壳、栅条的安装点。
坐标 X 车头，Y 左，Z 上。轮廓站位按标定正视图手工定义，入口的纵深由车身求交。
"""
from copy import deepcopy
import numpy as np
import shapely
from scipy.interpolate import CubicSpline
from coach_shapes import loft, mesh, mirror, STEEL, SILVER, TRIM, RUBBER, PAINT
from lamps import rr
from shell import sst

BRIGHT=(.69,.715,.742,.184)
FIN=(.017,.020,.024,.275)
INNER=(.018,.020,.022,.53)
# E46 参考正面每米约 225 像素。以左件从靠近车标的一侧绕外角一周。
# 内框轮廓按内缘独立控制，外侧斜边宽，靠双肾之间的窄边略薄。
KIDNEY=dict(name='Grille',pair=True,mount='Hood',style='kidney',count=9,
    outline=[[10,611],[12,570],[23,534],[49,521],[123,518],[199,520],
             [243,529],[270,550],[288,587],[300,632],[294,662],[270,678],
             [212,684],[145,685],[73,684],[32,677],[15,656]],
    inner=[[23,610],[25,573],[33,546],[55,536],[125,534],[194,536],
           [232,544],[250,562],[263,594],[273,628],[267,648],[247,659],
           [207,665],[145,666],[78,665],[46,659],[28,644]])
from intake_shapes import DESIGNS as DRAWINGS
DESIGNS=deepcopy(DRAWINGS)
DESIGNS['e46gtr'].insert(0,KIDNEY)

def periodic(p,count=104):
    p=np.array(p,dtype=float)*.001
    p=np.vstack([p,p[0]])
    d=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    return CubicSpline(d/d[-1],p,bc_type='periodic')(np.arange(count)/count)

def depth(c,y,z):
    """在第一层朝前外表面求交。对称的格栅座不穿过前舱。"""
    y,z=np.broadcast_arrays(y,z)
    shape=y.shape
    y,z=y.ravel(),z.ravel()
    lo=np.full(len(y),c.L-.605);hi=np.full(len(y),c.L+.054)
    for i in range(21):
        mid=.5*(lo+hi)
        inside=c.f(mid,y,z)<0.
        lo=np.where(inside,mid,lo);hi=np.where(inside,hi,mid)
    return (.5*(lo+hi)).reshape(shape)

def skin(c,q,projection=0.):
    y,z=np.moveaxis(q,-1,0)
    return np.stack([depth(c,y,z)+projection,y,z],axis=-1)

def unit(a):
    return a/np.maximum(np.linalg.norm(a,axis=-1,keepdims=True),1e-12)

def ring(c,stations,rgb,metal=.12,material='CarPart'):
    """闭合截面在周界扫掠。使用实心截面，外翻边、圆鼻和内壁没有开边。"""
    q=np.stack([r for r,h in stations],axis=1)
    p=skin(c,q,np.array([h for r,h in stations])*.001)
    return closed_ring(p,rgb,metal,material)

def closed_ring(p,rgb,metal=.12,material='CarPart'):
    m,n=p.shape[:2]
    i=(np.arange(m)[:,None]*n+np.arange(n)).ravel()
    j=i+1-(i%n==n-1)*n
    f=np.r_[np.c_[i,j,(j+n)%(m*n)],np.c_[i,(j+n)%(m*n),(i+n)%(m*n)]]
    v=p.reshape(-1,3)
    t=v[f]-v.mean(0)
    if np.sum(np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])))<0:f=f[:,::-1]
    return mesh(v,f,rgb,metal,material)

def ends(q,normal,value):
    """在同一条曲线求每根叶片的两个端点。可处理向外倾斜的叶片。"""
    p=np.roll(q,-1,axis=0)
    a=(q*normal).sum(1)-value
    b=(p*normal).sum(1)-value
    use=(a<=0)!=(b<=0)
    if not use.any():return None
    t=a[use]/(a[use]-b[use])
    edge=q[use]+(p-q)[use]*t[:,None]
    if len(edge)!=2:return None
    return edge

def kidney(c,port):
    """两级亮框、密封唇、嵌入机盖的后壳、九片有翼型截面的竖栅。"""
    R=port.section
    yield ring(c,[(R(-.092),-2.0),(R(-.094),.25),(R(-.060),1.45),
                  (R(.045),1.68),(R(.16),.28),(R(.16),-2.)],RUBBER,0.)
    yield ring(c,[(R(.115),-2.5),(R(.01),.85),(R(.0),2.4),(R(.045),4.35),
                  (R(.14),5.65),(R(.44),7.35),(R(.71),7.5),(R(.892),6.1),
                  (R(.983),4.),(R(1.),1.),(R(1.),-5.5),(R(.87),-7.5),
                  (R(.69),-7.5),(R(.64),-.30)],BRIGHT,.93)
    yield ring(c,[(R(.92),-6.),(R(1.045),-4.7),(R(1.135),-6.7),
                  (R(1.16),-26.),(R(1.23),-36.),(R(1.23),-43.),
                  (R(.52),-43.),(R(.49),-31.),(R(.55),-10.)],INNER,.085)
    # 各条相对机盖面后移，沿纵剖面内弯，首尾均咬入壳体。叶片并非黑色线条。
    throat=R(1.13)
    count=int(port.spec['count'])
    y0,y1=throat[:,0].min(),throat[:,0].max()
    stations=[]
    for j in range(count):
        t=(j+1.)/(count+1.)
        y=y0+t*(y1-y0)
        slope=.008+.078*t
        ab=ends(throat,[1.,-slope],y-.603*slope)
        if ab is None:raise ValueError('缺少栅条装配端点')
        ab=ab[np.argsort(ab[:,1])]
        direction=unit(ab[1]-ab[0])
        stations.append(np.linspace(ab[0]-.0045*direction,ab[1]+.0045*direction,11))
    grid=np.asarray(stations)
    face=skin(c,grid,-.009-.0033*np.sin(np.linspace(0,np.pi,11)))
    section=np.array([[.0,-.8],[-.48,-2.07],[-1.75,-2.97],[-5.4,-3.00],
                      [-21.,-2.25],[-25.1,-1.1],[-25.6,.94],[-22.,2.18],
                      [-6.,3.02],[-1.87,2.96],[-.55,2.17],[.0,.76]])
    for blade in face:
        yield loft(blade[:,None,:]+.001*np.c_[section,np.zeros(len(section))],FIN,.38,cap=True)
    # 两条连筋位于叶片背面，透过缝隙可以看到后方真正的散热器。
    for z in (.566,.631):
        ab=ends(R(1.15),[0.,1.],z)
        strip=np.linspace(ab[0],ab[1],17)
        p=skin(c,strip,-.034)
        yield loft(p[:,None,:]+np.array([[.003,0.,-.002],[.003,0.,.002],[-.003,0.,.002],[-.003,0.,-.002]]),INNER,.0,cap=True)

class Mouth:
    def __init__(self,spec):
        self.spec=spec
        self.name=spec['name']
        self.pair=spec.get('pair',False)
        if 'poly' in spec:
            from intake_mesh import outline
            self.outline,self.inner=outline(spec)
        else:
            self.outline=periodic(spec['outline'])
            self.inner=periodic(spec['inner'])
        self.hole=self.section(.35 if spec['style']=='kidney' else .18)
        self.shape=shapely.Polygon(self.hole)
        if not self.shape.is_valid:raise ValueError(self.name+' 孔形自交')
        shapely.prepare(self.shape)
    def section(self,t):
        return self.outline+t*(self.inner-self.outline)
    def cut(self,y,z):
        return shapely.contains_xy(self.shape,np.abs(y) if self.pair else y,z)
    def make(self,c,emit):
        if self.spec['style']=='kidney':
            parts=kidney(c,self)
        else:
            from intake_mesh import finish
            parts=finish(c,self)
        for item in parts:
            if self.pair:
                emit(self.name+'L',*item)
                emit(self.name+'R',*mirror(item))
            else:emit(self.name,*item)

def ports(c):
    if c.k not in DESIGNS:return []
    design=c.coach if c.k=='v60' else c.design
    specs=design.setdefault('front_intakes',[])
    for s in DESIGNS[c.k]:
        if s['name'] not in [old['name'] for old in specs]:specs.append(deepcopy(s))
    return [Mouth(spec) for spec in specs]

def parent(k,name):
    for s in DESIGNS.get(k,[]):
        if name in ([s['name']+'L',s['name']+'R'] if s.get('pair') else [s['name']]):return s['mount']
    return None
