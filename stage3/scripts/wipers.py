"""由风挡实物边缘定位雨刮底座、摆臂、卡扣、刮片骨架和胶刃。交付为停车姿态。"""
import numpy as np
from coach_shapes import RUBBER,TRIM,STEEL,loft,can
from panel_mesh import norm

# 根部横向位置，刮片两头位置，刃口至风挡底边的距离 (mm)。
# 两副对置刮片的工作区错开。后刮按对应车的后视参考取舍。
PAIR=[(-42,-563,-18,51,79),(523,24,571,93,67)]
RHD=[(-a,-b,-c,h,j) for a,b,c,h,j in PAIR]
CONFIG={
    'v60': [(-55,-566,-20,52,82),(529,20,595,92,70)],
    'e46gtr': [(-40,-545,-11,51,75),(491,28,539,89,62)],
    'f40': [(2,-57,600,77,107)],
    'p993': [(42,530,23,83,61),(-456,-8,-521,67,52)],
    'ae86': [(-a,-b,-c,h,j) for a,b,c,h,j in [(-28,-491,-12,59,77),(464,27,500,90,65)]],
    'r34':RHD,'r35':RHD,'supra':RHD,'evo9':RHD,'nsx':RHD,'fd3s':RHD,
}
REAR={'v60':(0,-19,-441,58,78),'golf2':(8,-56,-460,47,73),'ae86':(0,28,420,61,73),'r34':(5,-39,-466,57,81)}

def lane(p,n,f,front):
    """用局部三角形重心坐标取落点。以 y 为站位，上下边距沿真实玻璃测量。
    俯视内缩在接近直立的后窗上误差很大，取同一横截面上的实际弧长。
    """
    edges=np.unique(np.sort(np.vstack([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]),1),axis=0)
    a,b=edges.T
    def point(y,s):
        mask=(p[a,1]>y)!=(p[b,1]>y)
        u,v=a[mask],b[mask]
        q=(y-p[u,1])/(p[v,1]-p[u,1])
        pos=p[u]+(p[v]-p[u])*q[:,None]
        normals=n[u]+(n[v]-n[u])*q[:,None]
        if len(pos)<2:raise ValueError('刮片横向位置超出玻璃宽度')
        # 风挡下沿在前端，后风挡下沿在后端。按端点连线上的投影排序。
        proj=pos[:,2]+pos[:,0]*(-1 if front else 1)
        order=np.argsort(proj)
        pos=pos[order];normals=normals[order]
        ds=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(pos,axis=0),axis=1))]
        if s>ds[-1]-.014:raise ValueError(('刮片越过玻璃上缘',s,ds[-1]))
        i=np.searchsorted(ds,s,'right')
        t=np.clip((s-ds[i-1])/max(ds[i]-ds[i-1],1.e-8),0,1)
        return (1-t)*pos[i-1]+t*pos[i],norm((1-t)*normals[i-1]+t*normals[i])
    return point

def pair(c,emit,part,p,n,f):
    front=part=='Glass'
    if not front and c.k not in REAR:return
    design=c.coach if c.k=='v60' else c.design
    specs=design.setdefault('wipers',{'front':CONFIG.get(c.k,PAIR),'rear':[REAR[c.k]] if c.k in REAR else []})
    point=lane(p,n,f,front)
    def add(piece):emit('WiperF' if front else 'WiperR',*piece)
    for spec in specs['front' if front else 'rear']:
        y0,a,b,d0,d1=np.asarray(spec,float)*.001
        # 胶刃、钢片和外壳沿同一条风挡曲线放样；末端逐渐收薄。
        span=np.linspace(0,1,31)
        path=np.array([point(a+(b-a)*t,(1-t)*d0+t*d1-.011*np.sin(np.pi*t)) for t in span])
        x,h=path.transpose(1,0,2)
        tangent=norm(np.gradient(x,axis=0))
        s=norm(np.cross(tangent,h))
        def section(q,v,u,profile,paint,metal):
            rings=np.array([q+v*w+u*t for w,t in profile]).transpose(1,0,2)
            add(loft(rings,paint,metal,cap=True,avg=False))
        section(x,s,h,[(-.001,-.0006),(.001,-.0006),(.0028,.0055),(-.0028,.0055)],RUBBER,.02)
        z=h*(.74+.26*np.sin(span*np.pi))[:,None]
        section(x,s,z,[(-.005,.0046),(.006,.0046),(.006,.009),(.000,.014),(-.004,.012)],TRIM,.2)
        # 轴套埋入窗台，摆臂沿风挡收拢，通过卡扣压住钢片。
        mount,normal=point(y0,.012)
        add(can(mount,normal,[(-.009,.014),(.004,.0155),(.014,.012),(.018,.009)],RUBBER,.12,n=12))
        add(can(mount,normal,[(.017,.0065),(.022,.006)],STEEL,.43,n=8))
        yt=.5*(a+b)
        mid=.5*(d0+d1)-.011
        q=np.linspace(0,1,17)
        route=np.array([point(y0+t*(yt-y0),.012+(mid-.012)*t**1.65) for t in q])
        u,g=route.transpose(1,0,2)
        u+=g*(.013+.010*np.sin(q*np.pi)+.004*q)[:,None]
        side=norm(np.cross(np.gradient(u,axis=0),g))*(1.-q*.52)[:,None]
        section(u,side,g,[(-.009,-.0035),(.009,-.0035),(.009,.001),(.006,.0035),(-.007,.0035)],TRIM,.35)
        k0=15
        hold=x[k0-1:k0+2]
        section(hold,s[k0-1:k0+2],h[k0-1:k0+2],[(-.008,.007),(.008,.007),(.008,.020),(.005,.022),(-.008,.021)],TRIM,.27)
