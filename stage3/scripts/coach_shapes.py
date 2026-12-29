"""车身附件的扫掠与截面放样。车坐标，单位 m。返回可统一合批的 (材质, V, N, UV, F, C)。"""
import numpy as np
from panel_mesh import norm
from lamps import rr
from scipy.interpolate import CubicSpline

RUBBER=(.014,.016,.019,.68)
TRIM=(.031,.034,.040,.47)
SILVER=(.43,.46,.49,.27)
STEEL=(.19,.21,.235,.35)
FABRIC=(.052,.053,.059,.79)
PAINT=(1.,1.,1.,1.)

def mesh(v,f,col=TRIM,metal=0.,mat='CarPart',avg=True):
    v=np.asarray(v,float)
    f=np.asarray(f,int)
    p=v[f]
    raw=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
    keep=np.linalg.norm(raw,axis=1)>2.2e-11
    f,raw=f[keep],raw[keep]
    if avg:
        n=np.zeros_like(v)
        # 转角不因一个三角形远长于另一个而倒向相反一面。
        # 每个三角面提供相同量级的单位法线，压棱另分截面。
        unit=norm(raw)
        for j in f.T:np.add.at(n,j,unit)
        n=norm(n)
    else:
        v=v[f.ravel()]; n=np.repeat(norm(raw),3,axis=0)
        f=np.arange(len(v)).reshape(-1,3)
    return mat,v,n,np.tile([metal,0],(len(v),1)),f,np.tile(col,(len(v),1))

def loft(rings,col=TRIM,metal=0.,mat='CarPart',*,loop=True,cap=False,normal=None,avg=True,cap_axis=None):
    """截面沿导轨生成皮面。圆周闭合时默认向外，开截面需注明目标正面方向。
    cap 适用于凸的头尾截面，盖面自己的硬边法线独立于周边。"""
    rings=np.array(rings,float)
    m,n,_=rings.shape
    v=rings.reshape(-1,3)
    i=(np.arange(m-1)[:,None]*n+np.arange(n if loop else n-1)).ravel()
    j=i+1-(i%n==n-1)*n
    f=np.r_[np.c_[i,j,j+n],np.c_[i,j+n,i+n]]
    p=v[f];d=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
    if normal is None:
        mid=rings.mean(1)
        score=np.sum(d*(p.mean(1)-mid[f//n].mean(1)))
    else:score=np.sum(d*normal)
    sign=-1 if score<0 else 1
    out=mesh(v,f[:,::sign],col,metal,mat,avg)
    if not cap:return out
    mat,v,nn,u,f,cc=out
    i=np.arange(n)
    for a,b in ((0,1),(-1,-2)):
        q=rings[a]
        fc=np.c_[np.full(n,n),i,(i+1)%n]
        s=np.sum(np.cross(q-q.mean(0),np.roll(q,-1,axis=0)-q.mean(0)),0)
        # 带回折的冲压边在最后一段走向相反，封口朝向由整体挤出方向确定。
        axis=q.mean(0)-rings[b].mean(0) if cap_axis is None else np.asarray(cap_axis)*(-1 if a==0 else 1)
        if np.dot(s,axis)<0:fc=fc[:,::-1]
        _,vq,nq,uq,fq,cq=mesh(np.vstack([q,q.mean(0)]),fc,col,metal,mat)
        f=np.r_[f,fq+len(v)]
        v=np.r_[v,vq];nn=np.r_[nn,nq];u=np.r_[u,uq];cc=np.r_[cc,cq]
    return mat,v,nn,u,f,cc

def spline(points,num=16):
    a=np.array(points,float)
    t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
    return CubicSpline(t,a,bc_type='natural')(np.linspace(0,t[-1],num))

def sweep(points,radii,col=STEEL,metal=.55,n=10,mat='CarPart',cap=False):
    """最小扭转标架的圆管。直径可依弧长渐变，用于排管、线束、加强杆、盘簧。"""
    p=np.array(points,float)
    tangent=norm(np.gradient(p,axis=0)); q=tangent[0]
    u=np.cross(q,np.eye(3)[np.argmin(abs(q))])
    U=[]
    for d in tangent:
        u=norm(u-d*np.dot(d,u))
        U.append(u)
    a=2*np.pi*np.arange(n)/n
    u=np.array(U); v=np.cross(tangent,u)
    radius=np.broadcast_to(np.asarray(radii),(len(p),))
    if len(p)>2:
        # 内弧半径小于管径时不能继续等径扫掠。按曲率收束导管。
        ab=np.linalg.norm(np.diff(p,axis=0),axis=1)
        turn=np.linalg.norm(np.diff(tangent,axis=0),axis=1)
        lim=.78*ab/np.maximum(1e-8,turn)
        radius=np.minimum(radius,np.minimum(np.r_[lim[0],lim],np.r_[lim,lim[-1]]))
    rings=p[:,None]+radius[:,None,None]*(u[:,None]*np.cos(a)[None,:,None]+v[:,None]*np.sin(a)[None,:,None])
    return loft(rings,col,metal,mat,cap=cap)

def can(centre,axis,profile,col=STEEL,metal=.6,n=18,mat='CarPart',cap=True):
    """沿给定轴线旋转若干组 (距基准平面, 半径)。环截面应按一侧至另一侧排序。"""
    d=norm(np.asarray(axis,float))
    u=norm(np.cross(d,np.eye(3)[np.argmin(abs(d))]))
    v=np.cross(d,u)
    a=2*np.pi*np.arange(n)/n
    radial=np.cos(a)[:,None]*u+np.sin(a)[:,None]*v
    return loft([centre+t*d+r*radial for t,r in profile],col,metal,mat,cap=cap)

def casting(c,size,rc=.012,col=TRIM,metal=.08,mat='CarPart',bevel=None,n=4):
    """由多层圆角截面组成的铸件，尺寸为全长、全宽、全高。"""
    x,y,z=size
    r=min(rc,.49*x,.49*y)
    e=min(.65*r,.38*z,.006) if bevel is None else min(bevel,r*.9,z*.38)
    p=rr(x,y,r,n)
    corner=np.array([[u,v] for u,v in [(1,1),(-1,1),(-1,-1),(1,-1)]])*.5*[x-2*r,y-2*r]
    radial=(p-np.repeat(corner,n,axis=0))/r
    sections=[(-.50*z,e),(-.5*z+.27*e,.27*e),(-.5*z+e,0),(.5*z-e,0),(.5*z-.27*e,.27*e),(.5*z,e)]
    return loft([np.c_[p-d*radial,np.full(len(p),h)]+c for h,d in sections],col,metal,mat,cap=True)

def transformed(mesh,rotation=np.eye(3),t=(0,0,0)):
    m,v,n,u,f,c=mesh
    rot=lambda a:np.einsum('ij,kj->ki',rotation,a)
    return m,rot(v)+t,rot(n),u,f[:,::-1] if np.linalg.det(rotation)<0 else f,c

def mirror(piece):
    return transformed(piece,np.diag([1.,-1.,1.]))
