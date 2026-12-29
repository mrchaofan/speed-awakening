"""尾管是可卸的末端总成。位置依后视图与本车下围落位，未还原消声器前的内部管路。
外径、中心高度、横向中心和后缘位置以毫米为单位。X 从车尾向车头。
"""
import numpy as np
from coach_shapes import loft,can,mesh,TRIM,STEEL,SILVER
from panel_mesh import norm

# 直径，中心离地高，[(Y, X)]。不对称配置按本项目各车辅助后视图。
SPECS={
    'e46gtr': (88,178,[(310,-21),(-310,-21)]),
    'r35': (106,282,[(736,98),(595,37),(-595,37),(-736,98)]),
    'p406': (79,277,[(508,72)]),
    'e30m3': (65,252,[(-450,56),(-531,57)]),
    'golf2': (63,237,[(462,91)]),
    'santana': (57,295,[(450,90)]),
    'ae86': (66,276,[(-461,91)]),
    'r34': (116,206,[(-497,14)]),
    'supra': (115,239,[(-534,20)]),
    'evo9': (118,260,[(535,5)]),
    'f40': (76,265,[(88,-19),(0,-19),(-88,-19)]),
    'nsx': (92,231,[(560,52),(-560,52)]),
    'fd3s': (92,241,[(579,44),(467,39)]),
    'p993': (77,198,[(550,116),(-550,116)]),
}

def locations(c):
    if c.k not in SPECS:return []
    diameter,height,points=c.design.setdefault('exhaust',SPECS[c.k])
    return [(x*.001,y*.001,height*.001,diameter*.0005) for y,x in points]

def nozzle(x,y,z,r):
    """薄壁卷边、双层隔热套、缩口和内部暗管。沿车长的同一截面放样。"""
    ring=np.linspace(0.,2.*np.pi,41)
    radial=np.stack([np.zeros_like(ring),np.cos(ring),np.sin(ring)],1)
    def lathe(shape,col,metal,inward=False):
        rings=[np.array([x+delta,y,z])+radial*(r*scale) for delta,scale in shape]
        # 沿长度方向不封口，内管在靠车内的一端压暗并封住视线。
        q=loft(rings,col,metal,loop=False,normal=[0,0,0])
        m,v,n,u,f,color=q
        side=np.sum(n[:,1:]*(v[:,1:]-[y,z]))
        if (side<0)!=inward:f=f[:,::-1];n=-n
        # 旋转体沿圆周统一径向分量，闭环处没有法线接缝。
        p=np.array(shape)
        a,b=np.gradient(p*np.array([1.,r]),axis=0).T
        nn=norm((a[:,None,None]*radial-b[:,None,None]*np.array([1,0,0])).reshape(-1,3))
        return m,v,(-nn if inward else nn),u,f,color
    yield lathe([(.0,.88),(.004,.857),(.035,.846),(.098,.818),(.149,.62)],(.013,.014,.015,.71),.17,True)
    yield lathe([(.0002,.881),(-.002,.91),(-.0022,.96),(.000,.998),(.004,1.0),(.013,.997)],SILVER,.93)
    yield lathe([(.012,.997),(.023,.997),(.106,.98),(.134,.96),(.16,.79),(.188,.75)],STEEL,.76)
    yield lathe([(.066,.991),(.068,1.026),(.078,1.026),(.081,.991)],STEEL,.54)
    yield can([x+.15,y,z],[1.,0.,0.],[(-.003,.67*r),(.008,.68*r)],(.005,.006,.007,.87),.02,n=24)
    # 包装范围止于尾段安装法兰。
    yield can([x+.186,y,z],[1.,0.,0.],[(-.006,.75*r),(.002,.89*r),(.010,.90*r)],TRIM,.57,n=22)

def trim(item,bore,turn,adjacent=None):
    """在后围、隔热板和底板上共用同一个管心扫掠限界。
    只沿会碰到管壁的边局部细分。保留外板的材质坐标和原表面法线。
    """
    from relief import split
    from paint_breaks import distribute
    m,v,n,u,f,color=item
    x,y,z,r=bore
    reach=x+.203
    hole=r+.006
    # 相邻双管共用一个长圆孔。单独裁两次会留下过窄的桥，并在第一次的翻边上再次切孔。
    y0=y1=y
    if adjacent is not None:
        y0,y1=sorted((y,adjacent[1]))
        reach=max(reach,adjacent[0]+.203)
    def offset(vy):
        return vy-np.clip(vy,y0,y1)
    def clearance(q):
        return np.maximum(q[...,0]-reach,np.hypot(offset(q[...,1]),q[...,2]-z)-hole)
    if v[:,0].min()>reach or np.any(np.max(v[:,1:],axis=0)<[y0-hole,z-hole]) or np.any(np.min(v[:,1:],axis=0)>[y1+hole,z+hole]):
        return [item]
    P=np.c_[v,u,color].astype(float)
    for _ in range(9):
        t=P[f,:3]
        lo,hi=t.min(1),t.max(1)
        dyz=np.maximum(np.maximum(lo[:,1:]-[y1,z],[y0,z]-hi[:,1:]),0.)
        touch=(lo[:,0]<=reach)&(np.sum(dyz**2,1)<hole**2)
        if not touch.any():return [item]
        d=clearance(P)
        # 低曲率区只沿孔边加密。超过端面则沿轴向一并处理。
        span=np.linalg.norm((hi-lo)[:,1:],axis=1)
        refine=touch&(d[f].max(1)>0)&((span>.011)|((hi[:,0]>reach)&(hi[:,0]-lo[:,0]>.018)))
        if not refine.any():break
        P,n,f=split(P,n,f,refine)
    d=clearance(P)
    if d.min()>=0:return [item]
    if d.max()<=0:return []
    v,u,color=P[:,:3],P[:,3:5],P[:,5:]
    if not (d[f]>=0).any():return []
    cut=distribute((m,v,n,u,f,color),d,TRIM)
    out=[cut[0]]
    if turn and len(cut)>1:
        # 孔口可见的车漆和黑色外板有短回折。回折距离在管侧间隙以内。
        m,v,n,u,f,color=cut[0]
        h=np.hypot(offset(v[:,1]),v[:,2]-z)
        on=(abs(h-hole)<.0013)&(v[:,0]<reach-.003)
        edges=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]])
        subset=edges[on[edges].all(1)]
        if len(subset):
            _,a,k=np.unique(np.sort(subset,axis=1),axis=0,return_index=True,return_counts=True)
            subset=subset[a[k==1]]
            if len(subset):
                q=v[subset].reshape(-1,3)
                delta=norm(np.c_[q[:,0]*0,offset(q[:,1]),q[:,2]-z])
                back=q-.0024*delta+[.014,0.,0.]
                i=np.arange(0,len(q),2)
                j=i+len(q)
                out.append(mesh(np.vstack([q,back]),np.r_[np.c_[i+1,i,j],np.c_[i+1,j,j+1]],TRIM,.15))
    return out

def install(c,parts,emit):
    bores=locations(c)
    paired=c.k=='e30m3' and len(bores)==2
    for b in bores[:1] if paired else bores:
        for name in ('BumperR','Floor','Body','Interior'):
            pieces=[]
            for item in parts[name]:pieces.extend(trim(item,b,name=='BumperR' and item[0] in ('CarBody','CarPart'),bores[1] if paired else None))
            parts[name]=pieces
    for b in bores:
        for item in nozzle(*b):emit('Exhaust',*item)
