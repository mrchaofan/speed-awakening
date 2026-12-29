"""车辆的显示级别。原厂零件是唯一网格来源，公用同一套车轴、铰链、玻璃和灯具状态。
LOD0 可近看，LOD1 可开合，LOD2 用于关闭车门的车流。阈值是本项目的候选预算。
"""
import numpy as np
import decim, mesh_integrity

def subset(x,sel):
    m,v,n,u,f,c=x
    ii,j=np.unique(f[sel],return_inverse=True)
    return m,v[ii],n[ii],u[ii],j.reshape(-1,3),c[ii]

def tint(x):
    """把红/琥珀罩与无色罩按面分开，不能按第一顶点决定一整套组合灯。"""
    _,_,_,_,f,c=x
    return (c[f,0]-c[f,2]).mean(axis=1)>.2

def boundaries(rows):
    """同一实体的分色、外板和内返边可分属多个材质槽。找出真实共用的点。"""
    if len(rows)<2 or not any(x[0]=='CarBody' for x in rows):return [None]*len(rows)
    keys=[np.ascontiguousarray(np.rint(x[1]*1.e6),dtype='i4').view('V12').ravel() for x in rows]
    painted=np.concatenate([a for a,x in zip(keys,rows) if x[0]=='CarBody'])
    other=[a for a,x in zip(keys,rows) if x[0]!='CarBody']
    if not other:return [None]*len(rows)
    shared=np.intersect1d(painted,np.concatenate(other))
    return [np.isin(k,shared) for k in keys]

def simplify(name,x,level,lock=None):
    if not level:return x
    m,v,n,u,f,c=x
    body=m in ('CarBody','CarGlass')
    wheel=name.startswith(('Wheel','Caliper'))
    if level==1:
        tol=.00117 if body else .00162
        lam=.023 if body else .016
        angle=28. if body else 35.
    elif level==2:
        # 六视角量测中漆面法线比面积对降面更敏感，优先保留转角和曲率变化处。
        tol=.0019 if body else .0049
        lam=.031 if body else .009
        angle=30. if body else 50.
    else:raise ValueError('不支持这一档细节')
    if wheel:tol*=.78
    # 灯碗和发光带在缩小时仍需保持可见面积。车流的有色罩保留顶点发光属性。
    if m in ('CarLampH','CarLampT','CarLens'):
        tol*=.56
        angle=min(40.,angle)
    if name=='Interior':
        tol*=1.52
    if m=='CarPart' and name.startswith(('Body','Door','Bumper','Fender','Skirt')):
        # 黑色注塑保险杠、双色外板、黑顶和柱饰面与把手共用一个槽。
        # 对 paint_breaks 和 build_car 中的这些外饰配色单独收紧位置误差。
        coatings=[(.022,.024,.026,.45),(.017,.019,.024,.42),(.013,.015,.021,.195),
                  (.024,.026,.030,.36),(.015,.017,.022,.25)]
        skin=np.logical_or.reduce([np.all(np.abs(c-color)<2.e-5,axis=1) for color in coatings])
        if np.any(skin):
            tol=np.where(skin,.00115 if level==1 else .00180,tol)
            lam=.023
            angle=32.
    if m=='CarBody':
        # 投影 UV 在独立 GLB 中有多份同一顶点。先按几何焊回，再保留一套中性漆采样。
        # 近景版完整保留涂装 UV。简化版不承担定制贴花。
        x=(m,v,n,np.zeros_like(u),f,c)
    y=decim.piece(x,tol,lam,angle,lock=lock)
    return y if len(y[4]) else x

def reduce(groups,level):
    if not level:return groups
    out={}
    for name,items in groups.items():
        if level==2 and (name in ('Interior','Engine') or name.startswith('Caliper')):continue
        simplified=[simplify(name,x,level,lock) for x,lock in zip(items,boundaries(items))]
        y=mesh_integrity.finalize(simplified,name+'/LOD'+str(level))
        if not y:raise ValueError(name+' 缺少简化几何')
        out[name]=y
    return out

def traffic(items):
    """UE 车流使用不透明替代材质。彩色透镜和实际发光结构都保留。"""
    for x in items:
        m,v,n,u,f,c=x
        if m=='CarLens':
            sel=tint(x)
            if not np.any(sel):continue
            _,v,n,u,f,c=subset(x,sel)
            m='CarLensT'
        if m=='CarGlass':m='CarGlassT'
        yield m,v,n,u,f,c
