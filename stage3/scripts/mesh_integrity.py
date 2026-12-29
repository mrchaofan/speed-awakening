"""glTF 写出前的几何约束。外板拓扑和偏移验证在 panel_mesh 的共同母面阶段另做。"""
import numpy as np

def vectors(v,f):
    p=v[f]
    c=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
    size=np.linalg.norm(c,axis=1)
    return c/np.maximum(1.e-15,size[:,None]),size

def finish(mesh,tag):
    """处理回转极点、完全相同的三角及硬折角的逐角法线。保留实际绕序。
    硬折处若原来的顶点平均法线已落到另一侧，断开法线插值，使用该面真实几何法线。
    """
    m,v,n,u,f,c=mesh
    v,n,u,c=[np.asarray(x,dtype=np.float32) for x in (v,n,u,c)]
    f=np.asarray(f,dtype=np.int32)
    if not len(f):return None
    if v.ndim!=2 or v.shape[1]!=3 or v.shape!=n.shape or u.shape!=(len(v),2) or c.shape!=(len(v),4):
        raise ValueError(f'{tag} 属性维数不一致')
    if f.ndim!=2 or f.shape[1]!=3 or f.min()<0 or f.max()>=len(v):
        raise ValueError(f'{tag} 索引越界')
    for a in (v,n,u,c):
        if not np.isfinite(a).all():raise ValueError(f'{tag} 属性包含非有限值')
    fn,size=vectors(v.astype(float),f)
    t=v.astype(float)[f]
    # 短边不足 0.35 微米的窄三角换到引擎的厘米坐标后会塌缩，一并去掉
    keep=(size>2e-11)&(np.abs(t-np.roll(t,1,axis=1)).max(2).min(1)>3.5e-7)
    f=f[keep];fn=fn[keep]
    if not len(f):return None
    l=np.linalg.norm(n,axis=1)
    n=n/np.maximum(l[:,None],1.e-12)
    angle=(fn*n[f].mean(1)).sum(1)
    split=(angle<.10)|(l[f].min(1)<1.e-7)
    if np.any(split):
        # 不改变面位置与绕序。主外板不允许依赖这里修正翻面。
        j=f[split].ravel()
        f[split]=np.arange(len(v),len(v)+len(j)).reshape(-1,3)
        v=np.r_[v,v[j]];u=np.r_[u,u[j]];c=np.r_[c,c[j]]
        n=np.r_[n,np.repeat(fn[split].astype(np.float32),3,axis=0)]
    idx,remap=np.unique(f,return_inverse=True)
    return m,v[idx],n[idx],u[idx],remap.reshape(-1,3).astype(np.int32),c[idx]

def finalize(L,tag):
    """按实际 glTF 材质合并检查。位置先量化至 float32，只保留同材质同三顶点的首面。
    重面可能来自同一构件的两次收边，也可能跨子构件。不同材质的透镜和底座不相互删除。
    """
    out=[]
    for item in L:
        x=finish(item,tag+'/'+item[0])
        if x:out.append(x)
    for m in {x[0] for x in out}:
        ids=[i for i,x in enumerate(out) if x is not None and x[0]==m]
        xyz=np.concatenate([out[i][1][out[i][4]] for i in ids])
        # 先按 XYZ 三元组映射，再按三角形的位置集合去重，与硬边法线和顶点索引无关。
        xyz[xyz==0]=0.
        pts=np.ascontiguousarray(xyz).view('V12').ravel()
        ix=np.unique(pts,return_inverse=True)[1].reshape(-1,3).astype('i8')
        key=np.ascontiguousarray(np.sort(ix,axis=1)).view('V24').ravel()
        first=np.unique(key,return_index=True)[1]
        if len(first)==len(key):continue
        keep=np.zeros(len(key),bool); keep[first]=True
        start=0
        for i in ids:
            mat,v,n,u,f,c=out[i]
            take=keep[start:start+len(f)]
            start+=len(f)
            if not np.all(take):
                out[i]=finish((mat,v,n,u,f[take],c),tag+'/'+mat)
    return [x for x in out if x is not None]

def inspect(L):
    r=dict(tris=0,vertices=0,degenerate=0,invalid_normals=0,wrong_hemisphere=0,primitives=len(L))
    for m,v,n,u,f,c in L:
        for x in (v,n,u,f,c):
            if not np.isfinite(x).all():raise ValueError(m+' 存在非有限数')
        if np.min(f)<0 or np.max(f)>=len(v):raise IndexError(m)
        r['vertices']+=len(v);r['tris']+=len(f)
        nn,area=vectors(np.asarray(v,float),f)
        r['degenerate']+=int(np.sum(area<=1.e-11))
        r['invalid_normals']+=int(np.sum(np.abs(np.linalg.norm(n,axis=1)-1)>1.e-4))
        r['wrong_hemisphere']+=int(np.sum((nn*n[f].mean(1)).sum(1)<=0))
    return r
