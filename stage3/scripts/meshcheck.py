"""曲面源、共边离散和最终 GLB 外板检查。
构造时设置 CHK=1 和 SA_CHECK_DIR。只将可逐个对应的外蒙皮三角形纳入最终误差统计，
不混入卷边、灯具、饰条、内板、密封件与附件。面积覆盖率与未匹配数同时报告。
"""
import argparse,json,os
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import panel_mesh as pm
from panel_mesh import norm
from seamcheck import cuts,distribution,SHEETS,check as seams
import modelize,contact,surf,shell

def dot(x,y):return np.sum(x*y,axis=-1)
def length(v):return np.linalg.norm(v,axis=-1)
def angle(a,b):return np.rad2deg(np.arccos(np.clip(dot(norm(a),norm(b)),-1.,1.)))
def area(t):return .5*length(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]))

def source(k):
    file=Path('Models/Cars')/k/'surface.json'
    if k=='v60':
        from v60 import V60
        return V60(file)
    from build_car import master
    return master(k,file)

def topology(V,N,F,g):
    a,b,e=pm.pairs(V,F)
    i=g[a]==g[b]
    graph=coo_matrix((np.ones(i.sum()),(a[i],b[i])),(len(F),)*2)
    _,co=connected_components(graph,False)
    split={str(k):len(np.unique(co[g==k])) for k in np.unique(g)}
    edges=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]])
    u=np.sort(edges,1)
    occurrence=np.unique(u[:,0].astype(np.int64)*len(V)+u[:,1],return_counts=True)[1]
    tags=edges[:,0].astype(np.int64)*len(V)+edges[:,1]
    t=V[F]
    vec=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    return dict(components=split,triangles=len(F),vertices=len(V),nonmanifold_edges=int((occurrence>2).sum()),
        open_edges_including_apertures=int((occurrence==1).sum()),repeated_directed_edges=len(tags)-len(np.unique(tags)),
        inverted=int((dot(vec,N[F].mean(1))<=0.).sum()),area_m2=round(float(length(vec).sum()*.5),5))

def major(k,L,g):
    if k=='v60':
        import v60 as v
        base=[v.BODY,v.HOOD,v.FEND,v.DORF,v.DORR,v.TRNK,v.BUMF,v.BUMR,v.SKRT,v.FUEL]
    else:
        from build_car import DOR
        from panel_layout import FUEL
        base=[shell.ID[s] for s in ('door','fender','quarter','hood','skirt','bumper','trunk','roof')]+[DOR,FUEL]
    return np.isin(g,SHEETS)&np.isin(L,base)

def skin(V,N,F,g,sheet,insets,parts):
    """从实际导出文件提取可追溯的外板。先最近重心，之后逐角验证。
    双色漆、排气孔裁边等改变了三角形的地方剔除，并明确披露所占面积。"""
    P=np.zeros((len(F),3,3))
    normal=np.zeros_like(P)
    matched=np.zeros(len(F),bool)
    count={}
    for part in SHEETS:
        ix=np.flatnonzero((g==part)&sheet)
        if not len(ix):continue
        ids,points,*_=insets[part]
        goal=points[np.searchsorted(ids,F[ix])]
        mats=[(v[f],n[f]) for m,v,n,u,f,c in parts[part] if m in ('CarBody','CarPart')]
        tri,nn=[np.concatenate(x,axis=0) for x in zip(*mats)]
        dist,near=cKDTree(tri.mean(1)).query(goal.mean(1))
        order=np.argmin(length(goal[:,:,None]-tri[near,None]),axis=2)
        actual=tri[near[:,None],order]
        err=np.max(length(actual-goal),axis=1)
        valid=(dist<=2.e-6)&(err<=2.e-6)
        P[ix]=actual
        normal[ix]=nn[near[:,None],order]
        matched[ix]=valid
        ar=area(goal)
        count[part]=dict(expected=len(ix),matched=int(valid.sum()),area_pct=round(float(100*ar[valid].sum()/ar.sum()),4))
    ar=area(V[F])
    report=dict(panels=count,matched=int(matched.sum()),expected=int(sheet.sum()),
                area_pct=round(float(100*ar[matched].sum()/ar[sheet].sum()),4))
    if not np.all(matched[sheet]) and report['area_pct']<88.:raise ValueError('缓存可能过期，外板不足以匹配 GLB')
    return P,normal,matched,report

def surface_errors(c,p,n,rng,num,tree=None):
    """三角形内部面积加权采样。直接求隐式函数及其空间梯度，
    |f|/|∇f| 是局部法向距离的一阶估计，另用 BVH 求相对密采样母面的真实最近点距离。"""
    a=area(p)
    choose=rng.choice(len(p),num,p=a/a.sum())
    bc=rng.dirichlet(np.ones(3),num)[:,:,None]
    xyz=(bc*p[choose]).sum(1)
    shading=norm((bc*n[choose]).sum(1))
    value,grad=shell.grad(c.f,xyz,.0015)
    mind=abs(value)/np.maximum(length(grad),1.e-7)
    face=norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]))
    report=dict(samples=len(xyz),field_distance_mm=distribution(mind*1.e3),
                shading_angle_deg=distribution(angle(shading,grad)),
                face_angle_deg=distribution(angle(face[choose],grad)),
                worst_field_at_mm=np.round(xyz[mind.argmax()]*1.e3,3).tolist())
    if tree is not None:
        near,idx=tree.nearest(xyz)
        d=length(near-xyz)*1000.
        report.update(dense_distance_mm=distribution(d),worst_dense_at_mm=np.round(xyz[d.argmax()]*1.e3,2).tolist())
    return report

def edge_continuity(V,N,F,g,valid,P,normal):
    """同一板件两面片。直接查两端对应角点坐标及法线。
    用两侧各自的线性法向场求同一横向的法曲率近似，区别几何折角与渲染法线。"""
    a,b,e=pm.pairs(V,F)
    use=(g[a]==g[b])&valid[a]&valid[b]
    a,b,e=a[use],b[use],e[use]
    def record(i):
        order=np.argmax(F[i,:,None]==e[:,None,:],axis=1)
        order=np.c_[order,3-order.sum(1)]
        return P[i[:,None],order],normal[i[:,None],order]
    l,nl=record(a);r,nr=record(b)
    pos=length(l[:,:2]-r[:,:2]).max(1)*1000.
    shading=angle(nl[:,:2],nr[:,:2]).max(1)
    fn=norm(np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]))
    fold=angle(fn[a],fn[b])
    edge=l[:,1]-l[:,0];w=length(edge);t=norm(edge)
    s=norm(np.cross(norm(nl[:,:2].mean(1)),t))
    def directional(p,n):
        d=p[:,2]-p[:,0]
        h=dot(d,s)
        # 去除第三点沿共边方向的位移，再比较横向的法向量导数。
        x=dot(d,t)/np.maximum(w,1.e-10)
        v=n[:,2]-n[:,0]-(n[:,1]-n[:,0])*x[:,None]
        return dot(v,s)/np.where(abs(h)>1.e-10,h,1.),abs(h)
    k1,h1=directional(l,nl);k2,h2=directional(r,nr)
    regular=(w>.004)&(h1>.002)&(h2>.002)
    # 单列跨越旧贴图投影视角切换处的真实同件几何。
    chart=np.argmax(np.abs(N[F].mean(1)),axis=1)
    bridge=chart[a]!=chart[b]
    return dict(edges=len(a),g0_max_corner_delta_mm=distribution(pos,w),g1_shading_delta_deg=distribution(shading,w),
        g1_geometric_dihedral_deg=distribution(fold,w),g2_directional_jump_per_m=distribution(abs(k1-k2)[regular],w[regular]),
        g2_eligible=int(regular.sum()),projection_crossings=int(bridge.sum()),
        projection_g0_mm=distribution(pos[bridge],w[bridge]),projection_g1_normal_deg=distribution(shading[bridge],w[bridge]),
        projection_geometric_deg=distribution(fold[bridge],w[bridge]))

def one(k,opts):
    path=Path(opts.cache)/('dm_'+k+'.npz')
    with np.load(path) as d:
        V,N,F,g,L=[d[x] for x in ('V','N','F','g','lab')]
        v0,f0=d['V0'],d['F0']
    c=source(k)
    _,p,_=modelize.load(k)
    ins,spec=cuts(k,V,N,F,g)
    sheet=major(k,L,g)
    out=dict(id=k,source_tris=len(f0),topology=topology(V,N,F,g))
    tri,normals,valid,report=skin(V,N,F,g,sheet,ins,p)
    out['glb_skin']=report
    res=seams(V,N,F,g,ins,spec,p)
    out['continuity_glb']=edge_continuity(V,N,F,g,valid,tri,normals)
    out['continuity_tessellation']=edge_continuity(V,N,F,g,sheet,V[F],N[F])
    rng=np.random.default_rng(14)
    tree=contact.Surface(v0[f0])
    out['tessellation_error']=surface_errors(c,V[F[sheet]],N[F[sheet]],rng,opts.samples,tree)
    out['glb_error']=surface_errors(c,tri[valid],normals[valid],rng,opts.samples,tree)
    for tag,keep in [('hood',g=='Hood'),('rear_quarter',(g=='Body')&(V[F,0].mean(1)<c.wx[0]+.52)&
                   (np.abs(V[F,1].mean(1))>.52)&(V[F,2].mean(1)>.43)),('deck',g=='Trunk')]:
        m=keep&valid
        if np.any(m):out[tag]=surface_errors(c,tri[m],normals[m],rng,max(3500,opts.samples//5),tree)
    del tree
    out['source']=surf.continuity(c,opts.source_samples*20)
    for folder,data in [('曲面',out),('板缝',res)]:
        dst=Path(opts.out)/folder
        dst.mkdir(exist_ok=True,parents=True)
        (dst/(k+'.json')).write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(k,'主外板 %.3f%%'%report['area_pct'],'弦高 p95 (mm)',out['glb_error']['dense_distance_mm']['p95'],
        '投影切换',out['continuity_glb']['projection_crossings'],'处',flush=True)
    return out

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('cars',nargs='*')
    a.add_argument('--samples',type=int,default=48000)
    a.add_argument('--source-samples',type=int,default=4500)
    a.add_argument('--cache',default=os.environ.get('SA_CHECK_DIR','stage3/build/check'))
    a.add_argument('--out',default='stage3/验收')
    args=a.parse_args()
    for k in args.cars or modelize.STOCK:one(k,args)
