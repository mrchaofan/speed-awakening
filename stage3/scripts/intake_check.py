"""逐车检查从 GLB 读回的前围。原始中网设计曲线只用于查询，不能替代网格结果。
在母面开口线内退 5 mm，以 1 mm 像素正投影检测安装件残片。线长用来定位交线，不是穿深。
"""
import argparse,json,sys
from pathlib import Path
import numpy as np
import shapely
from scipy.spatial import cKDTree
from assembly_check import Pack,record
from meshcheck import source
import modelize,ortho
from front_intake import ports,depth
from intake_mesh import Face,WIRE,FIN
from front_intake import FIN as KIDNEY_FIN

def host_map(c,p,name):
    data=ortho.packed({name:p[name]})
    ids,n,x=ortho.render(data,'front',(2020,940),[c.L,0,.47],1000.)
    return ids,x

def opening(c,port,hand,items,f,map_):
    mirror=-1. if hand=='R' else 1.
    v=np.vstack([t[1] for t in items])*[1.,mirror,1.]
    col=np.vstack([t[5] for t in items])
    yz=v[:,1:]
    contour=port.outline
    x=depth(c,*contour.T)
    residual=np.abs(c.f(x,*contour.T))
    if np.max(residual)>.0007:raise ValueError((c.k,port.name,'开口线超出母面',residual.max()))
    # 查询 GLB 中实际环形边的采样点，报告前向和后向的跨度。
    surface=f.x(yz)
    diff=(surface-v[:,0])*1000.
    key=port.spec['style']
    near=np.abs(diff)<10.
    distances,ix=cKDTree(yz[near]).query(contour)
    # 查询宿主钣金，保留后方 60 cm 以外的可见结构，不算堵口。
    ids,map_x=map_
    shape=port.shape.buffer(-.005,quad_segs=16)
    y0,z0,y1,z1=shape.bounds
    a=np.arange(np.floor(y0*1000),np.ceil(y1*1000),dtype=int)
    b=np.arange(np.floor(z0*1000),np.ceil(z1*1000),dtype=int)
    yy=(a+.5)*.001; zz=(b+.5)*.001
    j,i=np.where(shapely.contains_xy(shape,yy[None],zz[:,None]))
    ix=a[i]+1010 if hand!='R' else 1009-a[i]
    iz=939-b[j]
    blocked=(ids[iz,ix]>0)&(map_x[iz,ix]>-.60)
    bbox=None
    if blocked.any():
        p=np.c_[yy[i[blocked]],zz[j[blocked]]]
        bbox=(np.array([p.min(0),p.max(0)])*1000).round(1).tolist()
    h=port.spec
    tag={'net':WIRE,'kidney':KIDNEY_FIN,'cooler':(.19,.21,.235,.35)}.get(key,FIN)
    sel=np.all(np.abs(col-np.asarray(tag))<.00005,axis=1)
    if key=='vane':
        # 挡圈和水平叶片都有亚光处理，叶片单独使用 0.33 的金属度。
        uv=np.vstack([t[3] for t in items])
        sel&=np.isclose(uv[:,0],.33)
        if not h.get('bars') and h.get('posts'):
            from intake_mesh import DARK
            sel=np.all(np.abs(col-np.asarray(DARK))<.00005,axis=1)&np.isclose(uv[:,0],.04)
    result=dict(style=key,outline_mm=(1000.*np.r_[contour.min(0),contour.max(0)]).round(2).tolist(),
        aperture_test_pixels=len(i),blocked_pixels=int(blocked.sum()),blocked_bbox_mm=bbox,
        guide_max_residual_mm=round(1000.*float(residual.max()),5),
        trim_sample_p95_mm=round(1000.*float(np.percentile(distances,95)),4),
        depth_range_mm=np.array([diff.min(),diff.max()]).round(3).tolist(),
        blade_or_mesh_vertices=int(sel.sum()),
        blade_or_mesh_depth_p05_p50_p95_mm=np.percentile(diff[sel],[5,50,95]).round(3).tolist() if sel.any() else None)
    if key=='kidney':
        # 直接在竖叶中段截线统计分离的区间，横向筋不使用相同表面处理。
        strips=[]
        for m,u,n,uv,t,colors in items:
            mask=np.all(np.abs(colors-np.asarray(tag))<.00005,axis=1)
            tri=u[t[mask[t].all(1)]]
            u0=tri.reshape(-1,3)
            u1=np.roll(tri,1,axis=1).reshape(-1,3)
            incl=(u0[:,2]>.606)!=(u1[:,2]>.606)
            a,b=u0[incl],u1[incl]
            strips.extend((a[:,1]+(.606-a[:,2])*(b[:,1]-a[:,1])/(b[:,2]-a[:,2]))*mirror)
        strips=np.sort(strips)
        result['vertical_blades_at_606']=int(1+np.sum(np.diff(strips)>.009)) if len(strips) else 0
        result['central_gap_to_mirror_mm']=round(2.*yz[:,0].min()*1000,2)
    return result

def one(k,root):
    j,p,w=modelize.load(k)
    c=source(k)
    s={a['name']:a for a in j['parts'] if not a['optional']}
    found={};seats={};obstacles={};maps={}
    for port in ports(c):
        face=Face(c,port)
        for hand in ('L','R') if port.pair else ('',):
            n=port.name+hand
            host=port.spec['mount']
            if s[n]['parent']!=host:raise ValueError(k+' 安装件错误 '+n)
            if host not in maps:maps[host]=host_map(c,p,host)
            found[n]=opening(c,port,hand,p[n],face,maps[host])
    modules=list(found)
    if 'PlateF' in s:modules.append('PlateF')
    seen=set()
    for name in modules:
        seat=s[name]['parent'];seen.add(name)
        m=Pack(p,[name])
        parent=Pack(p,[seat])
        hits=parent.tree.cut(m.tri)
        line=np.linalg.norm(hits['q']-hits['p'],axis=1).sum()*1000.
        points=np.unique(m.tri.reshape(-1,3),axis=0)
        near=np.linalg.norm(parent.tree.nearest(points)[0]-points,axis=1)
        seats[name]=dict(mount=seat,contact_mm=round(float(line),3),nearest_vertex_mm=round(1000*float(near.min()),4))
        other=Pack(p,[a for a in s if a not in seen and a!=seat and s[a]['parent']!=name])
        record(obstacles,other,m,m.tri,0.)
    data=dict(id=k,method='GLB 正投影，母面裁孔内退 5 mm，1 mm/像素。安装接触与非安装件交线分开。栅条退距沿车长在原母面处量取。',openings=found,seats=seats,foreign=obstacles)
    if 'PlateF' in s:
        # 牌照中央的宽平面应朝车头。双面渲染会掩盖冲压卷边折回时的错误封口。
        tri=Pack(p,['PlateF']).tri
        cross=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        area=.5*np.abs(cross[:,0])
        projected=float(area[cross[:,0]>0].sum())
        spec=(c.coach if k=='v60' else c.design)['front_plate']
        rect=spec[2]*spec[3]*1.e-6
        ratio=projected/rect
        data['plate']=dict(forward_projected_area_mm2=round(projected*1.e6,2),
                           nominal_area_mm2=round(rect*1.e6,2),ratio=round(ratio,4))
        if ratio<1.35:raise ValueError((k,'牌照架或冲压面朝向有误',ratio))
    if k=='e46gtr':
        bump=Pack(p,['BumperF'])
        for hand in ('L','R'):
            pts=np.vstack([t[1] for t in p['Grille'+hand]])
            dist=np.linalg.norm(bump.tree.nearest(pts)[0]-pts,axis=1)
            found['Grille'+hand]['closest_to_bumper_mm']=round(float(dist.min()*1000),3)
    root.mkdir(parents=True,exist_ok=True)
    (root/(k+'.json')).write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    issues=[a for a,x in found.items() if x['blocked_pixels'] or x.get('vertical_blades_at_606',9)!=9]
    issues.extend(name for name,r in seats.items() if not r['contact_mm'] and r['nearest_vertex_mm']>1.0)
    print(k,len(found),'复核',issues,list(obstacles),flush=True)
    return not (issues or obstacles)

if __name__=='__main__':
    opt=argparse.ArgumentParser(description=__doc__)
    opt.add_argument('ids',nargs='*')
    opt.add_argument('--out',default='stage3/验收/前围',type=Path)
    a=opt.parse_args()
    if not all([one(k,a.out) for k in a.ids or modelize.STOCK]):sys.exit(1)
