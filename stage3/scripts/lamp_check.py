"""从项目根目录运行 python stage3/scripts/lamp_check.py [车型 ...]。

读回原厂独立 GLB。灯罩/光源、装配橡胶、隐藏壳体分开统计。三角形之间的非共面
交线只说明位置，线长不代表穿透深度。最近距离均为采样点到实际三角形的距离。
993 另从导出的前翼子板切片，测灯座到杠上沿是否有回钩，并和参数母面比较。
"""
from pathlib import Path
import argparse,json
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import modelize,carglb,shell
from assembly_check import Pack,move,record,FRACTIONS
from meshcheck import source
from panel_mesh import boundary
from front_intake import depth
from coach_shapes import RUBBER,STEEL,TRIM
from trim_design import COL

OUT=Path('stage3/验收/灯座')

def mm(x):
    return np.round(np.asarray(x)*1000,4).tolist()

def stats(d):
    return dict(zip(['min','median','max'],mm(np.percentile(d,[0,50,100]))))

def near(pack,p):
    q,index=pack.tree.nearest(p)
    d=np.linalg.norm(q-p,axis=1)
    i=int(d.argmin())
    return dict(**stats(d),nearest='/'.join(pack.tags[np.searchsorted(pack.ends,index[i],'right')]),
                point=mm(p[i]),hit=mm(q[i]))

def components(mesh):
    """按精确同位点合并灯罩的分色缝，保留实际开口边缘。"""
    _,v,_,_,f,_=mesh
    v,index=np.unique(v,axis=0,return_inverse=True)
    f=index.reshape(-1)[f]
    e=np.vstack([f[:,:2],f[:,1:]])
    g=coo_matrix((np.ones(len(e)),e.T),shape=(len(v),)*2)
    count,label=connected_components(g,directed=False)
    for k in range(count):
        p=v[label==k]
        edges=boundary(f[label[f[:,0]]==k],len(v))
        yield p,v[np.unique(edges)]

def by_material(parts,name,mat):
    return Pack({name:[m for m in parts[name] if m[0] in mat]})

def lenses(c,parts,name,axis,body,bumper):
    design=getattr(c,'design',{})
    circles=[lamp for m in design.get('front_intakes',[]) for lamp in m.get('round_lamps',[])]
    if 'headlamp_pod' in design:circles.append(design['headlamp_pod'])
    frame=by_material(parts,name,['CarPart','CarBlack'])
    groups=[]
    for mesh in parts[name]:
        if mesh[0]!='CarLens':continue
        for p,b in components(mesh):
            if not len(b):raise ValueError(c.k+' 灯罩无边界，需重新识别压圈')
            sign=1 if p[:,1].mean()>0 else -1
            info=dict(side='L' if sign>0 else 'R',vertices=len(p),edge_vertices=len(b),
                      box_mm=mm([p.min(0),p.max(0)]),edge_to_frame_mm=stats(
                          np.linalg.norm(frame.tree.nearest(b)[0]-b,axis=1)))
            if name=='PopUp':
                q=move(p,axis,1.)
                info.update(type='跳灯',raised_box_mm=mm([q.min(0),q.max(0)]),
                            raised_edge_to_car_mm=near(body,move(b,axis,1.)))
            else:
                info.update(type='随形固定罩',edge_to_car_mm=near(body,b),
                            edge_to_bumper_mm=near(bumper,b))
                for spec in circles:
                    y,z,r=np.asarray(spec[:3])*.001
                    yz=p[:,1:]-[y*sign,z]
                    if np.linalg.norm(yz.mean(0))>.005:continue
                    radial=np.linalg.norm(b[:,1:]-[y*sign,z],axis=1)
                    # 灯圈、玻璃和有独立凸度的正面不与未开孔的母面比齐平度。
                    coeff=np.linalg.lstsq(np.c_[np.ones(len(b)),b[:,1:]],b[:,0],rcond=None)[0]
                    bulge=p[:,0]-coeff[0]-np.einsum('ij,j->i',p[:,1:],coeff[1:])
                    info.update(type='翼板圆灯' if c.k=='p993' else '格栅圆灯',
                                glass_radius_mm=stats(radial),seat_radius_mm=mm(r),
                                crown_x_mm=mm(bulge.max()))
                    break
            groups.append((info,b))
    # 合并求值，避免多灯时反复采样。在母面局部用一阶残差估算法向位移。
    ordinary=[(info,b) for info,b in groups if info['type']=='随形固定罩']
    if ordinary:
        pts=np.vstack([b for info,b in ordinary])
        d,grad=shell.grad(c.f,pts,.0005)
        dist=d/np.maximum(np.linalg.norm(grad,axis=1),1e-9)
        i=0
        for info,b in ordinary:
            info['edge_first_order_skin_offset_mm']=stats(dist[i:i+len(b)])
            i+=len(b)
    return [i for i,b in groups]

def slice_y(tri,y):
    """与 y=常数平面相切。返回每个三角形对应的 x,z 线段。"""
    side=tri[:,:,1]>y
    t=tri[side.any(1)&~side.all(1)]
    u=np.roll(t,1,axis=1)
    take=(t[:,:,1]>y)!=(u[:,:,1]>y)
    p,q=t[take],u[take]
    f=(y-p[:,1])/(q[:,1]-p[:,1])
    return (p+(q-p)*f[:,None])[:,[0,2]].reshape(-1,2,2)

def top_x(segments,z):
    """沿车头方向取外包络。分段折线内插，灯圈和密封条不计入翼板。"""
    a,b=segments.transpose(1,0,2)
    dz=b[:,1]-a[:,1]
    t=(z[:,None]-a[:,1])/np.where(abs(dz)>1e-12,dz,np.nan)
    return np.max(np.where((t>=0)&(t<=1),a[:,0]+t*(b[:,0]-a[:,0]),-np.inf),axis=1)

def p993_profiles(c,parts,bumper):
    cy,cz,r=np.asarray(c.design['headlamp_pod'][:3])*.001
    _,v,_,u,_,col=next(m for m in parts['LampF'] if m[0]=='CarPart')
    rubber=np.all(abs(col-RUBBER)<2e-5,axis=1)&np.isclose(u[:,0],.06)
    outer=np.linalg.norm(np.c_[abs(v[:,1])-cy,v[:,2]-cz],axis=1)
    ring=v[rubber & np.isclose(outer,r+.0115,atol=1e-6)]
    bt=by_material(parts,'BumperF',['CarBody']).tri
    profiles={}
    for sign,side in [(1,'L'),(-1,'R')]:
        lip=np.unique(ring[sign*ring[:,1]>0],axis=0)
        if len(lip)<32:raise ValueError('无法识别 993 外胶圈')
        ft=by_material(parts,'Fender'+side,['CarBody']).tri
        arc=lip[lip[:,2]<cz]
        arc=arc[np.argsort(arc[:,1])]
        rows=[];grid=[];glass=[]
        for y in sign*(cy+np.linspace(-.102,.102,35)):
            zrim=np.interp(y,arc[:,1],arc[:,2])
            bs=slice_y(bt,y).reshape(-1,2)
            zb=bs[bs[:,0]>c.L-.48,1].max()
            fs=slice_y(ft,y)
            xf=fs.reshape(-1,2)
            zf=xf[xf[:,0]>c.L-.48,1].min()
            # 越过缝边圆角，直至挡圈外周下缘，逐条检查整个可见冲压面。
            z=np.linspace(zf+.0015,zrim,65)
            x=top_x(fs,z)
            if not np.isfinite(x).all() or zrim<=z[0]:raise ValueError('灯座至杠缝间翼板不连续')
            rows.append([y,zb,zf,zrim,zrim-zb,zrim-zf,x[0]-x[-1],np.diff(x).max()])
            grid.append(np.c_[z*0+y,z]);glass.append(x)
        y,z=np.stack(grid).transpose(2,0,1)
        skin=depth(c,y,z)
        x=np.asarray(glass)
        rows=np.asarray(rows)
        profiles[side]=dict(
            rim_to_bumper_mm=near(bumper,lip),rim_points=len(lip),sections=len(rows),samples_per_section=x.shape[1],
            min_rim_above_bumper_mm=mm(rows[:,4].min()),min_visible_fender_height_mm=mm(rows[:,5].min()),
            mesh_forward_reversals=int((np.diff(x,axis=1)>1.e-6).sum()),
            source_forward_reversals=int((np.diff(skin,axis=1)>1.e-6).sum()),
            abs_mesh_source_dx_mm=stats(abs(x-skin)),section_columns_mm=[
                'Y','前杠上沿Z','翼板前下缘Z','胶圈下缘Z','胶圈至杠高差','翼板净高','翼板向上后退量','最大单步前移量'],
            sections_mm=mm(rows))
    return profiles

def labelled(parts):
    """单独识别 993 可压合胶圈及同层灯座。其余壳体接触全部保留，便于定位。"""
    out=[]
    for item in parts['LampF']:
        m,v,n,u,f,col=item
        if m!='CarPart':
            out.append(item);continue
        rubber=np.all(abs(col-RUBBER)<2e-5,axis=1)&np.isclose(u[:,0],.06)
        mask=rubber[f].all(1)
        if mask.any():out.append(('密封挡圈',v,n,u,f[mask],col))
        if (~mask).any():out.append((m,v,n,u,f[~mask],col))
    return out

def contact_detail(k,p,body,lamp,glass,report):
    """定位每一类接触的实际部位。合并为同一材质的止口和前横梁由几何属性区分。"""
    cuts=body.tree.cut(lamp.tri)
    if not len(cuts):return
    a=np.searchsorted(body.ends,cuts['a'],'right')
    b=np.searchsorted(lamp.ends,cuts['b'],'right')
    marks={}
    for i,j in set(zip(a,b)):
        fixed,material=body.tags[i]
        tag='/'.join(lamp.tags[j])+' × '+'/'.join(body.tags[i])
        if tag not in report['case_contacts']:continue
        take=(a==i)&(b==j)
        idx=cuts['a'][take]-(body.ends[i-1] if i else 0)
        _,_,_,u,f,col=next(m for m in p[fixed] if m[0]==material)
        v=f[idx,0]
        labels=np.full(len(v),'内部接触，需复核',dtype=object)
        def mask(name,colour,metal):
            if fixed!=name or material!='CarPart':return np.zeros(len(v),bool)
            return np.all(abs(col[v]-colour)<2e-5,axis=1)&np.isclose(u[v,0],metal)
        labels[mask('Body',(.023,.025,.028,.53),0.)]='灯壁与固定止口搭接'
        labels[mask('Body',TRIM,.26)]='灯后壳与水箱上横梁'
        labels[mask('Body',STEEL,.36)]='灯后壳与前舱加强板'
        labels[mask('Floor',STEEL,.12)]='灯壁与内轮罩'
        if fixed.startswith('Fender'):
            labels[mask(fixed,(.16,.165,.175,.42),0.)]='灯桶唇边与翼板内板'
        if 'PopUp' in p and fixed==('Hood' if k=='f40' else 'Floor') and material=='CarBlack':
            labels[:]='固定灯后部与跳灯井黑色内壁'
        for label in np.unique(labels):
            s=cuts[take][labels==label]
            dist=np.linalg.norm(s['p']-s['q'],axis=1)
            if dist.sum()<1.e-8:continue
            pos=np.vstack([s['p'],s['q'],(s['p']+s['q'])*.5])
            offsets=np.linalg.norm(glass.tree.nearest(pos)[0]-pos,axis=1)
            marks.setdefault(tag,[]).append(dict(location=label,line_mm=mm(dist.sum()),
                sampled_distance_to_lens_mm=stats(offsets)))
    for tag,detail in marks.items():
        report['case_contacts'][tag]['regions']=detail

def inspect_car(k):
    root=Path(modelize.ROOT)/k
    car=json.loads((root/'car.json').read_text())
    spec={m['name']:m for m in car['parts'] if not m['optional']}
    p={n:carglb.read(root/m['file']) for n,m in spec.items()}
    c=source(k)
    b=Pack(p,[n for n in p if n not in ('LampF','PopUp')])
    bumper=Pack(p,['BumperF'])
    report=dict(id=k,scope='原厂独立车身零件，整车坐标，X 向前、Y 向左、Z 向上。未含轮组、选装件。',
        notes=['非共面交线长用于定位，不是穿透深度。橡胶压合单列。壳体内接触可能为安装搭接或隐藏干涉，需按部件复核。',
               '距离为顶点至三角面采样，内部接触至灯罩取交线端点和中点。均非连续最小值。普通灯罩的母面偏差按隐式残差除以梯度模长估计。',
               '993 纵截面向上采样，正向回折计数阈值为 0.001 mm，排除下缘卷边。跳灯按清单相对父件转动，前罩闭合。'],
        assemblies={},optical_intersections={},seal_contacts={},case_contacts={},warnings=[])
    for name in ['LampF','PopUp']:
        if name not in spec:continue
        axis=spec[name]
        info=report['assemblies'][name]=dict(parent=axis.get('parent'),lenses=lenses(c,p,name,axis,b,bumper))
        if {lens['side'] for lens in info['lenses']}!={'L','R'}:report['warnings'].append(name+' 左右灯罩不完整')
        housing=Pack({name:labelled(p) if name=='LampF' and k=='p993' else p[name]})
        optics=by_material(p,name,['CarLens'])
        core=by_material(p,name,['CarLampH'])
        if len(core.tri):
            record(report['optical_intersections'],optics,core,core.tri,0.)
            v=np.unique(core.tri.reshape(-1,3),axis=0)
            info['emitter_to_lens_mm']=near(optics,v)
        if name=='LampF':
            info['full_to_bumper_mm']=near(bumper,np.unique(housing.tri.reshape(-1,3),axis=0))
            other=b
        else:
            other=Pack(p,[n for n in p if n!=name])
            info.update(motion_samples=len(FRACTIONS),open_deg=axis['open_deg'])
        hits={}
        for q in (FRACTIONS if name=='PopUp' else [0.]):
            record(hits,other,housing,move(housing.tri,axis,q),q)
        for label,details in hits.items():
            tag=label.split(' × ')[0].split('/')[1]
            if tag in ('CarLens','CarChrome','CarLampH'):
                report['optical_intersections'][label]=details
            elif tag=='密封挡圈' and ' × Fender' in label:
                report['seal_contacts'][label]=details
            else:report['case_contacts'][label]=details
        if name=='LampF' and report['case_contacts']:
            contact_detail(k,p,b,housing,optics,report)
    if k=='p993':
        sides=report['lamp_seat']=p993_profiles(c,p,bumper)
        for side,t in sides.items():
            if t['mesh_forward_reversals'] or t['source_forward_reversals']:
                report['warnings'].append(side+' 灯座下方截面有局部回折')
    if k=='ae86':
        # 防擦条独立于杠上开口。按橡胶条的材质与位置复核上缘净空。
        _,v,_,_,_,col=next(m for m in p['BumperF'] if m[0]=='CarPart')
        band=v[np.all(abs(col-COL['rubber'])<2e-5,axis=1)]
        if len(band):
            low=[g['box_mm'][1][2] for g in report['assemblies']['LampF']['lenses'] if g['box_mm'][1][2]<580]
            if low:report['rub_strip_above_indicator_mm']=round(mm(band[:,2].min())-max(low),4)
    return report

def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('cars',nargs='*')
    args=a.parse_args()
    OUT.mkdir(exist_ok=True,parents=True)
    for k in args.cars or list(modelize.STOCK):
        report=inspect_car(k)
        (OUT/(k+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        print(k,'灯罩',sum(len(h['lenses']) for h in report['assemblies'].values()),
              '罩/光学件相交',list(report['optical_intersections']),'胶圈',len(report['seal_contacts']),
              '其余接触',list(report['case_contacts']),report['warnings'],flush=True)
if __name__=='__main__':main()
