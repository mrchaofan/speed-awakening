"""独立零件装车后检查。项目根运行 python stage3/scripts/assembly_check.py [车名...]。
只用 car.json 和 GLB 的几何及运动数据。参数是关节角度比例，并非插值动画的时间。
非共面交线长用于定位，既非穿入深度也非车缝宽度。离散检查不能证明连续包络完全无干涉。
"""
from pathlib import Path
from collections import defaultdict
import argparse, json, sys, os
import numpy as np
from scipy.spatial.transform import Rotation
import modelize, contact, mesh_integrity

FRACTIONS = [0.,.002,.004,.006,.008,.010,.012,.015,.018,.021,.025,.03,.035,.04,.045,
             .05,.06,.07,.085,.1,.125,.15,.20,.25,.30,.35,.40,.45,.50,.55,.60,.65,.70,.75,.80,.85,.90,.95,1.]
STEER=[0,8,-8,15,-15,22,-22,29,-29,35,-35,38,-38]
TRAVEL=[-55,-33,0,21,40,43]

def move(tri,axis,q):
    if not q:return tri
    a=axis
    rot=Rotation.from_rotvec(np.array(a['axis'])*np.radians(q*a['open_deg'])).as_matrix()
    p=np.array(a['pivot'])
    return np.einsum('ij,...j->...i',rot,tri-p)+p

class Pack:
    def __init__(self,parts,names=None):
        self.tri,self.ends,self.tags=contact.packed(parts,names)
        self._tree=None
    @property
    def tree(self):
        if self._tree is None:self._tree=contact.Surface(self.tri)
        return self._tree

def record(out,fixed,moving,tri,at):
    hit=fixed.tree.cut(tri)
    if not len(hit):return
    a=np.searchsorted(fixed.ends,hit['a'],'right')
    b=np.searchsorted(moving.ends,hit['b'],'right')
    mm=np.linalg.norm(hit['p']-hit['q'],axis=1)*1000.
    mask=b*len(fixed.ends)+a
    for index in np.unique(mask):
        use=mask==index
        length=float(mm[use].sum())
        if length<=1.e-5:continue
        i,j=divmod(int(index),len(fixed.ends))
        key='/'.join(moving.tags[i])+' × '+'/'.join(fixed.tags[j])
        info=out.setdefault(key,{'poses':[], 'longest_mm':0.})
        if at not in info['poses']:info['poses'].append(at)
        if length>info['longest_mm']:
            pts=np.concatenate([hit['p'][use],hit['q'][use]])*1000.
            info.update(longest_mm=round(length,6),at=at,box_mm=np.round([pts.min(0),pts.max(0)],2).tolist())

def check_motion(j,p,angles=FRACTIONS):
    s={a['name']:a for a in j['parts']}
    def ancestors(name):
        while name:
            if s[name].get('axis'):yield name
            name=s[name].get('parent')
    stock=[a for a in s if not s[a]['optional']]
    motion={a:list(ancestors(a)) for a in stock}
    axes=[a for a in stock if s[a]['axis']]
    fixed=Pack(p,[a for a in stock if not motion[a]])
    solo={};joint={};clearance={}
    for axis in axes:
        # 同一关节的玻璃、止口、镜座、灯组等始终同动。F40 前罩还携带独立跳灯。
        train=[a for a in stock if axis in motion[a]]
        m=Pack(p,train)
        rest=Pack(p,[a for a in stock if a not in train])
        solo[axis]={}
        for q in angles:record(solo[axis],rest,m,move(m.tri,s[axis],q),q)
        pts=np.unique(m.tri.reshape(-1,3),axis=0)
        h,ix=rest.tree.nearest(pts)
        ds=np.linalg.norm(h-pts,axis=1)
        u=np.argmin(ds)
        clearance[axis]=dict(sample_min_mm=round(float(ds[u])*1e3,4),fixed=rest.tags[np.searchsorted(rest.ends,ix[u],'right')][0],
                             at_mm=(pts[u]*1000).round(2).tolist(),samples=len(pts))
        del rest
    # 同步运动中只需检查两个活动总成间相对变换。对升灯同时随前罩的情况另查固定车身。
    units={a:Pack(p,[u for u in stock if motion[u] and motion[u][0]==a]) for a in axes}
    def transform(a,t,q,pop,inv=False):
        for b in (reversed(motion[a]) if inv else motion[a]):
            t=move(t,s[b],(-1 if inv else 1)*(pop if b=='PopUp' else q))
        return t
    for i,a in enumerate(axes):
        for b in axes[:i]:
            # 先比较两个世界空间包围盒以排除明显分离的总成。
            m,r=units[a],units[b]
            for q in angles:
                for pop in ([0.,q,1.] if 'PopUp' in (a,b) else [0.]):
                    u=transform(a,m.tri,q,pop)
                    v=transform(b,r.tri,q,pop)
                    if np.any(u.max((0,1))<v.min((0,1))) or np.any(v.max((0,1))<u.min((0,1))):continue
                    record(joint,r,m,transform(b,u,q,pop,True),[q,pop])
    if len(motion.get('PopUp',[]))>1:
        m=units['PopUp']
        for q in angles:
            for pop in (q,.5,1.):record(joint,fixed,m,transform('PopUp',m.tri,q,pop),[q,pop])
    return dict(joints=axes,angles=angles,separate=solo,together=joint,closed_vertex_to_surface=clearance)

def rotating_test(wheel,caliper):
    """盘片随轮毂转动，卡钳仅跟随转向节。沿轮周密采样卡钳内侧与辐条间隙。"""
    cal=Pack({'Caliper':caliper})
    rim=Pack({'Wheel':wheel})
    points=np.unique(cal.tri.reshape(-1,3),axis=0)
    hits={};minimum=np.inf
    for angle in range(0,360,5):
        m=Rotation.from_euler('y',angle,degrees=True).as_matrix()
        # 在盘片坐标中将较小的卡钳反向旋转，求交结果与轮毂正转等价。
        q=np.einsum('ji,...j->...i',m,cal.tri)
        record(hits,rim,cal,q,angle)
        v=np.einsum('ji,...j->...i',m,points)
        minimum=min(minimum,np.min(np.linalg.norm(rim.tree.nearest(v)[0]-v,axis=1)))
    return dict(rotation_step_deg=5,contacts=hits,sampled_caliper_clearance_mm=round(float(minimum*1000),3))

def check_wheels(j,p,w,steps=TRAVEL):
    """覆盖左右两侧前后轮，整只轮组包括卡钳、轮辋和制动盘，含转向与视觉升降。
    轮毂绕轮轴转动另在局部坐标检查，轮胎和车身之间另补半步相位测试。"""
    car=Pack(p,[n for n in p if '_' not in n])
    turns={}; contacts={};samp={}; tested={}
    for i,(r,width,y,rim,rotor,cal) in enumerate(w):
        axle='FR'[i]
        limit=round(j['wheels'][i]['bump_m']*1000)
        travel=sorted(set(x for x in steps if x<=limit)|{-140,-115,-90,-70,-15,10,32,limit-1,limit})
        tested[axle]=travel
        turns[axle]=rotating_test(list(rim)+list(rotor),cal)
        ty=Pack({'Wheel':list(rim)+list(rotor),'Caliper':cal})
        # 轮胎胎面每 5 度重复，半步相位覆盖相邻两个断面之中。只对外胎附加采样。
        v=ty.tri
        foot=(np.linalg.norm(v[:,:,[0,2]],axis=2).max(1)>r*.86)
        aux=np.einsum('ij,...j->...i',Rotation.from_euler('y',2.5,degrees=True).as_matrix(),v[foot])
        extra=Pack({'Wheel':[('CarPart',aux.reshape(-1,3),None,None,
                              np.arange(aux.size//3).reshape(-1,3),None)]})
        samp[axle]={}
        for side in (1,-1):
            wheel=axle+('L' if side>0 else 'R')
            hits={}
            mind=np.inf
            for steer in (STEER if i==0 else [0]):
                z=Rotation.from_euler('z',steer,degrees=True).as_matrix()
                base=[j['info']['wx'][1-i],side*y,r]
                for src,phase in [(ty,0.),(extra,2.5)]:
                    tri=np.einsum('ij,...j->...i',z,src.tri*[1,side,1])+base
                    for dz in travel:record(hits,car,src,tri+[0,0,dz/1000.],[steer,dz,phase])
                    if phase==0. and abs(steer) in (0,38):
                        # 只取胎面外圈，按极限姿态记录离轮罩的最近采样点。非整个网格的精确最小距离。
                        pts=np.unique(tri[foot].reshape(-1,3),axis=0)
                        for dz in (0,limit):
                            u=pts+[0,0,dz/1000.]
                            closest,ix=car.tree.nearest(u)
                            d=np.linalg.norm(closest-u,axis=1)
                            index=d.argmin()
                            if d[index]<mind:
                                mind=d[index]
                                samp[axle][wheel]=dict(steer=steer,dz_mm=dz,distance_mm=round(float(mind*1000),4),
                                  part=car.tags[np.searchsorted(car.ends,ix[index],'right')][0],position_mm=(u[index]*1000).round(1).tolist())
            contacts[wheel]=hits
    return dict(steer_deg=STEER,travel_mm=tested,contacts=contacts,spin=turns,sampled_tyre_clearance=samp)

def check_parts(j,p,w):
    root=Path(modelize.ROOT)/j['id']
    spec={x['name']:x for x in j['parts']}
    assert len(spec)==len(j['parts'])
    wanted={x['file'] for x in spec.values()}
    inventory={**p}
    for tag,(r,width,y,rim,d,cal),meta in zip(['F','R'],w,j['wheels']):
        wanted.update([meta['file'],meta['caliper']])
        inventory['Wheel_'+tag]=rim+d
        inventory['Caliper_'+tag]=cal
    actual={q.name for q in root.glob('*.glb')}
    if wanted-actual:raise FileNotFoundError(str(wanted-actual))
    if j['units']!='m' or not (root/j['surface']).is_file():raise ValueError('单位或源曲面缺失')
    for name,h in spec.items():
        if h.get('axis') is not None:
            if abs(np.linalg.norm(h['axis'])-1.)>1.e-5 or not np.isfinite(h['pivot']).all():raise ValueError(name)
        parent=name;seen=set()
        while parent:
            if parent in seen:raise ValueError(name+' 层级循环')
            seen.add(parent)
            parent=spec[parent].get('parent')
    groups={}
    for name,meshes in inventory.items():
        report=mesh_integrity.inspect(meshes)
        duplicates=0
        for m,v,n,u,f,c in meshes:
            _,remap=np.unique(v,axis=0,return_inverse=True)
            tri=np.sort(remap.flatten()[f],axis=1)
            duplicates+=len(f)-len(np.unique(tri,axis=0))
        report['duplicate_same_material']=duplicates
        report['slots']=[m for m,*_ in meshes]
        report['instances']=1 if name in p else 2
        report['stock']=name not in p or not spec[name]['optional']
        if name in p:
            assert report['tris']==spec[name]['tris'],(j['id'],name,'清单面数错误')
            report.update(title=spec[name]['title'],parent=spec[name].get('parent'))
        groups[name]=report
    def total(key):
        return sum(item[key]*item['instances'] for item in groups.values() if item['stock'])
    sizes={}
    from PIL import Image
    for suffix in ['D','N','M']:
        path=Path('stage3/tex')/f'T_{j["id"]}_{suffix}.png'
        with Image.open(path) as im:
            sizes[suffix]=dict(size=im.size,mode=im.mode,bytes=path.stat().st_size,constant=all(a==b for a,b in im.getextrema()))
    return dict(stock_tris=total('tris'),stock_vertices=total('vertices'),stock_primitives=total('primitives'),
                glb_files=len(wanted),unlisted=sorted(actual-wanted),parts=groups,texture_files=sizes,
                bytes_on_disk=sum((root/p).stat().st_size for p in wanted),
                wheelbase_mm=round((j['wheels'][0]['x']-j['wheels'][1]['x'])*1000,2),
                track_mm=[round(2*w['y']*1000,2) for w in j['wheels']],
                materials=sorted({slot for info in groups.values() for slot in info['slots']}))

def check_mounts(j,p,w):
    """紧固位置与所装部件发生接触是预期的；分别记录安装处、异组和活动件。"""
    s={a['name']:a for a in j['parts']}
    stock=[a for a in s if not s[a]['optional']]
    mount={}
    for name in ['Spoiler','Spoiler_gt','Spoiler_duck','Lip_cf','Skirt_cf','Diffuser','Diff_cf','WiperF','WiperR','MirrorL','MirrorR']:
        if name not in s:continue
        parent=s[name].get('parent') or 'Body'
        if name=='Skirt_cf':base=['SkirtL','SkirtR']
        elif name=='Lip_cf':base=['BumperF']
        elif name in ('Diffuser','Diff_cf'):base=['BumperR','Floor']
        elif name=='WiperF':base=['Glass']
        elif name=='WiperR':base=['Backglass']
        else:base=[parent]
        option=Pack(p,[name])
        seat=Pack(p,base)
        hits=seat.tree.cut(option.tri)
        line=float(np.linalg.norm(hits['q']-hits['p'],axis=1).sum())*1000
        points=np.unique(option.tri.reshape(-1,3),axis=0)
        closest,idx=seat.tree.nearest(points)
        distances=np.linalg.norm(closest-points,axis=1)*1000
        sides={}
        for side in (1,-1):
            mask=points[:,1]*side>.04
            if mask.any():sides[str(side)]=round(float(distances[mask].min()),3)
        r=mount[name]=dict(support=base,seating_intersection_mm=round(line,3),
            nearest_vertex_mm=round(float(distances.min()),3),sides=sides,foreign={})
        if name in ('Spoiler_gt','Spoiler_duck'):
            siblings=[a for a in stock if s[a].get('parent')==parent]
            fixed=Pack(p,[a for a in stock if a not in siblings+[parent,'Spoiler']])
            for q in (FRACTIONS if s[parent]['axis'] else [0.]):
                record(r['foreign'],fixed,option,move(option.tri,s[parent],q),q)
        if name in ('Lip_cf','Skirt_cf','Diff_cf','Diffuser'):
            if 'Exhaust' in p:
                pipe=Pack(p,['Exhaust'])
                record(r['foreign'],option,pipe,pipe.tri,0.)
            for a in stock:
                if not s[a]['axis']:continue
                m=Pack(p,[a]+[n for n in stock if s[n].get('parent')==a])
                for q in (0.,.02,.10,.25,.5,.75,1.):record(r['foreign'],option,m,move(m.tri,s[a],q),q)
            for i,(rr,ww,y,rim,disc,cal) in enumerate(w):
                wheel=Pack({'Wheel':rim+disc+cal})
                for steer in (STEER if i==0 else [0]):
                    mat=Rotation.from_euler('z',steer,degrees=True).as_matrix()
                    for side in [1,-1]:
                        v=np.einsum('ij,...j->...i',mat,wheel.tri*[1,side,1])+[j['info']['wx'][1-i],y*side,rr]
                        for dz in [-.140,-.115,-.09,-.06,-.03,0.,.02,.04,j['wheels'][i]['bump_m']]:
                            record(r['foreign'],option,wheel,v+[0,0,dz],[i,side,steer,round(1000*dz)])
    return mount

def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('cars',nargs='*')
    arg.add_argument('--out',default='stage3/验收/装配')
    arg.add_argument('--only',choices=['motion','wheels','parts','mounts','all'],default='all')
    a=arg.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=True,parents=True)
    for k in a.cars or list(modelize.STOCK):
        j,p,w=modelize.load(k)
        for key,fn in CHECKS.items():
            if a.only not in ('all',key):continue
            data=fn(j,p,w)
            path=root/(k+'_'+key+'.json')
            path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
            print(k,key,'已检查',path,flush=True)

CHECKS={'motion':lambda j,p,w:check_motion(j,p),'wheels':check_wheels,'parts':check_parts,'mounts':check_mounts}
if __name__=='__main__':main()
