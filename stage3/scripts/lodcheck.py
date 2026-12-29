"""以重新装配的独立 GLB 为基准，量测已写出的三档整车。视角由相机基向量确定。
只在同一外板投影内比较顶点法线和视线深度。坐标单位 m，距离统计单位 mm。
"""
import argparse, json, struct
from pathlib import Path
import numpy as np
from scipy import ndimage
import assemble, assembled_glb, carglb, mesh_integrity, ortho, partcheck
from export_cars import CLR

BODY={'Hood','Trunk','Body','Door','DoorRear','Fender','Bumper','Skirt'}
def pack(parts):
    """可见性包含格栅、轮胎及镶件。外漆表面单独标识，避免把格条的背面当成保险杠。"""
    split={}
    for name,rows in parts.items():
        for row in rows:
            key=name if row[0]=='CarBody' else name+'@detail'
            split.setdefault(key,[]).append(row)
    return ortho.packed(split)
def oblique(az,el):
    a,b=np.deg2rad([az,el])
    return [np.cos(a),np.sin(a),0.],[-np.sin(a)*np.sin(b),np.cos(a)*np.sin(b),np.cos(b)]
VIEWS={**ortho.VIEWS,'fq':oblique(52,17),'rq':oblique(-46,19)}
def meta(path,parts):
    with path.open('rb') as f:
        f.seek(12);size,t=struct.unpack('<I4s',f.read(8));assert t==b'JSON'
        doc=json.loads(f.read(size))
    items=[x for group in parts.values() for x in group]
    result=mesh_integrity.inspect(items)
    assets=[m['name'] for m in doc['materials']]
    result.update(objects=len(parts),bytes=path.stat().st_size,materials=assets,slots=len(assets),
                  animations=[a['name'] for a in doc.get('animations',[])])
    if any(result[k] for k in ('degenerate','invalid_normals','wrong_hemisphere')):
        raise ValueError((path,result))
    lamps={}
    for m,v,n,u,f,c in items:
        if m not in ('CarLampH','CarLampT'):continue
        t=v[f]
        lamps[m]=lamps.get(m,0.)+.5*np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1).sum()
    result['light_area_cm2']={k:round(float(x*1.e4),2) for k,x in lamps.items()}
    if set(lamps)!={'CarLampH','CarLampT'}:raise ValueError((path,'缺少发光结构',lamps))
    return result
def percentiles(x):
    return dict(zip(('p50','p95','p99','max'),np.percentile(x,[50,95,99,100]).round(5).tolist()))
def compare(A,B,lookups,ppm):
    i,n,d=A
    j,o,z=B
    m1=partcheck.silhouette(i>0);m2=partcheck.silhouette(j>0)
    s=partcheck.compare(m1,m2,ppm)
    s['different_pixels']=int(np.count_nonzero(m1!=m2))
    s['intersection_over_union']=round(float((m1&m2).sum()/(m1|m2).sum()),7)
    x=lookups[0][i];y=lookups[1][j]
    mask=(x>0)&(x==y)
    keep=ndimage.binary_erosion(mask,iterations=1)
    # 边界像素极易同时覆盖两件。仅移去 1 像素宽的带，不按误差大小筛样。
    delta=np.abs(d[keep]-z[keep])*1000
    dot=np.einsum('ij,ij->i',n[keep].astype('d'),o[keep].astype('d'))
    dot/=np.maximum(np.linalg.norm(n[keep].astype('d'),axis=1)*np.linalg.norm(o[keep].astype('d'),axis=1),1e-9)
    angle=np.rad2deg(np.arccos(np.clip(dot,-1,1)))
    return dict(silhouette=s,outer_panel_depth_mm=percentiles(delta),outer_panel_normal_deg=percentiles(angle),
                matched_pixels=int(keep.sum()),measured_pixels=int((x>0).sum()))
def one(k,dst,ppm):
    dst=Path(dst)/'LOD';dst.mkdir(exist_ok=True,parents=True)
    j,stock=assemble.readback(k)
    levels=[];data=[pack(stock)]
    names={s:i+1 for i,s in enumerate(stock) if ortho.category(s) in BODY}
    for level in range(3):
        path=assembled_glb.path_of(k,level,'Models/Assemblies')
        groups=carglb.read(path,grouped=True)
        expected=set(stock)-({n for n in stock if n in ('Interior','Engine') or n.startswith('Caliper')} if level==2 else set())
        if set(groups)!=expected:raise ValueError((k,level,set(groups)^expected))
        info=meta(path,groups);info['level']=level;levels.append(info)
        info['views']={}
        data.append(pack(groups))
        if data[-1][2].shape[0]>=data[-2][2].shape[0] and level:raise ValueError((k,'面数未减少'))
        if not level and len(data[0][2])!=info['tris']:raise ValueError((k,'LOD0 面数变动'))
    lookup=[np.array([names.get(s,0) for s in d[4]]) for d in data]
    center=(j['info']['L']/2,0,j['info']['H']*.5)
    for key,cam in VIEWS.items():
        def snap(idx):
            verts=data[idx][0]
            pos=np.einsum('ij,kj->ik',verts-center,cam)
            if np.any(np.abs(pos)>np.array(size)/ppm*.5-.02):raise ValueError((k,key,'画框越界'))
            return ortho.render(data[idx],cam,size,center,ppm)
        size=[int(np.ceil(np.max(np.abs(np.einsum('ij,j->i',data[0][0]-center,c)))*ppm)+25)*2 for c in cam]
        a=snap(0)
        for level,row in enumerate(levels):
            row['views'][key]=compare(a,snap(level+1),[lookup[0],lookup[level+1]],ppm)
    for i,l in enumerate(levels):
        l['triangle_fraction']=round(l['tris']/levels[0]['tris'],5)
        l['min_iou']=min(v['silhouette']['intersection_over_union'] for v in l['views'].values())
        l['max_p95_mm']=max(v['silhouette']['p95_mm'] for v in l['views'].values())
        l['max_normal_p95_deg']=max(v['outer_panel_normal_deg']['p95'] for v in l['views'].values())
    result=dict(id=k,ppm=ppm,pixel_mm=1000./ppm,cameras=VIEWS,reference='Models/Cars/'+k+'/car.json',levels=levels)
    (dst/(k+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(k,[(l['tris'],l['min_iou'],l['max_p95_mm'],round(l['max_normal_p95_deg'],2)) for l in levels],flush=True)
    return result
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ids',nargs='*',default=list(CLR))
    parser.add_argument('--out',default='stage3/验收')
    parser.add_argument('--ppm',type=int,default=320)
    a=parser.parse_args()
    for k in a.ids:one(k,a.out,a.ppm)
