"""按真实分件共边测量 GLB 装配缝，单位 mm。
先根据裁剪网格重建收边对应关系，再从独立 GLB 取实际卷边点。缝宽取共同切平面
内垂直于接缝的距离，台阶沿共同母面法向测量。三缝节点和急转角保留，不用肉眼挑点。
"""
from pathlib import Path
import os,sys,json
import numpy as np
from scipy.spatial import cKDTree
import panel_mesh as pm
from panel_mesh import norm
import modelize

SHEETS=('Body','Hood','Trunk','FenderL','FenderR','DoorL','DoorR','DoorRL','DoorRR',
        'SkirtL','SkirtR','BumperF','BumperR','FuelDoor','FuelDoorL','FuelDoorR','PopUp')

def cuts(k,V,N,F,g):
    data=json.loads((Path('Models/Cars')/k/'surface.json').read_text())['coachwork_mm']
    spec=data['gaps'] if k=='v60' else data['detail']
    return pm.inset_shell(V,N,F,g,spec,k),spec[-3:]

def edge_map(V,N,F,g,insets,parts):
    """重算卷边最后一个圆角截面。生产文件的顶点必须与之重合到写出精度。"""
    rims={};fit={}
    for key in SHEETS:
        if key not in insets:continue
        ids,skin,_,e,dist,original=insets[key]
        ext=np.unique(e)
        idx=np.searchsorted(ids,ext)
        sheet=V.copy()
        sheet[ids]=skin
        b,p,n,s=pm.edgebasis(sheet,N,e)
        r=np.minimum(pm.EDGE_RADIUS,.43*np.linalg.norm(skin[idx]-original[idx],axis=1,keepdims=True))
        target=pm.move_ring(p,b,-r*(s+n))
        # 只在同一物理零件查找，防止把临近翼板误当成本件边缘。
        q=np.vstack([v for m,v,*_ in parts[key] if m in ('CarBody','CarPart','CarBlack')])
        d,which=cKDTree(q).query(target)
        fit[key]=dict(total=len(ext),matched=int((d<2.e-6).sum()),max_mm=round(float(d.max()*1.e3),6))
        row=np.full_like(V,np.nan)
        ok=d<2.e-6
        row[ext[ok]]=q[which[ok]]
        rims[key]=row
    return rims,fit

def distribution(x,weights=None):
    if not len(x):return None
    x=np.asarray(x)
    if weights is None:weights=np.ones(len(x))
    order=np.argsort(x)
    w=weights[order]
    q=(np.cumsum(w)-w*.5)/np.sum(w)
    return {name:round(float(a),5) for name,a in zip(('min','p01','p05','median','p95','p99','max'),
       np.interp([0.,.01,.05,.5,.95,.99,1.],q,x[order]))}

def check(V,N,F,g,insets,spec,parts):
    rims,match=edge_map(V,N,F,g,insets,parts)
    a,b,e=pm.pairs(V,F)
    mask=(g[a]!=g[b])&np.isin(g[a],list(rims))&np.isin(g[b],list(rims))
    a,b,e=a[mask],b[mask],e[mask]
    group=np.array(['~'.join(sorted((x,y))) for x,y in zip(g[a],g[b])])
    result={}
    for key in sorted(set(group)):
        left,right=key.split('~')
        m=group==key
        q=e[m].copy()
        rev=g[a[m]]!=left
        q[rev]=q[rev,::-1]
        sign_normal=norm(N[q].sum(1))
        tangent=V[q[:,1]]-V[q[:,0]]
        side=norm(np.cross(sign_normal,tangent))
        weight=np.linalg.norm(tangent,axis=1)*1.e3
        dist=(rims[left][q].mean(1)-rims[right][q].mean(1))*1.e3
        width=np.sum(dist*side,axis=1)
        step=np.abs(np.sum(dist*sign_normal,axis=1))
        ok=np.isfinite(width)
        if not ok.any():continue
        loc=V[q[ok]].mean(1)*1000.
        d=width[ok]
        target=spec[2] if 'Bumper' in key or 'Skirt' in key else spec[1] if 'Door' in key else spec[0]
        if 'FuelDoor' in key:target=2.8
        if 'PopUp' in key:target=None
        result[key]=dict(edges=len(q),measured=int(ok.sum()),length_mm=round(float(weight.sum()),2),
                         measured_length_mm=round(float(weight[ok].sum()),2),nominal_mm=target,
                         gap_mm=distribution(d,weight[ok]),normal_step_mm=distribution(step[ok],weight[ok]),
                         tight_mm=loc[np.argmin(d)].round(3).tolist(),wide_mm=loc[np.argmax(d)].round(3).tolist(),
                         reversed_edges=int((d<0.).sum()))
    return dict(edge_correspondence=match,seams=result)

def read(k,cache):
    path=Path(cache)/('dm_'+k+'.npz')
    with np.load(path) as d:
        V,N,F,g=[d[m] for m in ('V','N','F','g')]
    return check(V,N,F,g,*cuts(k,V,N,F,g),modelize.load(k)[1])

if __name__=='__main__':
    from argparse import ArgumentParser
    a=ArgumentParser(description=__doc__)
    a.add_argument('cars',nargs='*')
    a.add_argument('--cache',default=os.environ.get('SA_CHECK_DIR','stage3/build/check'))
    a.add_argument('--out',default='stage3/验收/板缝')
    args=a.parse_args()
    directory=Path(args.out)
    directory.mkdir(exist_ok=True,parents=True)
    for k in args.cars or modelize.STOCK:
        results=read(k,args.cache)
        (directory/(k+'.json')).write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
        print(k,len(results['seams']),'对外板',flush=True)
