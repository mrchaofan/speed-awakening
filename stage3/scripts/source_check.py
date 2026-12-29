"""E46 曲面可编辑性回归。原始和加宽副本在临时目录中重建，不改工程中的任何模型。"""
from pathlib import Path
import json,sys,tempfile,subprocess,os,argparse
import numpy as np
import carglb,panel_mesh
K='e46gtr'
ROOT=Path(__file__).resolve().parents[2]
CONTROL='Models/Cars/e46gtr/surface.json'

def build(folder,edit):
    folder=folder.resolve()
    for d in ('stage3/build','stage3/tex','Models/Cars'): (folder/d).mkdir(exist_ok=True,parents=True)
    for link in ('stage3/ref','stage3/atlas','stage3/scripts','stage3/车型档案.json','stage2'):
        (folder/link).symlink_to(ROOT/link)
    src=json.loads((ROOT/CONTROL).read_text())
    src['coachwork_mm']['bonnet'][4]+=edit
    path=folder/'source.json'
    path.write_text(json.dumps(src,ensure_ascii=False,indent=1)+'\n')
    env=dict(os.environ,CHK='1',SA_CHECK_DIR=str(folder/'stage3/build/check'),SURFACE_JSON=str(path))
    for script in ['build_car','modelize','assembled_glb','meshcheck']:
        subprocess.run([sys.executable,'stage3/scripts/'+script+'.py',K],cwd=folder,env=env,check=True)

def cross(tri,station):
    a=tri.reshape(-1,3)
    b=np.roll(tri,1,axis=1).reshape(-1,3)
    mask=(a[:,0]<station)&(b[:,0]>=station)
    # 边界线无绕序要求。
    a,b=a[mask],b[mask]
    return a+(station-a[:,0:1])/(b[:,0:1]-a[:,0:1])*(b-a)

def measure(folder):
    src=json.loads((folder/CONTROL).read_text())
    d=src['coachwork_mm']['bonnet']
    x=(d[0]*.001+src['scalars']['L'])*.5
    with np.load(folder/'stage3/build/check/dm_e46gtr.npz') as z:
        v,f,g=z['V'],z['F'],z['g']
    a,b,edge=panel_mesh.pairs(v,f)
    m=((g[a]=='Hood')&(g[b]=='FenderL'))|((g[b]=='Hood')&(g[a]=='FenderL'))
    p=cross(v[edge[m]],x)
    if len(p)!=1:raise ValueError(('机盖共边在测站应有一个交点',p))
    data=dict(input_mm=d[4],station_mm=round(x*1000,4),shared_edge_mm=round(p[0,1]*1000,4),
              hood_fender_gap_median_mm=json.loads((folder/'stage3/验收/板缝/e46gtr.json').read_text())['seams']['FenderL~Hood']['gap_mm']['median'],
              lod=[])
    for level in range(3):
        path=folder/'Models/Assemblies'/('e46gtr'+('_LOD'+str(level) if level else '')+'.glb')
        mesh=carglb.read(path,grouped=True)
        section={}
        for name,fn in [('Hood',np.max),('FenderL',np.min)]:
            tri=np.vstack([v[f] for m,v,n,u,f,c in mesh[name] if m=='CarBody'])
            pts=cross(tri,x)
            band=(pts[:,1]>.60)&(pts[:,2]>.712)
            section[name]=round(float(fn(pts[band,1]))*1000,4)
        data['lod'].append(section)
    return data

def report(edited,restored,out):
    base,delta=measure(ROOT),measure(edited)
    files=list(Path('Models/Cars',K).glob('*.glb'))+list(Path('Models/Assemblies').glob(K+'*.glb'))
    diff=[str(p) for p in files if (ROOT/p).read_bytes()!=(restored/p).read_bytes()]
    spec0=json.loads((ROOT/CONTROL).read_text())
    spec1=json.loads((edited/CONTROL).read_text())
    changed=[n for n,ctrl in spec0['curves'].items() if ctrl!=spec1['curves'][n]]
    movements=[{n:round(b[n]-a[n],4) for n in a} for a,b in zip(base['lod'],delta['lod'])]
    result=dict(id=K,parameter='coachwork_mm.bonnet[4]',edited_by_mm=18,
                left_station_width_mm=base,edited_width_mm=delta,
                shared_edge_shift_mm=round(delta['shared_edge_mm']-base['shared_edge_mm'],4),
                lod_edge_shift_mm=movements,refitted_curves=changed,
                restored_binary_files=len(files),restored_differences=diff)
    out.parent.mkdir(exist_ok=True,parents=True)
    out.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(result,ensure_ascii=False))
    if diff or 'yf' not in changed or abs(result['shared_edge_shift_mm']-18)>.8:raise ValueError('参数重建检查失败')
    if any(abs(val-18)>3 for shift in movements for val in shift.values()):raise ValueError('简化件未跟随')
    if abs(base['hood_fender_gap_median_mm']-delta['hood_fender_gap_median_mm'])>.1:raise ValueError('装配间隙发生改变')

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--compare',nargs=2,type=Path,metavar=('EDITED','RESTORED'))
    a.add_argument('--out',type=Path,default=ROOT/'stage3/验收/参数回归.json')
    args=a.parse_args()
    if args.compare:report(*args.compare,args.out)
    else:
        with tempfile.TemporaryDirectory(prefix='sa_revision_') as tmp:
            ed=Path(tmp)/'edited';co=Path(tmp)/'restored'
            build(ed,18);build(co,0);report(ed,co,args.out)
