"""把独立游戏件按清单写成可直接检查的整车 GLB。整车文件不用于反向覆盖独立零件。
LOD0/1 保留铰链。LOD2 对应关闭车门的车流材质策略。坐标和动画均为标准 glTF 米制。
"""
from pathlib import Path
import argparse, json, struct
import numpy as np
from scipy.spatial.transform import Rotation
import assemble, carglb, vehicle_lod, mesh_integrity
from export_cars import CLR

def gl(v):
    return np.asarray(v,dtype=float)[...,[1,2,0]]

def rotation(axis,degrees):
    return Rotation.from_rotvec(np.deg2rad(np.asarray(degrees))[:,None]*gl(axis)).as_quat()

def materials(items):
    """将游戏顶点属性转成查看器易读的少量 PBR 材质族。近似金属度和粗糙度，保留逐顶点色。"""
    for x in items:
        m,v,n,u,f,c=x
        if m=='CarPart':
            metal=u[f,0].mean(axis=1)
            rough=c[f,3].mean(axis=1)
            a=np.where(metal>.66,2,np.where(metal>.23,1,0))
            b=np.where(rough<.28,0,np.where(rough<.55,1,2))
            tags=a*3+b
            for tag in np.unique(tags):
                _,*q=vehicle_lod.subset(x,tags==tag)
                yield ('CarPart.'+str(tag),*q)
        elif m=='CarLens':
            mask=vehicle_lod.tint(x)
            for tag,t in [('Clear',~mask),('Tint',mask)]:
                if np.any(t):
                    _,*q=vehicle_lod.subset(x,t)
                    yield ('CarLens.'+tag,*q)
        else:yield x

def paint(k):
    def apply(q,name,u,color):
        m=name.split('.')[0]
        base=q['pbrMetallicRoughness']
        if m=='CarPart':
            i=int(name.split('.')[-1])
            r=(1,1,1,1,[.025,.41,.87][i//3],[.18,.4,.66][i%3])
        elif m=='CarBody':
            r=(*CLR[k],1.,.29,.27)
        elif m=='CarBlack':r=(.012,.012,.013,1.,.0,.74)
        elif m in ('CarGlass','CarGlassT'):
            r=(.017,.023,.028,.63 if m=='CarGlass' else 1.,0.,.052)
        elif m in ('CarLens','CarLensT'):
            r=(1.,1.,1.,(.14 if name.endswith('Clear') else .63) if m=='CarLens' else 1.,.015,.074)
        elif m in ('CarChrome','CarLampH','CarLampT'):
            r=(1.,1.,1.,1.,.91 if m=='CarChrome' else .05,.105)
        else:raise KeyError(m)
        base.update(baseColorFactor=list(r[:4]),metallicFactor=r[4],roughnessFactor=r[5])
        if r[3]<1.:q.update(alphaMode='BLEND',doubleSided=True)
    return apply

class Assembly:
    def __init__(self,k,level):
        self.b=bytearray()
        self.d=dict(asset=dict(version='2.0',generator='SpeedAwakening / assembled_glb'),
                    scene=0,scenes=[dict(name=k,nodes=[0])],nodes=[],meshes=[],materials=[],
                    buffers=[dict(byteLength=0)],bufferViews=[],accessors=[],animations=[],
                    extensionsUsed=['KHR_materials_clearcoat'])
        self.k=k
        self.world={}
        self.parents={}
        self.index={}
        self.materials={}
        self.node(k,np.zeros(3),None,dict(level=level,units='m',source='Cars/'+k+'/car.json'))

    def node(self,name,pivot,parent=None,extras=None):
        if name in self.index:raise ValueError(name)
        self.index[name]=len(self.d['nodes'])
        self.world[name]=np.asarray(pivot,float)
        self.parents[name]=parent
        self.d['nodes'].append(dict(name=name,extras=extras or {}))

    def add(self,name,items):
        items=list(materials(items))
        doc,b=carglb.document(name,items,self.world[name],preview=paint(self.k))
        d=self.d
        self.b.extend(b'\0'*(-len(self.b)%4))
        base=len(self.b)
        self.b.extend(b)
        start=len(d['bufferViews'])
        for v in doc['bufferViews']:
            v['byteOffset']+=base
            d['bufferViews'].append(v)
        first=len(d['accessors'])
        for a in doc['accessors']:
            a['bufferView']+=start
            d['accessors'].append(a)
        m=doc['meshes'][0]
        for p in m['primitives']:
            mat=doc['materials'][p['material']]
            if mat['name'] not in self.materials:
                self.materials[mat['name']]=len(d['materials'])
                d['materials'].append(mat)
            p['material']=self.materials[mat['name']]
            p['indices']+=first
            p['attributes']={k:a+first for k,a in p['attributes'].items()}
        d['nodes'][self.index[name]]['mesh']=len(d['meshes'])
        d['meshes'].append(m)

    def data(self,x,kind):
        a=np.asarray(x,'<f4')
        self.b.extend(b'\0'*(-len(self.b)%4))
        v=dict(buffer=0,byteOffset=len(self.b),byteLength=a.nbytes)
        self.b.extend(a.tobytes())
        refs=self.d['bufferViews']
        acc=self.d['accessors']
        q=dict(bufferView=len(refs),componentType=5126,count=len(a),type=kind)
        if kind=='SCALAR':
            q.update(min=[float(a.min())],max=[float(a.max())])
        refs.append(v)
        acc.append(q)
        return len(acc)-1

    def track(self,clip,item,times,values,kind='rotation'):
        if len(values)!=len(times):raise ValueError(item)
        inputs=self.data(times,'SCALAR')
        outputs=self.data(values,'VEC4' if kind=='rotation' else 'VEC3')
        clip['channels'].append(dict(sampler=len(clip['samplers']),target=dict(node=self.index[item],path=kind)))
        clip['samplers'].append(dict(input=inputs,output=outputs,interpolation='LINEAR'))

    def save(self,path):
        for name,i in self.index.items():
            parent=self.parents[name]
            if parent is None:continue
            node=self.d['nodes'][i]
            node['translation']=gl(self.world[name]-self.world[parent]).tolist()
            self.d['nodes'][self.index[parent]].setdefault('children',[]).append(i)
        if not self.d['animations']:del self.d['animations']
        path.parent.mkdir(exist_ok=True,parents=True)
        carglb.dump(path,self.d,self.b)

def make(k,J,parts,level):
    builder=Assembly(k,level)
    panels=dict(name='Inspect',samplers=[],channels=[])
    spin=dict(name='Steer_Suspension_Roll',samplers=[],channels=[])
    spec={item['name']:item for item in J['parts']}
    for name,item in spec.items():
        if name not in parts:continue
        parent=item['parent'] or k
        if parent!=k and parent not in parts:raise ValueError((name,parent))
        extras=dict(title=item['title'],file=item['file'])
        if item['axis'] and (level!=2 or name=='PopUp'):
            extras.update(axis=gl(item['axis']).tolist(),open_deg=item['open_deg'])
        builder.node(name,item['pivot'],parent,extras)
        if 'axis' in extras:
            times=np.array([0.,.18,.95,3.,4.,4.35]) if name=='PopUp' else np.array([0.,1.,1.95,2.75,3.45,4.35])
            if 'PopUp' in spec and name=='Hood':times=np.array([0.,.95,1.9,2.45,2.99,4.35])
            angles=np.array([0.,0.,1.,1.,0.,0.])*item['open_deg']
            builder.track(panels,name,times,rotation(item['axis'],angles))
    if panels['channels']:builder.d['animations'].append(panels)
    for axle in J['wheels']:
        for sign in (1.,-1.):
            tag=axle['axle']+('L' if sign>0. else 'R')
            center=np.array([axle['x'],axle['y']*sign,axle['r']])
            lift,steer,rim,cal=[p+tag for p in ('Suspension','Knuckle','Wheel','Caliper')]
            builder.node(lift,center,k,dict(bump_m=axle['bump_m']))
            builder.node(steer,center,lift)
            builder.node(rim,center,steer,dict(file=axle['file']))
            if cal in parts:builder.node(cal,center,steer,dict(file=axle['caliper']))
            times=[0.,1.,2.,3.,4.]
            if tag.startswith('F'):
                builder.track(spin,steer,times,rotation([0,0,1],[0.,32.,0.,-32.,0.]))
            sweep=np.array([0.,.65,-.40,.65,0.])*axle['bump_m']
            builder.track(spin,lift,times,gl(center+sweep[:,None]*[0.,0.,1.]),'translation')
            builder.track(spin,rim,np.linspace(0.,4.,13),rotation([0,1,0],np.linspace(0.,720.,13)))
    builder.d['animations'].append(spin)
    for name,meshes in parts.items():builder.add(name,meshes)
    return builder

def path_of(k,level,dest):
    return Path(dest)/(k+('_LOD'+str(level) if level else '')+'.glb')

def one(k,dest='Models/Assemblies'):
    import modelize
    J,p,w=modelize.load(k)
    body=assemble.pose(J,p)
    for level in (0,1,2):
        groups=vehicle_lod.reduce(body,level)
        front_rear=vehicle_lod.reduce({'Wheel'+ax:r+d for ax,(_,_,_,r,d,_) in zip('FR',w)},level)
        calipers=vehicle_lod.reduce({'Caliper'+ax:c for ax,(_,_,_,_,_,c) in zip('FR',w)},level)
        wheels=[(r,width,y,front_rear['Wheel'+ax],[],calipers.get('Caliper'+ax,[]))
                for ax,(r,width,y,*_) in zip('FR',w)]
        groups.update({n:L for n,L in assemble.wheelparts(J['info'],wheels).items() if L})
        if level==2:
            groups={n:list(vehicle_lod.traffic(x)) for n,x in groups.items()}
        file=path_of(k,level,dest)
        b=make(k,J,groups,level)
        b.save(file)
        readback=carglb.read(file,grouped=True)
        if set(readback)!=set(groups):raise ValueError((k,level,set(groups)^set(readback)))
        expected=sum(len(x[4]) for group in groups.values() for x in group)
        report=mesh_integrity.inspect([x for group in readback.values() for x in group])
        if expected!=report['tris'] or any(report[a] for a in ('invalid_normals','degenerate','wrong_hemisphere')):
            raise ValueError((k,level,report))
        print(k,'LOD',level,expected,'三角面',len(groups),'可见对象',file,flush=True)

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('ids',nargs='*',default=list(CLR))
    a.add_argument('--dest',default='Models/Assemblies')
    opts=a.parse_args()
    for k in opts.ids:one(k,opts.dest)
