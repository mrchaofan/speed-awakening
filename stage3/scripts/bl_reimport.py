"""真实 Blender 导入测试。Blender -b --factory-startup --python-exit-code 1 -P stage3/scripts/bl_reimport.py -- [车型...]"""
from pathlib import Path
import bpy,sys,json,math
from mathutils import Matrix, Vector, Quaternion

def world(p):
    return Vector((p[1],-p[0],p[2]))

def transform(p,axis=None,angle=0.):
    result=Matrix.Translation(world(p))
    if axis is not None:result=result @ Quaternion(world(axis),math.radians(angle)).to_matrix().to_4x4()
    return result

def one(folder,meta,k,level):
    file=folder/(k+('_LOD'+str(level) if level else '')+'.glb')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if bpy.ops.import_scene.gltf(filepath=str(file.resolve()))!={'FINISHED'}:raise RuntimeError(str(file))
    scene=bpy.context.scene
    objects=scene.objects
    groups={obj.name:obj for obj in objects if obj.type=='MESH'}
    if any(len(o.data.materials)==0 or len(o.data.polygons)==0 for o in groups.values()):raise ValueError('缺少材质或网格')
    spec={p['name']:p for p in meta['parts'] if not p['optional'] and not (level==2 and p['name'] in ('Engine','Interior'))}
    expected=set(spec)
    parents={n:p['parent'] or k for n,p in spec.items()}
    for a in meta['wheels']:
        for side in ('L','R'):
            tag=a['axle']+side
            parents['Suspension'+tag]=k
            parents['Knuckle'+tag]='Suspension'+tag
            for q in (['Wheel','Caliper'] if level<2 else ['Wheel']):
                expected.add(q+tag)
                parents[q+tag]='Knuckle'+tag
    if set(groups)!=expected:raise ValueError((k,level,set(groups)^expected))
    for name,parent in parents.items():
        if objects[name].parent is None or objects[name].parent.name!=parent:
            raise ValueError(('层级错误',name,parent))
    # 每个节点只在一个动作中出现。导入器将其它动作放在静音的 NLA 轨道，逐一唤起。
    clips=set()
    for ob in objects:
        ad=ob.animation_data
        if not ad:continue
        for tr in ad.nla_tracks:
            if not tr.strips:continue
            strip=tr.strips[0]
            clips.add(strip.action.name)
            if ad.action!=strip.action:
                ad.action=strip.action
                ad.action_slot=strip.action_slot
    results=[]
    for seconds,unfold,flip,wheel_angle,steer,travel in [
             (0.,0.,0.,0.,0.,0.),(1.,0.,1.,180.,32.,.65),(2.,1.,1.,360.,0.,-.40),
             (4.45,0.,0.,720.,0.,0.)]:
        # 1 秒时，单独的升灯动画结束，翻罩已开始抬起的车型另算过渡角。
        if level==2:unfold=0.
        fr=round(seconds*scene.render.fps/scene.render.fps_base)
        scene.frame_set(fr)
        def pose(name):
            p=spec[name]
            if name=='PopUp':a=flip
            elif level!=2 and name=='Hood' and seconds==1. and 'PopUp' in spec:
                # 插值的具体实现因 glTF 导入器而异，使用本地实际姿态验证子件跟随。
                a=0.
            else:a=unfold
            q=transform(p['pivot'],p['axis'],a*p['open_deg'])
            if p['parent']:
                parent=p['parent']
                return pose(parent) @ transform(spec[parent]['pivot']).inverted() @ q
            return q
        check={n:pose(n) for n in spec}
        if seconds==1. and level!=2 and 'PopUp' in spec:
            # 按帧测试两端和全开。运动中间只比较灯盒相对铰接上级的旋转。
            children={n for n,p in spec.items() if n=='Hood' or p['parent']=='Hood'}
            for n in children:
                if n!='PopUp':del check[n]
            if 'PopUp' in children:
                check['PopUp']=objects['Hood'].matrix_world @ transform(spec['Hood']['pivot']).inverted() @ transform(spec['PopUp']['pivot'],spec['PopUp']['axis'],spec['PopUp']['open_deg'])
        for a in meta['wheels']:
            for suffix,sign in [('L',1),('R',-1)]:
                tag=a['axle']+suffix
                center=[a['x'],sign*a['y'],a['r']+a['bump_m']*travel]
                lift=transform(center)
                knuckle=transform(center,[0,0,1],steer if tag[0]=='F' else 0.)
                check['Suspension'+tag]=lift
                check['Knuckle'+tag]=knuckle
                check['Wheel'+tag]=knuckle @ transform((0,0,0),[0,1,0],wheel_angle)
                if level<2:check['Caliper'+tag]=knuckle
        errors=[]
        for n,m in check.items():
            measured=objects[n].matrix_world
            mm=(measured.translation-m.translation).length*1000
            d=measured.to_quaternion().rotation_difference(m.to_quaternion())
            deg=math.degrees(2*math.atan2(Vector((d.x,d.y,d.z)).length,abs(d.w)))
            errors.append((n,mm,deg))
        top=max(errors,key=lambda e:max(e[1],e[2]))
        results.append(dict(frame=fr,objects=len(check),max_mm=max(q[1] for q in errors),max_deg=max(q[2] for q in errors)))
        if top[1]>.02 or top[2]>.02:raise ValueError((k,level,fr,'变换不符',top,sorted(errors,key=lambda x:-x[2])[:3]))
    return dict(meshes=len(groups),triangles=sum(len(o.data.loop_triangles) for o in groups.values()),materials=len(bpy.data.materials),
                clips=sorted(clips),tests=results)

if __name__=='__main__':
    keys=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
    dst=Path('stage3/验收/Blender')
    dst.mkdir(exist_ok=True,parents=True)
    for k in keys or sorted(p.name for p in Path('Models/Cars').iterdir() if (p/'car.json').exists()):
        j=json.loads(Path('Models/Cars',k,'car.json').read_text())
        result=dict(blender=bpy.app.version_string,levels=[one(Path('Models/Assemblies'),j,k,i) for i in range(3)])
        (dst/(k+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=1)+'\n')
        print('GLB_CHECK',k,[a['triangles'] for a in result['levels']],flush=True)
