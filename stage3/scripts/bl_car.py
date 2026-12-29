"""blender -b -P bl_car.py -- id 输出前缀 [r,g,b] [视角...]：从实际零件渲染，支持 Cycles、EEVEE 和灰模审查"""
import bpy,sys,numpy as np,math,os
a=sys.argv[sys.argv.index("--")+1:]; k,out=a[0],a[1]; col=[float(x) for x in(a[2] if len(a)>2 else ".45,.46,.48").split(",")]; views=a[3:] or ["fq","rq"]; NIGHT="night" in views; views=[v for v in views if v!="night"]
root=os.path.abspath("stage3/tex")+"/"; bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene; d=np.load(os.environ.get("ASM_FILE",f"/tmp/asm_{k}.npz"))
def mat(n):
    m=bpy.data.materials.new(n); m.use_nodes=True; t=m.node_tree; b=next(x for x in t.nodes if x.type=="BSDF_PRINCIPLED"); L=t.links.new; N=t.nodes.new
    if os.environ.get("CLAY")=="4":
        # 不创建图像节点，无贴图、AO、法线图、贴花或透明伪装。灯罩玻璃也使用同一实色。
        b.inputs["Base Color"].default_value=(.46,.46,.46,1)
        b.inputs["Metallic"].default_value=0
        b.inputs["Roughness"].default_value=.39
        m.use_backface_culling=True
        return m
    if n=="CarBody":
        def img(s,cs):
            i=N("ShaderNodeTexImage"); i.image=bpy.data.images.load(root+f"T_{k}_{s}.png"); i.image.colorspace_settings.name=cs; i.image.alpha_mode="CHANNEL_PACKED"; return i
        D,Nm,M=img("D","sRGB"),img("N","Non-Color"),img("M","Non-Color"); S=N("ShaderNodeSeparateColor"); L(M.outputs[0],S.inputs[0]); mx=N("ShaderNodeMix"); mx.data_type="RGBA"; mx.inputs[6].default_value=(1,1,1,1); mu=N("ShaderNodeMix"); mu.data_type="RGBA"; mu.blend_type="MULTIPLY"; mu.inputs[0].default_value=1; mu.inputs[7].default_value=(*[c*1.45 for c in col],1); L(D.outputs[0],mu.inputs[6]); k4=N('ShaderNodeMath'); k4.operation='MULTIPLY'; k4.use_clamp=True; k4.inputs[1].default_value=4; L(S.outputs[0],k4.inputs[0]); L(k4.outputs[0],mx.inputs[0]); L(D.outputs[0],mx.inputs[6]); L(mu.outputs[2],mx.inputs[7]); L(mx.outputs[2],b.inputs["Base Color"])
        nm=N("ShaderNodeNormalMap"); nm.inputs[0].default_value=1; L(Nm.outputs[0],nm.inputs[1]); L(nm.outputs[0],b.inputs["Normal"]); r=N("ShaderNodeMapRange"); L(S.outputs[0],r.inputs[0]); r.inputs[4].default_value=.28; 
        r.inputs[3].default_value=.4; L(r.outputs[0],b.inputs["Roughness"]); q=N("ShaderNodeMath"); q.operation="MULTIPLY"; q.inputs[1].default_value=.35; L(S.outputs[0],q.inputs[0]); L(q.outputs[0],b.inputs["Metallic"]); L(S.outputs[0],b.inputs["Coat Weight"])
        if NIGHT: L(D.outputs[0],b.inputs["Emission Color"]); q=N("ShaderNodeMath"); q.operation="MULTIPLY_ADD"; q.inputs[1].default_value=5; L(S.outputs[2],q.inputs[0]); q2=N("ShaderNodeMath"); q2.operation="MULTIPLY"; q2.inputs[1].default_value=2; L(S.outputs[1],q2.inputs[0]); L(q2.outputs[0],q.inputs[2]); L(q.outputs[0],b.inputs["Emission Strength"])
    elif n=="CarPart": 
        v=N("ShaderNodeVertexColor"); v.layer_name="Col"; L(v.outputs[0],b.inputs["Base Color"]); L(v.outputs[1],b.inputs["Roughness"]); u=N("ShaderNodeUVMap"); s=N("ShaderNodeSeparateXYZ"); L(u.outputs[0],s.inputs[0]); L(s.outputs[0],b.inputs["Metallic"])
    elif n=="CarGlass": b.inputs["Base Color"].default_value=(.02,.025,.028,1); b.inputs["Roughness"].default_value=.03; b.inputs["Alpha"].default_value=.72; m.surface_render_method="BLENDED"
    elif n=="CarLens":
        v=N("ShaderNodeVertexColor"); v.layer_name="Col"; L(v.outputs[0],b.inputs["Base Color"]); b.inputs["Roughness"].default_value=.06; m.surface_render_method="BLENDED"
        def M(op,*a):
            q=N("ShaderNodeMath"); q.operation=op
            for i,z in enumerate(a):
                if isinstance(z,(int,float)): q.inputs[i].default_value=z
                else: L(z,q.inputs[i])
            return q.outputs[0]
        u=N("ShaderNodeUVMap"); s=N("ShaderNodeSeparateXYZ"); L(u.outputs[0],s.inputs[0]); U,W=s.outputs[0],s.outputs[1]; pt=M("ROUND",M("DIVIDE",U,10.)); is_=lambda k:M("COMPARE",pt,float(k),.1)
        ab=lambda x,p:M("ABSOLUTE",M("SINE",M("MULTIPLY",x,math.pi/p))); h=M("ADD",M("ADD",M("MULTIPLY",ab(U,.008),is_(1)),M("MULTIPLY",M("ADD",ab(U,.006),ab(W,.006)),M("MULTIPLY",is_(2),.6))),M("MULTIPLY",M("ADD",ab(M("ADD",U,W),.0045),ab(M("SUBTRACT",U,W),.0045)),M("MULTIPLY",is_(3),.6)))
        bp=N("ShaderNodeBump"); bp.inputs["Strength"].default_value=.8; bp.inputs["Distance"].default_value=.002; L(h,bp.inputs["Height"]); L(bp.outputs[0],b.inputs["Normal"])
        c=N("ShaderNodeSeparateColor"); L(v.outputs[0],c.inputs[0]); tint=M("GREATER_THAN",M("SUBTRACT",c.outputs[0],c.outputs[2]),.2); L(M("ADD",M("ADD",.10,M("MULTIPLY",tint,.48)),M("MULTIPLY",h,.10)),b.inputs["Alpha"])
        if NIGHT: L(v.outputs[0],b.inputs["Emission Color"]); L(M("MULTIPLY",v.outputs[1],6.),b.inputs["Emission Strength"])
    elif n in("CarChrome","CarLampH","CarLampT"):
        v=N("ShaderNodeVertexColor"); v.layer_name="Col"; L(v.outputs[0],b.inputs["Base Color"]); b.inputs["Roughness"].default_value=.12; b.inputs["Metallic"].default_value=float(n=="CarChrome"); 
        if NIGHT: L(v.outputs[0],b.inputs["Emission Color"]); b.inputs["Emission Strength"].default_value=dict(CarChrome=1.5,CarLampH=60,CarLampT=6)[n]
    else: b.inputs["Base Color"].default_value=(.008,.008,.009,1); b.inputs["Roughness"].default_value=.75
    if os.environ.get("CLAY") and n in("CarBody","CarBlack"):
        for q in("Base Color","Roughness","Metallic","Coat Weight")+(("Normal",) if os.environ["CLAY"]=="1" else ()):      # CLAY=1 纯几何；CLAY=2 几何＋法线，无颜色贴图
            for l in list(b.inputs[q].links): t.links.remove(l)
        b.inputs["Base Color"].default_value=(.42,.43,.45,1) if n=="CarBody" else (.05,.05,.055,1); b.inputs["Roughness"].default_value=.32; b.inputs["Metallic"].default_value=.25; b.inputs["Coat Weight"].default_value=0
    if os.environ.get("CLAY")=="3" and n=="CarBody":                       # 斑马纹：反射方向上的等宽黑白条，曲面不顺条纹就会折断
        t.nodes.clear(); o=N("ShaderNodeOutputMaterial"); e=N("ShaderNodeEmission"); tc=N("ShaderNodeTexCoord"); sp=N("ShaderNodeSeparateXYZ"); L(tc.outputs["Reflection"],sp.inputs[0]); q=N("ShaderNodeMath"); q.operation="MULTIPLY"; q.inputs[1].default_value=26; L(sp.outputs[2],q.inputs[0]); w=N("ShaderNodeMath"); w.operation="SINE"; L(q.outputs[0],w.inputs[0]); g=N("ShaderNodeMapRange"); g.inputs[1].default_value=-.12; g.inputs[2].default_value=.12; g.inputs[3].default_value=.02; g.inputs[4].default_value=.8; L(w.outputs[0],g.inputs[0]); L(g.outputs[0],e.inputs[0]); L(e.outputs[0],o.inputs[0])
    m.use_backface_culling=True; return m
import json
with open('Models/Cars/'+k+'/car.json') as source:
    spec=json.load(source)['info']
xm=float(spec['L'])*.5
all_positions=[]
for i,n in enumerate(d["names"]):
    V,NN,U,F,Cc=[d[f"{c}{i}"] for c in "VNUFC"]; me=bpy.data.meshes.new(str(n)); me.vertices.add(len(V)); me.vertices.foreach_set("co",V.astype("f4").ravel()); me.loops.add(F.size); me.loops.foreach_set("vertex_index",F.ravel().astype("i4")); me.polygons.add(len(F)); me.polygons.foreach_set("loop_start",np.arange(0,F.size,3)); me.update(calc_edges=True)
    uv=me.uv_layers.new(name="UV"); q=U[F.ravel()].copy(); q[:,1]=1-q[:,1]; uv.data.foreach_set("uv",q.astype("f4").ravel()); c=me.color_attributes.new("Col","FLOAT_COLOR","POINT"); c.data.foreach_set("color",Cc.astype("f4").ravel()); me.polygons.foreach_set("use_smooth",np.ones(len(F),bool)); me.normals_split_custom_set_from_vertices(NN.astype("f4")); me.materials.append(mat(str(n))); o=bpy.data.objects.new(str(n),me); sc.collection.objects.link(o)
    all_positions.append(V)
# 无缝影棚。地板圆滑过渡至背景，避免斜视图顶部出现地面边界。
cyclorama=bpy.data.meshes.new("Cyclorama")
profile=[(0.,-.001),(9.,-.001)]
profile += [(9.+3.5*np.sin(q),3.499-3.5*np.cos(q)) for q in np.linspace(0.,np.pi*.5,21)[1:]]
profile += [(12.50,6.5)]
# 分解机位必需看到全部外移后的零件，影棚在相机之外收口。
if any(v in ('ex','exr') for v in views):
    profile=[(radius*3.,z) for radius,z in profile]
count=96
verts=[(xm,0.,-.001)]
for radius,z in profile[1:]:
    verts.extend([(xm+radius*np.cos(a),radius*np.sin(a),z) for a in np.linspace(0,2*np.pi,count,endpoint=False)])
faces=[(0,1+i,1+(i+1)%count) for i in range(count)]
for layer in range(len(profile)-2):
    a=1+layer*count
    for i in range(count):
        b=(i+1)%count
        faces.append((a+i,a+i+count,a+b+count,a+b))
cyclorama.from_pydata(verts,[],faces)
for face in cyclorama.polygons:face.use_smooth=True
g=cyclorama
m=bpy.data.materials.new("g"); m.use_nodes=True; p=next(x for x in m.node_tree.nodes if x.type=="BSDF_PRINCIPLED"); p.inputs["Base Color"].default_value=(.16,.16,.165,1); p.inputs["Roughness"].default_value=.5; g.materials.append(m); sc.collection.objects.link(bpy.data.objects.new("g",g))
w=bpy.data.worlds.new("w"); sc.world=w; w.use_nodes=True; t=w.node_tree; bg=next(x for x in t.nodes if x.type=="BACKGROUND"); tc=t.nodes.new("ShaderNodeTexCoord"); s=t.nodes.new("ShaderNodeSeparateXYZ"); r=t.nodes.new("ShaderNodeValToRGB"); t.links.new(tc.outputs["Generated"],s.inputs[0]); t.links.new(s.outputs[2],r.inputs[0]); e=r.color_ramp.elements; e[0].position=.0; e[0].color=(.05,.055,.06,1); e[1].position=.55; e[1].color=(.9,.95,1,1); x=r.color_ramp.elements.new(.08); x.color=(.45,.47,.5,1); x=r.color_ramp.elements.new(.12); x.color=(.12,.13,.15,1); t.links.new(r.outputs[0],bg.inputs[0]); bg.inputs[1].default_value=.13 if NIGHT else .8
for loc,en,sz in(((xm+4,5,6),420,4),((xm-5,-4,5),260,4)):
    l=bpy.data.lights.new("l","AREA"); l.energy=en*(.14 if NIGHT else 1); l.size=sz; o=bpy.data.objects.new("l",l); o.location=loc; sc.collection.objects.link(o); import mathutils; o.rotation_euler=(mathutils.Vector((xm,0,.5))-o.location).to_track_quat("-Z","Y").to_euler()
cam=bpy.data.cameras.new("c"); cam.lens=70; co=bpy.data.objects.new("c",cam); sc.collection.objects.link(co); sc.camera=co; sc.render.engine="BLENDER_EEVEE"; sc.eevee.use_raytracing=True; sc.eevee.taa_render_samples=int(os.environ.get("SAMPLES","24")); sc.render.resolution_x=int(os.environ.get("WIDTH","1400")); sc.render.resolution_y=round(sc.render.resolution_x*9/16); sc.view_settings.view_transform="AgX"; sc.view_settings.look="AgX - Medium High Contrast"
import mathutils
if os.getenv("SA_RENDERER","").lower()=="cycles":
    # 后台 Metal 不能分配共享事件时也能稳定检查。Cycles 直接按实际网格做光线追踪。
    sc.render.engine='CYCLES'
    sc.cycles.device='CPU'
    if os.getenv('SA_METAL')=='1':
        prefs=bpy.context.preferences.addons['cycles'].preferences
        prefs.compute_device_type='METAL'
        prefs.refresh_devices()
        for dev in prefs.devices:dev.use=(dev.type=='METAL')
        if not any(dev.use for dev in prefs.devices):raise RuntimeError('未发现 Metal 渲染设备')
        sc.cycles.device='GPU'
    sc.cycles.samples=int(os.environ.get("SAMPLES","12"))
    sc.cycles.max_bounces=4
    sc.cycles.diffuse_bounces=2
    sc.cycles.glossy_bounces=3
    sc.cycles.transparent_max_bounces=6
    sc.cycles.use_denoising=os.environ.get('CLAY') not in ("4","3")
    sc.render.use_persistent_data=True
    if sc.cycles.use_denoising:
        sc.cycles.denoiser='OPENIMAGEDENOISE'
        sc.cycles.denoising_use_gpu=(sc.cycles.device=='GPU' and os.getenv('SA_GPU_DENOISE','1')=='1')
cam.clip_end=650.
P=dict(fq=(7.6,5.0,1.9),rq=(-7.4,5.2,2.2),side=(0,9.8,1.0),front=(9.6,0,1.2),rear=(-9.6,0,1.3),top=(.01,0,11),fc=(4.6,2.6,.9),rc=(-4.4,2.6,1.0))
Z_=dict(pl=((2.6,2.3,1.25),(.75,.72,.98)),fl=((2.6,1.5,.95),(1.95,.62,.66)),rl=((-2.9,1.35,1.0),(-2.1,.55,.75)),hd=((2.9,1.6,1.75),(1.75,.55,.78)),sp=((-2.5,2.1,1.75),(-1.7,.35,.95)),s2=((-3.6,.3,1.5),(-1.7,.1,1.0)))
Z_.update(bonnet=((4.35,2.31,2.92),(1.59,.32,.79)),
          grille=((3.69,.86,.97),(2.055,.04,.58)),
          grille_front=((4.42,0.,.61),(2.06,.0,.573)),
          grille_low=((3.77,1.055,.344),(2.12,.03,.548)),
          grille_open=((3.273,.90,2.47),(1.425,.02,1.520)),
          fascia=((6.56,.0,.851),(2.11,.0,.505)),
          fascia_q=((5.72,2.02,1.245),(1.954,.095,.464)),
          haunch=((-4.09,3.50,2.10),(-1.57,.60,.84)),
          bay=((3.10,1.64,2.98),(1.52,.035,.58)),
          boot=((-3.57,1.12,2.70),(-1.59,.0,.62)),
          panel=((.28,-2.9,1.54),(.26,.80,.75)),
          driver=((-1.00,.25,1.14),(.86,.26,.75)))
def camera(eye,aim,ortho=False):
    co.location=mathutils.Vector(eye)
    direction=mathutils.Vector(aim)-co.location
    co.rotation_euler=direction.to_track_quat('-Z','Y').to_euler()
    cam.type='ORTHO' if ortho else 'PERSP'
    if ortho:cam.ortho_scale=ortho
def fit_whole(fill=.89):
    # 用全部零件的实际投影框构图，含后翼、打开的盖板及爆炸图中外移的轮组。
    # 保留焦距，沿光轴移动。三次重新居中可收敛到画面中央。
    R=np.asarray(co.rotation_euler.to_matrix(),float)
    eye=np.array(co.location,dtype=float)
    p=np.einsum('ij,jk->ik',np.vstack(all_positions)-eye,R)
    half=np.array([1.,sc.render.resolution_y/sc.render.resolution_x])*cam.sensor_width/(2.*cam.lens)
    shift=np.zeros(3)
    for _ in range(5):
        proj=p[:,:2]/np.maximum(-p[:,2:],.10)
        delta=np.zeros(3)
        delta[:2]=(proj.min(0)+proj.max(0))*.5*np.median(-p[:,2])
        p-=delta
        delta[2]=np.max(np.abs(p[:,:2])/(half*fill)+p[:,2:])
        p[:,2]-=delta[2]
        shift+=delta
    co.location=mathutils.Vector(eye+R.dot(shift))
def shot(v):
    cam.lens=70
    cam.clip_start=.062
    if v=='driver':
        xd=spec['ws'][1]-.42
        sign=-1 if k in ('ae86','r34','supra','fd3s','nsx','evo9','r35') else 1
        xs=max(spec['bl'][0]+.55,xd-(.742 if k in ('e46gtr','p993','f40') else .705))
        ys=sign*spec['yl']*.48
        eye=min(spec['zTm']-.15,spec['zbelt']+.21)
        camera((xs-.115,ys,eye),(xd+.52,ys*.79,spec['zbelt']-.066))
        cam.lens=24
        cam.clip_start=.018
        # 演示座椅视角下方向盘和仪表台的实际遮挡，近距离补光放在眼点后侧。
        fill=bpy.data.lights.new('CabinFill','AREA')
        fill.energy=6.0
        fill.size=.28
        lamp=bpy.data.objects.new('CabinFill',fill)
        sc.collection.objects.link(lamp)
        lamp.location=(xs-.135,ys*.57,eye+.035)
        lamp.rotation_euler=(mathutils.Vector((xd,ys*.44,spec['zbelt']-.12))-lamp.location).to_track_quat('-Z','Y').to_euler()
    elif v in ('side','top','front','rear'):
        x=1 if v=='front' else -1 if v=='rear' else 0
        # 侧视沿 -Y 观察，车头朝右。俯视为车头朝右、车左向上。
        if v=='top':
            camera((xm,0,10),(xm,0,0),5.25)
            co.rotation_euler=(0,0,0)
        elif v=='side':camera((xm,-7.,.76),(xm,0,.76),5.25)
        else:camera((xm+x*7.,0,.76),(xm,0,.76),3.14)
    elif v=='valance':
        camera((xm-5.98,1.79,.49),(xm-2.10,0,.445))
    elif v in Z_:
        a_,b_=[(xm+q[0],q[1],q[2]) for q in Z_[v]]
        camera(a_,b_)
    elif v in ('ex','op','exr','opr'):
        sign=-1 if v in ('exr','opr') else 1
        ext=v.startswith('ex')
        camera((xm+sign*(12.4 if ext else 9.85),10.4 if ext else 7.12,7.1 if ext else 4.8),(xm,0,1.12 if ext else .95))
    else:
        a=P[v]
        camera((xm+a[0],a[1],a[2]),(xm+(1.3 if v=='fc' else -1.3 if v=='rc' else 0),0,.58))
    if v in ('fq','rq','op','opr','ex','exr'):fit_whole(.90 if not v.startswith('ex') else .92)
    sc.render.filepath=f'{out}_{v}.png'
    bpy.ops.render.render(write_still=True)
for v in views:shot(v)
