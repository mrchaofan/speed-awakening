"""正交渲染零件编号图：blender -b -P bl_ids.py -- 车...  → /tmp/id_{车}_{视图}.png（R 通道=编号*8）"""
import bpy,sys,json,math
IDN=["Hood","Door","Trunk","Glass","LampF","LampR","Fender","Bumper","Body","Skirt","Mirror","Spoiler","PopUp","Floor","Wheel","Grille"]
for k in sys.argv[sys.argv.index("--")+1:]:
    bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene; d=f"Models/Cars/{k}/"; J=json.load(open(d+"car.json")); M={}
    def mt(i):
        if i not in M:
            m=bpy.data.materials.new(f"id{i}"); m.use_nodes=True; t=m.node_tree; t.nodes.clear(); e=t.nodes.new("ShaderNodeEmission"); o=t.nodes.new("ShaderNodeOutputMaterial"); e.inputs[0].default_value=(i*8/255,)*3+(1,); t.links.new(e.outputs[0],o.inputs[0]); M[i]=m
        return M[i]
    for p in J["parts"]:
        if p["optional"] or p["name"] in("Interior","Engine","Floor"): continue
        bpy.ops.object.select_all(action="DESELECT"); bpy.ops.import_scene.gltf(filepath=d+p["file"]); o=[x for x in bpy.context.selected_objects if x.type=="MESH"][0]; b=next((i for i,q in enumerate(IDN) if p["name"].startswith(q)),8)+1
        for s in o.material_slots: s.material=mt(4 if s.material.name.startswith("CarGlass") else b)
    C=bpy.data.cameras.new("c"); C.type="ORTHO"; co=bpy.data.objects.new("c",C); sc.collection.objects.link(co); sc.camera=co; sc.render.engine="BLENDER_WORKBENCH" if False else "BLENDER_EEVEE"; sc.eevee.taa_render_samples=1; sc.render.filter_size=0.01; sc.view_settings.view_transform="Raw"; sc.render.dither_intensity=0; sc.world=bpy.data.worlds.new("w"); sc.world.use_nodes=True; next(n for n in sc.world.node_tree.nodes if n.type=="BACKGROUND").inputs[0].default_value=(0,0,0,1)
    pi=math.pi; b=lambda x,y,z:(y,-x,z)      # 车坐标 → Blender（glTF 导入后）
    P=580.; V=dict(side=(2760,1000,((1380-30)/P,-9,(900-500)/P),(pi/2,0,pi/2+pi/2-pi/2)),top=(2760,1048,((1380-30)/P,(1920-1524)/P,9),None),front=(1336,1000,(9,0,(900-500)/P),None),rear=(1336,1048,(-9,0,(1900-1524)/P),None))
    import mathutils
    AX=dict(side=((1,0,0),(0,0,1)),top=((1,0,0),(0,1,0)),front=((0,1,0),(0,0,1)),rear=((0,-1,0),(0,0,1)))
    for v,(w,h,c,_) in V.items():
        r,u=[mathutils.Vector(b(*q)) for q in AX[v]]; f=r.cross(u); co.matrix_world=mathutils.Matrix(((r.x,u.x,f.x,0),(r.y,u.y,f.y,0),(r.z,u.z,f.z,0),(0,0,0,1))); co.location=b(*c); C.ortho_scale=max(w,h)/P; sc.render.resolution_x=w//2; sc.render.resolution_y=h//2; sc.render.filepath=f"/tmp/id_{k}_{v}.png"; bpy.ops.render.render(write_still=True)
