"""用 Blender 自带 glTF 导入器读 Models/Cars/{车}/*.glb 拼装，验证零件模型可独立使用。
blender -b -P bl_parts.py -- 车 输出 姿态(close|open|explode)"""
import bpy,sys,json,math,mathutils
k,out,pose=sys.argv[sys.argv.index("--")+1:]; d=f"Models/Cars/{k}/"; J=json.load(open(d+"car.json")); bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene
C=mathutils.Matrix(((0,-1,0),(1,0,0),(0,0,1))).to_4x4()      # Blender 导入后 glTF(X左,Y上,Z前) → (X左,-Y前,Z上)
def mt(n,c,r,m=0,a=1):
    x=bpy.data.materials.new(n); x.use_nodes=True; b=next(q for q in x.node_tree.nodes if q.type=="BSDF_PRINCIPLED"); b.inputs["Base Color"].default_value=(*c,1); b.inputs["Roughness"].default_value=r; b.inputs["Metallic"].default_value=m; b.inputs["Alpha"].default_value=a; return x
M=dict(CarBody=mt("b",(.46,.47,.49),.3,.2),CarGlass=mt("g",(.05,.06,.07),.05,0,.3),CarLens=mt("l",(.7,.7,.7),.1,0,.2),CarBlack=mt("k",(.03,.03,.033),.7),CarPart=mt("p",(.2,.2,.21),.45),O=mt("o",(.5,.5,.5),.2,.6))
def imp(f):
    bpy.ops.object.select_all(action="DESELECT"); bpy.ops.import_scene.gltf(filepath=f); o=[x for x in bpy.context.selected_objects if x.type=="MESH"][0]
    for s in o.material_slots: s.material=M.get(s.material.name.split(".")[0].split("_")[0],M["O"])
    o.rotation_mode="QUATERNION"; return o
ax=lambda v:mathutils.Vector((v[1],-v[0],v[2]))
EX=dict(Hood=(.5,0,.9),Trunk=(-.6,0,.8),BumperF=(1.,0,0),BumperR=(-1.,0,0),LampF=(.7,0,.45),LampR=(-.7,0,.45),PopUp=(.4,0,.8),Glass=(0,0,1.0),Spoiler=(-.8,0,1.1),Floor=(0,0,-.0),Engine=(.1,0,.35))
info=J["info"]; xm=sum(info["wx"])/2
for p in J["parts"]:
    if p["optional"] : continue
    o=imp(d+p["file"]); n=p["name"]
    if pose=="open" and p["open_deg"]: o.rotation_quaternion=mathutils.Quaternion(ax(p["axis"]),math.radians(p["open_deg"]))@o.rotation_quaternion
    if pose=="explode":
        s=1 if p["pivot"][1]>0 else -1; v=EX.get(n,(0,s*.95,0) if n[:4]=="Door" else (.35,s*.8,0) if n[:6]=="Fender" else (0,s*.75,-.0) if n[:5]=="Skirt" else (.1,s*1.3,.1) if n[:6]=="Mirror" else (0,0,0)); o.location+=ax(v)
for w in J["wheels"]:
    for s in(1,-1):
        for f in(w["file"],w["caliper"]):
            o=imp(d+f); o.location=ax((w["x"],s*(w["y"]+(.9 if pose=="explode" and f==w["file"] else 0)),w["r"])); o.scale=(s,1,1)
g=bpy.data.meshes.new("g"); g.from_pydata([(-40,-40,0),(40,-40,0),(40,40,0),(-40,40,0)],[],[(0,1,2,3)]); g.materials.append(mt("gr",(.16,.16,.165),.5)); sc.collection.objects.link(bpy.data.objects.new("g",g))
w=bpy.data.worlds.new("w"); sc.world=w; w.use_nodes=True; b=next(x for x in w.node_tree.nodes if x.type=="BACKGROUND"); b.inputs[0].default_value=(.45,.48,.52,1); b.inputs[1].default_value=.55
for loc,en,sx,sy in((( .5,-xm-2,5),260,.5,6),((4,-xm-3,4),260,.5,5),((-4,-xm+4,4),200,.5,5)):      # 条形灯，看反射是否连续
    l=bpy.data.lights.new("l","AREA"); l.energy=en; l.shape="RECTANGLE"; l.size=sx; l.size_y=sy; o=bpy.data.objects.new("l",l); o.location=loc; o.rotation_euler=(mathutils.Vector((0,-xm,.5))-o.location).to_track_quat("-Z","Y").to_euler(); sc.collection.objects.link(o)
cam=bpy.data.cameras.new("c"); cam.lens=62; co=bpy.data.objects.new("c",cam); sc.collection.objects.link(co); sc.camera=co; sc.render.engine="BLENDER_EEVEE"; sc.eevee.use_raytracing=True; sc.eevee.taa_render_samples=24; sc.render.resolution_x=1400; sc.render.resolution_y=788
r=1.45 if pose=="explode" else 1.12; co.location=ax((xm+5.6*r,5.0*r,2.6*r)); co.rotation_euler=(mathutils.Vector((0,-xm,.55))-co.location).to_track_quat("-Z","Y").to_euler(); sc.render.filepath=out; bpy.ops.render.render(write_still=True)
