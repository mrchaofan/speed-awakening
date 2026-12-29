"""Blender 离线灰模预览：blender -b -P bl_preview.py -- 输出.png npz..."""
import bpy,sys,numpy as np,math
a=sys.argv[sys.argv.index("--")+1:]; out,fs=a[0],a[1:]; bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene
for n,f in enumerate(fs):
    d=np.load(f)
    for r,(rz,oy) in enumerate(((35,0),(215,-3.2))):
        V=d["V"].copy(); V[:,0]-=V[:,0].max()/2; me=bpy.data.meshes.new("m"); me.from_pydata(V.tolist(),[],d["Q"].tolist()); me.shade_smooth(); o=bpy.data.objects.new("m",me); sc.collection.objects.link(o)
        o.rotation_euler=(0,0,math.radians(-rz)); o.location=(n%2*5.4,-(n//2)*6.8+oy,0)
    
nc=min(2,len(fs)); nr=(len(fs)+1)//2; cam=bpy.data.cameras.new("c"); cam.type="ORTHO"; co=bpy.data.objects.new("c",cam); sc.collection.objects.link(co); sc.camera=co
w=nc*5.4; hgt=nr*6.8*.5+1.2; cam.ortho_scale=max(w,hgt); t=math.radians(62); cx=(nc-1)*2.7; cy=-(nr-1)*3.4-1.6; co.location=(cx,cy-60*math.sin(t),.6+60*math.cos(t)); co.rotation_euler=(t,0,0)
sc.render.engine="BLENDER_WORKBENCH"; sh=sc.display.shading; sh.light="MATCAP"; sh.studio_light="metal_carpaint.exr" if False else sh.studio_light; sh.show_cavity=True; sh.color_type="SINGLE"; sh.single_color=(.6,.6,.62)
sc.render.resolution_x=1800; sc.render.resolution_y=int(1800*hgt/w); sc.render.filepath=out; bpy.ops.render.render(write_still=True)
