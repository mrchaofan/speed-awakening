"""正交四视图：blender -b -P bl_ortho.py -- id 颜色 输出.png  （与参考图同比例，便于叠图比型）"""
import sys,re; A0=sys.argv[sys.argv.index("--")+1:]; S=open("/Users/mi/Desktop/chongqing_racing/stage3/scripts/bl_car.py").read(); S=S[:S.index("import mathutils\nP=dict(")]
sys.argv=sys.argv[:sys.argv.index("--")+1]+[A0[0],"/tmp/o",A0[1]]; exec(S); import mathutils
o=bpy.data.objects["g"]; bpy.data.objects.remove(o); cam.type="ORTHO"; cam.ortho_scale=5.2; sc.render.resolution_x=1560; sc.render.resolution_y=600; bg.inputs[1].default_value=1.0
for n,p,t in(("side",(xm,-12,.72),(xm,0,.72)),("top",(xm,0,12),(xm,0,0)),("front",(xm+12,0,.72),(xm,0,.72)),("rear",(xm-12,0,.72),(xm,0,.72))):
    co.location=p; co.rotation_euler=(mathutils.Vector(t)-mathutils.Vector(p)).to_track_quat("-Z","Y").to_euler() if n!="top" else (0,0,0); sc.render.filepath=f"{A0[2]}_{n}.png"; bpy.ops.render.render(write_still=True)
