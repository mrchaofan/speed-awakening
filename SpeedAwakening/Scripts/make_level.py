"""生成 M_Greybox 材质与 Greybox 关卡。用法：UnrealEditor-Cmd <uproject> -run=pythonscript -script=<本文件>"""
import unreal as u
AT=u.AssetToolsHelpers.get_asset_tools(); ME=u.MaterialEditingLibrary; EA=u.EditorAssetLibrary
P="/Game/Greybox/M_Greybox"
if "-remat" in u.SystemLibrary.get_command_line().lower() and EA.does_asset_exist(P): EA.delete_asset(P)   # 材质定义改动后加 -ReMat 重建
if not EA.does_asset_exist(P):
    m=AT.create_asset("M_Greybox","/Game/Greybox",u.Material,u.MaterialFactoryNew())
    m.set_editor_property("two_sided",True)
    m.set_editor_property("used_with_instanced_static_meshes",True)
    c=ME.create_material_expression(m,u.MaterialExpressionVectorParameter,-700,0); c.set_editor_property("parameter_name","Color"); c.set_editor_property("default_value",u.LinearColor(.4,.4,.4,1))
    g=ME.create_material_expression(m,u.MaterialExpressionScalarParameter,-700,220); g.set_editor_property("parameter_name","Grid")
    w=ME.create_material_expression(m,u.MaterialExpressionWorldPosition,-700,330)
    x=ME.create_material_expression(m,u.MaterialExpressionCustom,-350,0)
    x.set_editor_property("output_type",u.CustomMaterialOutputType.CMOT_FLOAT3)
    x.set_editor_property("code","float3 g=abs(frac(WP/1000.0)-0.5); float l=step(0.488,max(g.x,max(g.y,g.z))); return C.rgb*(1.0+Grid*0.55*l);")
    I=[]
    for n in("C","Grid","WP"):
        i=u.CustomInput(); i.set_editor_property("input_name",n); I.append(i)
    x.set_editor_property("inputs",I)
    ME.connect_material_expressions(c,"",x,"C"); ME.connect_material_expressions(g,"",x,"Grid"); ME.connect_material_expressions(w,"",x,"WP")
    ME.connect_material_property(x,"",u.MaterialProperty.MP_BASE_COLOR)
    e=ME.create_material_expression(m,u.MaterialExpressionScalarParameter,-700,450); e.set_editor_property("parameter_name","Glow")
    y=ME.create_material_expression(m,u.MaterialExpressionCustom,-350,450); y.set_editor_property("output_type",u.CustomMaterialOutputType.CMOT_FLOAT3)
    y.set_editor_property("code","float3 g=abs(frac(WP/1000.0)-0.5); float l=step(0.488,max(g.x,max(g.y,g.z))); return C.rgb*Glow*lerp(1.0,l,Grid);")
    I2=[]
    for n in("C","Grid","WP","Glow"):
        i=u.CustomInput(); i.set_editor_property("input_name",n); I2.append(i)
    y.set_editor_property("inputs",I2)
    for a_,n_ in((c,"C"),(g,"Grid"),(w,"WP"),(e,"Glow")): ME.connect_material_expressions(a_,"",y,n_)
    ME.connect_material_property(y,"",u.MaterialProperty.MP_EMISSIVE_COLOR)
    r=ME.create_material_expression(m,u.MaterialExpressionConstant,-350,250); r.set_editor_property("r",.85); ME.connect_material_property(r,"",u.MaterialProperty.MP_ROUGHNESS)
    ME.recompile_material(m); EA.save_asset(P)
L=u.get_editor_subsystem(u.LevelEditorSubsystem); A=u.get_editor_subsystem(u.EditorActorSubsystem)
M="/Game/Maps/Greybox"
if EA.does_asset_exist(M): L.load_level(M); [A.destroy_actor(a) for a in A.get_all_level_actors() if not isinstance(a,(u.WorldSettings,u.Brush))]
else: L.new_level(M)
def sp(c,z=0,r=u.Rotator(0,0,0)): return A.spawn_actor_from_class(c,u.Vector(0,0,z),r)
b=sp(u.SAWorldBuilder); b.set_editor_property("base_material",u.load_asset(P)); b.set_actor_label("灰盒世界")
BAD=[]
def setp(o,**k):
    for n,x in k.items():
        try: o.set_editor_property(n,x)
        except Exception as e: BAD.append((o.get_class().get_name() if hasattr(o,"get_class") else type(o).__name__,n,str(e)[:120]))
def comp(a,c): return a.get_component_by_class(c)
s=comp(sp(u.DirectionalLight,30000,u.Rotator(roll=0,pitch=-42,yaw=-60)),u.DirectionalLightComponent)
s.set_mobility(u.ComponentMobility.MOVABLE); setp(s,intensity=6.0,atmosphere_sun_light=True,dynamic_shadow_distance_movable_light=30000.0)
sp(u.SkyAtmosphere)
k=comp(sp(u.SkyLight,30000),u.SkyLightComponent); k.set_mobility(u.ComponentMobility.MOVABLE); setp(k,real_time_capture=True,intensity=1.4)
setp(comp(sp(u.ExponentialHeightFog),u.ExponentialHeightFogComponent),fog_density=.012)
v=sp(u.PostProcessVolume); st=v.get_editor_property("settings")
setp(st,override_auto_exposure_method=True,auto_exposure_method=u.AutoExposureMethod.AEM_MANUAL,override_auto_exposure_apply_physical_camera_exposure=True,auto_exposure_apply_physical_camera_exposure=False,override_auto_exposure_bias=True,auto_exposure_bias=0.0)
setp(v,unbound=True,settings=st)
sp(u.PlayerStart,20000)
ok=L.save_current_level(); u.log_warning("SA_LEVEL ok=%s 未生效属性=%s"%(ok,BAD))
if not ok: raise RuntimeError("关卡保存失败")
