"""夜里的女鬼：Tsukimi.glb（约 101 万三角面，原样不减）→ /Game/Ghost/SM_Ghost，开 Nanite；材质照 glTF 的颜色、粗糙度与贴图重做，多一个显形开关 Show（0 几乎不反光、只剩黑影，1 正常反光；没有自发光）。用法 ue.sh ghost [glb 路径]。可重复运行。"""
import unreal as u, json, struct, os
SRC=os.environ.get("GHOST_GLB","/Users/mi/Desktop/Tsukimi2/Tsukimi.glb"); D="/Game/Ghost"; EA=u.EditorAssetLibrary; ME=u.MaterialEditingLibrary; AT=u.AssetToolsHelpers.get_asset_tools(); X=u.MaterialProperty; log=lambda s:u.log("SA_GHOST "+s)
b=open(SRC,"rb").read(); n=struct.unpack("<I",b[12:16])[0]; J=json.loads(b[20:20+n]); tri=sum(J["accessors"][p["indices"]]["count"]//3 for m in J["meshes"] for p in m["primitives"])
if not EA.does_asset_exist(D+"/SM_Ghost"):
    P=u.InterchangeGenericAssetsPipeline(); P.common_meshes_properties.set_editor_property("force_all_mesh_as_type",u.InterchangeForceMeshType.IFMT_STATIC_MESH); P.mesh_pipeline.set_editor_property("combine_static_meshes_behavior",u.InterchangeCombineStaticMeshesBehavior.ALL); P.mesh_pipeline.set_editor_property("collision",False); P.mesh_pipeline.set_editor_property("build_nanite",True); P.common_meshes_properties.set_editor_property("recompute_normals",False)
    P.material_pipeline.texture_pipeline.set_editor_property("allow_non_power_of_two",True); I=u.InterchangeManager.get_interchange_manager_scripted(); S=u.InterchangeManager.create_source_data(SRC); A=u.ImportAssetParameters(); A.set_editor_property("is_automated",True); A.set_editor_property("override_pipelines",[u.SoftObjectPath(P.get_path_name())]); ok=I.import_asset(D+"/Raw",S,A); log("导入 %s"%ok)
AL=[u.load_asset(p.split(".")[0]) for p in EA.list_assets(D,recursive=True)]; TX={a.get_name():a for a in AL if isinstance(a,u.Texture2D)}; log("贴图 %s"%{k:(t.blueprint_get_size_x(),t.blueprint_get_size_y()) for k,t in TX.items()})
SM=[a for a in AL if isinstance(a,u.StaticMesh)]; assert len(SM)==1,[a.get_name() for a in SM]
if SM[0].get_name()!="SM_Ghost": EA.rename_asset(SM[0].get_path_name().split(".")[0],D+"/SM_Ghost"); SM=[u.load_asset(D+"/SM_Ghost")]
m=SM[0]; W=u.load_asset("/Engine/EngineResources/WhiteSquareTexture"); FN=u.load_asset("/Engine/EngineMaterials/FlatNormal")
# 母材质：颜色×贴图、粗糙度、金属度、法线；Show 为 0 时颜色压到近黑、无高光，是一团黑影；为 1 时照原材质正常反光
MP=D+"/M_Ghost"; g=u.load_asset(MP) if EA.does_asset_exist(MP) else AT.create_asset("M_Ghost",D,u.Material,u.MaterialFactoryNew()); ME.delete_all_material_expressions(g); g.set_editor_property("two_sided",True); g.set_editor_property("used_with_nanite",True); bad=0
def E(c,y,**k): x=ME.create_material_expression(g,c,-900,y); [x.set_editor_property(a,b) for a,b in k.items()]; return x
def L(a,b,i,o=""):
    global bad
    if not ME.connect_material_expressions(a,o,b,i): bad+=1; u.log_warning("SA_GHOST 连线失败 "+i)
def O(a,pr):
    global bad
    if not ME.connect_material_property(a,"",pr): bad+=1
ST=u.MaterialSamplerType; t=E(u.MaterialExpressionTextureSampleParameter2D,0,parameter_name="Tex",texture=W,sampler_type=ST.SAMPLERTYPE_COLOR); c=E(u.MaterialExpressionVectorParameter,250,parameter_name="Color",default_value=u.LinearColor(1,1,1,1)); nr=E(u.MaterialExpressionTextureSampleParameter2D,500,parameter_name="Nrm",texture=FN,sampler_type=ST.SAMPLERTYPE_NORMAL)
r=E(u.MaterialExpressionScalarParameter,750,parameter_name="Rough",default_value=.5); mt=E(u.MaterialExpressionScalarParameter,850,parameter_name="Metal",default_value=0); gl=E(u.MaterialExpressionScalarParameter,950,parameter_name="Show",default_value=0,use_custom_primitive_data=True,primitive_data_index=0)
bc=E(u.MaterialExpressionMultiply,100); L(t,bc,"A","RGB"); L(c,bc,"B"); one=E(u.MaterialExpressionConstant,1050,r=1.0); dk=E(u.MaterialExpressionConstant,1100,r=.006); hf=E(u.MaterialExpressionConstant,1150,r=.5)
k0=E(u.MaterialExpressionLinearInterpolate,1200); L(dk,k0,"A"); L(one,k0,"B"); L(gl,k0,"Alpha"); b2=E(u.MaterialExpressionMultiply,150); L(bc,b2,"A"); L(k0,b2,"B"); r2=E(u.MaterialExpressionLinearInterpolate,760); L(one,r2,"A"); L(r,r2,"B"); L(gl,r2,"Alpha")
m2=E(u.MaterialExpressionMultiply,860); L(mt,m2,"A"); L(gl,m2,"B"); s2=E(u.MaterialExpressionMultiply,960); L(hf,s2,"A"); L(gl,s2,"B")
O(b2,X.MP_BASE_COLOR); O(r2,X.MP_ROUGHNESS); O(m2,X.MP_METALLIC); O(s2,X.MP_SPECULAR); O(nr,X.MP_NORMAL); ME.recompile_material(g); EA.save_loaded_asset(g)
# 逐槽照 glTF 填
key=lambda x:"".join(ch for ch in x if ch.isalnum()); JM={key(x["name"]):x for x in J["materials"]}; IM=J["images"]; miss=0
NMC=u.TextureCompressionSettings.TC_NORMALMAP   # 发丝图同时当颜色和法线用，引擎导入成两份，按压缩类型区分
def tex(i,nrm=False): n=IM[J["textures"][i]["source"]]["name"]; h=[v for k,v in TX.items() if key(k) in (key(n),key(n)+"1") and (v.get_editor_property("compression_settings")==NMC)==nrm]; assert len(h)==1,(n,list(TX)); return h[0]
SL=list(m.static_materials)
for i,x in enumerate(SL):
    n=str(x.material_slot_name); j=JM.get(key(n)) or next((v for k,v in JM.items() if key(n).endswith(k)),None)
    if not j: miss+=1; log("槽没对上 "+n); continue
    pb=j["pbrMetallicRoughness"]; a="MI_Ghost_%02d"%J["materials"].index(j); mi=u.load_asset(D+"/"+a) if EA.does_asset_exist(D+"/"+a) else AT.create_asset(a,D,u.MaterialInstanceConstant,u.MaterialInstanceConstantFactoryNew()); ME.set_material_instance_parent(mi,g)
    f=pb.get("baseColorFactor",[1,1,1,1]); ME.set_material_instance_vector_parameter_value(mi,"Color",u.LinearColor(*f)); ME.set_material_instance_scalar_parameter_value(mi,"Rough",pb.get("roughnessFactor",1)); ME.set_material_instance_scalar_parameter_value(mi,"Metal",pb.get("metallicFactor",1))
    if "baseColorTexture" in pb: ME.set_material_instance_texture_parameter_value(mi,"Tex",tex(pb["baseColorTexture"]["index"]))
    if "normalTexture" in j: nt=tex(j["normalTexture"]["index"],True); ME.set_material_instance_texture_parameter_value(mi,"Nrm",nt)
    ME.update_material_instance(mi); EA.save_loaded_asset(mi); m.set_material(i,mi)
ns=m.get_editor_property("nanite_settings"); ns.enabled=True; ns.keep_percent_triangles=1; ns.trim_relative_error=0; m.set_editor_property("nanite_settings",ns); EA.save_loaded_asset(m)
# 灯头发光材质：与 M_Glow 相同，只多“Red 半径内闪烁、熄灭、变红”。只换路灯网格那一槽；重跑 ue.sh city 之后要再跑一次本脚本
def new(n,cls,fac): return u.load_asset(D+"/"+n) if EA.does_asset_exist(D+"/"+n) else AT.create_asset(n,D,cls,fac)
mpc=new("MPC_Ghost",u.MaterialParameterCollection,u.MaterialParameterCollectionFactoryNew())
if not len(mpc.get_editor_property("vector_parameters")): v=u.CollectionVectorParameter(); v.set_editor_property("parameter_name","Red"); v.set_editor_property("default_value",u.LinearColor(0,0,0,0)); mpc.set_editor_property("vector_parameters",[v]); EA.save_loaded_asset(mpc)
g=new("M_GhostLamp",u.Material,u.MaterialFactoryNew()); ME.delete_all_material_expressions(g); [g.set_editor_property(k,True) for k in ("used_with_instanced_static_meshes","used_with_nanite")]
def cp(c,n,y): x=E(u.MaterialExpressionCollectionParameter,y); x.set_editor_property("collection",c); x.set_editor_property("parameter_name",n); return x
def cus(code,y,**I):
    x=E(u.MaterialExpressionCustom,y,output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,code=code); q=[]
    for k in I: i=u.CustomInput(); i.set_editor_property("input_name",k); q.append(i)
    x.set_editor_property("inputs",q); [L(v[0],x,k,v[1]) for k,v in I.items()]; return x
vc=E(u.MaterialExpressionVertexColor,0); wp=E(u.MaterialExpressionWorldPosition,200); nt=cp(u.load_asset("/Game/City/Materials/MPC_City"),"Night",400); rd=cp(mpc,"Red",600)
O(cus("return C.rgb*0.6;",0,C=(vc,"")),X.MP_BASE_COLOR); O(E(u.MaterialExpressionConstant,900,r=.2),X.MP_ROUGHNESS)
O(cus("float3 e=pow(C.rgb,1.2)*(CA>0.9?lerp(0.5,9.0,Night):lerp(0.03,2.4,Night)); float k=(R.w>0&&distance(WP.xy,R.xy)<R.w)?1:0; return lerp(e,e*max(R.z,0)+float3(1,0.012,0.006)*min(max(max(e.r,e.g),e.b),1.5)*max(-R.z,0),k*Night);",300,C=(vc,""),CA=(vc,"A"),Night=(nt,""),WP=(wp,""),R=(rd,"")),X.MP_EMISSIVE_COLOR); ME.recompile_material(g); EA.save_loaded_asset(g)
fl=u.load_asset("/Game/City/Meshes/F_lamp"); gi=[i for i,x in enumerate(fl.static_materials) if str(x.material_slot_name)=="Glow"]; assert len(gi)==1; fl.set_material(gi[0],g); EA.save_loaded_asset(fl)
gc=u.load_asset("/Game/City/Materials/M_GlowCar")                          # 公交、列车的灯换成不受熄灯影响的同款材质
for n in ("T_car4","T_head","T_mid"):
    q=u.load_asset("/Game/City/Meshes/"+n); gi=[i for i,x in enumerate(q.static_materials) if str(x.material_slot_name)=="Glow"]; assert gc and len(gi)==1,n; q.set_material(gi[0],gc); EA.save_loaded_asset(q)
# 歌：用户提供的 stage3/music/嘉陵江畔_莫忘我.mp3，先转单声道（才能定位）并留 1 dB 余量：ffmpeg -i 歌.mp3 -af "pan=mono|c0=0.5*c0+0.5*c1,volume=-0.9dB" -ar 44100 -c:a pcm_s16le out/引擎/Ghost_Song.wav（没有就跳过）
W0=os.path.join(os.path.dirname(os.path.abspath(__file__)),"../../out/引擎/Ghost_Song.wav")
if os.path.exists(W0):
    t=u.AssetImportTask(); fa=u.SoundFactory(); fa.set_editor_property("auto_create_cue",False); [t.set_editor_property(k,v) for k,v in dict(filename=os.path.abspath(W0),destination_path=D,automated=True,save=False,replace_existing=True,factory=fa).items()]; AT.import_asset_tasks([t]); x=u.load_asset(D+"/Ghost_Song"); x.set_editor_property("looping",True); EA.save_loaded_asset(x); log("歌 %.2f s 声道 %d"%(x.get_editor_property("duration"),x.get_editor_property("num_channels")))
else: log("还没有歌 "+W0)
for a in AL:
    if isinstance(a,u.MaterialInterface) and "/Raw" in a.get_path_name(): EA.delete_asset(a.get_path_name().split(".")[0])
for t in TX.values(): EA.save_loaded_asset(t)
log("完成 三角 %d 原 %d 槽 %d 没对上 %d 连线失败 %d 盒 %s"%(m.get_num_triangles(0),tri,len(SL),miss,bad,m.get_bounding_box()))
for p in EA.list_assets(D,recursive=True): log(p)
