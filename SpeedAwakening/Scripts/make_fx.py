"""胎烟与胎印资产：贴图、面片网格、材质，全部生成到 /Game/FX。可重复运行；贴图源由 fx_tex.py 生成。用法 ue.sh fx"""
import unreal as u, os
AT=u.AssetToolsHelpers.get_asset_tools(); ME=u.MaterialEditingLibrary; EA=u.EditorAssetLibrary; X=u.MaterialProperty; D="/Game/FX"; log=u.log_warning
SRC=os.path.join(os.path.abspath(u.Paths.project_dir()),"Scripts","fx"); F1,F3=u.CustomMaterialOutputType.CMOT_FLOAT1,u.CustomMaterialOutputType.CMOT_FLOAT3; bad=0
for n in("T_FxSmoke","T_FxTread"):
    t=u.AssetImportTask(); [t.set_editor_property(k,v) for k,v in dict(filename=SRC+"/"+n+".png",destination_path=D,automated=True,save=False,replace_existing=True).items()]; AT.import_asset_tasks([t]); x=u.load_asset(D+"/"+n)
    x.set_editor_property("srgb",False); x.set_editor_property("compression_settings",u.TextureCompressionSettings.TC_BC7); x.set_editor_property("lod_group",u.TextureGroup.TEXTUREGROUP_EFFECTS); EA.save_loaded_asset(x)
if not EA.does_asset_exist(D+"/SM_FxQuad"): EA.duplicate_asset("/Engine/BasicShapes/Plane",D+"/SM_FxQuad")
q=u.load_asset(D+"/SM_FxQuad"); q.set_editor_property("positive_bounds_extension",u.Vector(0,0,50)); q.set_editor_property("negative_bounds_extension",u.Vector(0,0,50)); EA.save_loaded_asset(q)
class Mt:
    def __init__(s,n,**k):
        p=D+"/M_"+n; s.p=p; s.y=0; s.c={}
        if EA.does_asset_exist(p): s.m=u.load_asset(p); ME.delete_all_material_expressions(s.m)
        else: s.m=AT.create_asset("M_"+n,D,u.Material,u.MaterialFactoryNew())
        s.m.set_editor_property("used_with_instanced_static_meshes",True); [s.m.set_editor_property(a,b) for a,b in k.items()]
    def e(s,cls,**k): s.y+=110; x=ME.create_material_expression(s.m,cls,-900,s.y); [x.set_editor_property(a,b) for a,b in k.items()]; return x
    def inp(s,n):
        if n in s.c: return s.c[n]
        if n.startswith("I") and n[1:].isdigit(): r=s.e(u.MaterialExpressionPerInstanceCustomData,data_index=int(n[1:]))
        elif n=="Night": r=s.e(u.MaterialExpressionCollectionParameter); r.set_editor_property("collection",u.load_asset("/Game/City/Materials/MPC_City")); r.set_editor_property("parameter_name",n)
        elif n.startswith("T_"): r=s.e(u.MaterialExpressionTextureObject,texture=u.load_asset(D+"/"+n)); r.set_editor_property("sampler_type",u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
        else: r=s.e(dict(WP=u.MaterialExpressionWorldPosition,LP=u.MaterialExpressionPreSkinnedPosition,UV=u.MaterialExpressionTextureCoordinate,CP=u.MaterialExpressionCameraPositionWS,TM=u.MaterialExpressionTime,SD=u.MaterialExpressionSceneDepth,PD=u.MaterialExpressionPixelDepth)[n])
        s.c[n]=r; return r
    def cu(s,code,ty,prop,**I):
        global bad
        x=s.e(u.MaterialExpressionCustom,output_type=ty,code=code); L=[]
        for k in I: i=u.CustomInput(); i.set_editor_property("input_name",k); L.append(i)
        x.set_editor_property("inputs",L)
        for k,v in I.items():
            if not ME.connect_material_expressions(s.inp(v),"",x,k): bad+=1; log("SA_FX 连线失败 %s.%s"%(s.p,k))
        if not ME.connect_material_property(x,"",prop): bad+=1; log("SA_FX 属性失败 %s"%s.p)
    def k(s,v,prop): ME.connect_material_property(s.e(u.MaterialExpressionConstant,r=v),"",prop)
    def done(s): ME.recompile_material(s.m); EA.save_loaded_asset(s.m)
# 胎烟：一次写入、整段运动在着色器里算。实例数据 0-2 初速 3 生时 4 寿命 5/6 起止半径 7 浓度 8 随机 9-11 相对实例原点的起点 12 阻力 13 升速 14 实例缩放
SM=dict(vx="I0",vy="I1",vz="I2",Bi="I3",Li="I4",r0="I5",r1="I6",De="I7",Se="I8",TM="TM")
RAD="float t=TM-Bi, a=saturate(t/max(Li,0.01)); float r=lerp(r0,r1,1-exp(-2.6*a)); r*=(t<0||a>=1)?0:1; "
m=Mt("FxSmoke",blend_mode=u.BlendMode.BLEND_TRANSLUCENT,two_sided=True,translucency_lighting_mode=u.TranslucencyLightingMode.TLM_VOLUMETRIC_DIRECTIONAL,tangent_space_normal=False,disable_depth_test=True)
m.cu(RAD+"float g=(1-exp(-Dr*max(t,0)))/Dr; float3 p=float3(ox,oy,oz)+float3(vx,vy,vz)*g+float3(70,-45,0)*(max(t,0)-g)*(0.7+0.6*Se)+float3(0,0,1)*(Rs*max(t,0)+r*0.42); float2 q=UV*2-1; return p*(r>0)+(ResolvedView.ViewRight*q.x-ResolvedView.ViewUp*q.y)*r-LP*Sc;",F3,X.MP_WORLD_POSITION_OFFSET,ox="I9",oy="I10",oz="I11",Dr="I12",Rs="I13",Sc="I14",UV="UV",LP="LP",**SM)
# 图集取样：缓慢自转，自转角同样作用于法线
AT_="float an=(Se*2-1)*(0.35+0.5*a), cs=cos(an), sn=sin(an); float2 q=UV*2-1, w=float2(q.x*cs-q.y*sn,q.x*sn+q.y*cs); float fl=frac(Se*53.7)<0.5?-1:1; w.x*=fl; float ce=floor(frac(Se*7.13)*8); float2 uv=(float2(fmod(ce,4),floor(ce/4))+clamp(w*0.5+0.5,0.004,0.996))*float2(0.25,0.5); float4 s=Texture2DSample(S,SSampler,uv); "
m.cu(RAD+AT_+"float b=lerp(0.72,s.b,saturate(t*2.2)); return lerp(float3(0.70,0.73,0.77),float3(0.86,0.89,0.92),b)*lerp(1,0.74,Night);",F3,X.MP_BASE_COLOR,Night="Night",S="T_FxSmoke",UV="UV",**SM)
m.cu(RAD+AT_+"float2 n=(s.rg*2-1); n.x*=fl; n=float2(n.x*cs+n.y*sn,-n.x*sn+n.y*cs); float3 V=ResolvedView.ViewForward; return normalize(ResolvedView.ViewRight*n.x-ResolvedView.ViewUp*n.y-V*0.6+float3(0,0,lerp(0.9,0.35,saturate(t*2))));",F3,X.MP_NORMAL,S="T_FxSmoke",UV="UV",**SM)
# 把面片当成球：按视线在球内、且在场景深度之前的弦长占比求厚度，因此与地面、车身相交处自然软化
m.cu(RAD+AT_+"float h=sqrt(saturate(1-dot(q,q)))*r*0.8+1; float f=max(PD-h,20), b=PD+h; float ch=saturate((min(SD,b)-f)/(2*h)); float er=saturate(s.a*1.5-0.16*a); float body=De*saturate(t/0.10+0.15)*pow(1-a,1.35)*pow(r0/max(r,1),0.62); float o=1-exp(-er*5.0*body*ch); return o*saturate((PD-90)/260)*(1-smoothstep(13000,15000,PD));",F1,X.MP_OPACITY,S="T_FxSmoke",UV="UV",PD="PD",SD="SD",**SM)
m.done()
# 胎印：贴花写入路面本身的底色与粗糙度，光照与路面一致。实例数据 0-2 起点 3-5 终点（相对实例原点）6-8 起点半宽向量 9-11 终点半宽向量 12/13 起止浓度 14 起点里程(m) 15 段长(m) 16 消失时刻 17 实例缩放 18 花纹清晰度
m=Mt("FxTread",material_domain=u.MaterialDomain.MD_DEFERRED_DECAL,blend_mode=u.BlendMode.BLEND_TRANSLUCENT,two_sided=True)
m.cu("float3 p=UV.x<0.5?float3(ax,ay,az)+float3(rx,ry,rz)*(UV.y*2-1):float3(bx,by,bz)+float3(sx,sy,sz)*(UV.y*2-1); if(TM>=Di) return -LP*Sc; float3 o=p-LP*Sc; float3 c=CP-(WP+o); float d=length(c); return o+c/max(d,1)*min(1.0+d*0.005,d*0.3);",F3,X.MP_WORLD_POSITION_OFFSET,ax="I0",ay="I1",az="I2",bx="I3",by="I4",bz="I5",rx="I6",ry="I7",rz="I8",sx="I9",sy="I10",sz="I11",Di="I16",Sc="I17",UV="UV",LP="LP",TM="TM",CP="CP",WP="WP")
TR="float I=lerp(A0,A1,UV.x); float3 s=Texture2DSample(S,SSampler,float2((U0+UV.x*Le)*0.5,UV.y)).rgb; float ed=min(UV.y,1-UV.y)*2; float e=smoothstep(0.02+0.16*s.b,0.10+0.24*s.b,ed); float sh=lerp(0.80,1.0,smoothstep(0.75,0.25,ed)); float cv=smoothstep(0.62-0.75*I,1.05-0.65*I,s.r*0.75+s.b*0.25); float k=e*sh*cv*lerp(1,0.25+0.75*s.g,Rb)*I; "
TI=dict(A0="I12",A1="I13",U0="I14",Le="I15",Rb="I18",S="T_FxTread",UV="UV")
m.cu("return float3(0.013,0.012,0.012);",F3,X.MP_BASE_COLOR,UV="UV"); m.k(.72,X.MP_ROUGHNESS); m.k(.3,X.MP_SPECULAR)
m.cu(TR+"return saturate(k*1.05)*0.86*saturate((Di-TM)/3.0)*(1-smoothstep(12000,15000,distance(WP,CP)));",F1,X.MP_OPACITY,Di="I16",TM="TM",WP="WP",CP="CP",**TI)
m.done(); log("SA_FX 资产完成 失败 %d"%bad)
