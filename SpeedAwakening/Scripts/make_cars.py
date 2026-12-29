"""车辆资产：导入 stage3/tex 贴图、生成车漆/玻璃/灯具材质、烘焙 stage3/export 网格到 /Game/Cars。-ReTex=名 -ReMat -Cars=id1,id2"""
import unreal as u, os, glob, json
SRC=open(os.path.join(os.path.abspath(u.Paths.project_dir()),"Scripts/make_city.py")).read(); exec(SRC[SRC.index("import unreal"):SRC.index("fs=sorted(")]); i=SRC.index('P=MD+"/MPC_City"'); exec(SRC[i:SRC.index("UVW=")])
CT,CM,CS="/Game/Cars/Textures","/Game/Cars/Materials","/Game/Cars/Meshes"; MD=CM; CL0=CL
only=CL.split("-cars=")[1].split()[0].split(",") if "-cars=" in CL else None; IDS=[x["id"] for x in json.load(open(PR+"/Content/Data/cars.json"))]; IDS=[k for k in IDS if not only or k in only]
todo=[f for k in IDS for f in(RT+"/stage3/tex/T_%s_%s.png"%(k,s) for s in "DNM") if not EA.does_asset_exist(CT+"/"+os.path.basename(f)[:-4]) or any(q in os.path.basename(f).lower() for q in(CL.split("-retex=")[1].split()[0].split(",") if "-retex=" in CL else []))]; ts=[]
for f in todo:
    t=u.AssetImportTask(); [t.set_editor_property(a,b) for a,b in dict(filename=f,destination_path=CT,automated=True,save=False,replace_existing=True).items()]; ts.append(t)
if ts: AT.import_asset_tasks(ts)
for f in todo:
    n=os.path.basename(f)[:-4]; x=u.load_asset(CT+"/"+n)
    if not x: log("SA_CARS 贴图导入失败 "+n); continue
    if n.endswith("_N"): [x.set_editor_property(a,b) for a,b in dict(compression_settings=u.TextureCompressionSettings.TC_NORMALMAP,srgb=False,lod_group=u.TextureGroup.TEXTUREGROUP_WORLD_NORMAL_MAP,flip_green_channel=True).items()]   # 源法线绿通道朝上
    elif n.endswith("_M"): [x.set_editor_property(a,b) for a,b in dict(compression_settings=u.TextureCompressionSettings.TC_MASKS,srgb=False).items()]
    EA.save_loaded_asset(x)
log("SA_CARS 贴图导入 %d"%len(todo))
ST=u.MaterialSamplerType
DENT={k:k for i in range(10) for k in("DP%d"%i,"DD%d"%i,"DP%dA"%i)}
class Cm(Mt):
    """在城市材质工具上加：标量/向量/贴图参数，以及车流实例的第 4 个自定义数据（0 停放 1 行驶 2 刹车）"""
    def inp(s,n):
        if n in s.c: return s.c[n]
        if n in("HL","BR","CB","GL"): r=(s.e(u.MaterialExpressionScalarParameter,parameter_name=n,default_value=0.),"")
        elif n=="PC": r=(s.e(u.MaterialExpressionVectorParameter,parameter_name="PC",default_value=u.LinearColor(1,1,1,1)),"")
        elif n=="ST": r=(s.e(u.MaterialExpressionPerInstanceCustomData,const_default_value=0.,data_index=3),"")
        elif n in("TD","TN","TMK"):
            q={"TD":"D","TN":"N","TMK":"M"}[n]; x=s.e(u.MaterialExpressionTextureObjectParameter,parameter_name="Tex"+q,texture=u.load_asset(CT+"/T_e46gtr_"+q)); x.set_editor_property("sampler_type",{"D":ST.SAMPLERTYPE_COLOR,"N":ST.SAMPLERTYPE_NORMAL,"M":ST.SAMPLERTYPE_MASKS}[q]); r=(x,"")
        elif n=="DT": r=(s.e(u.MaterialExpressionScalarParameter,parameter_name=n,default_value=0.),"")
        elif len(n)==3 and n[:2] in("DP","DD"): r=(s.e(u.MaterialExpressionVectorParameter,parameter_name=n,default_value=u.LinearColor(0,0,0,1)),"RGBA" if 0 else "")
        elif len(n)==4 and n[:2]=="DP" and n[3]=="A": r=(s.inp(n[:3])[0],"A")
        elif n=="LP": x=s.e(u.MaterialExpressionLocalPosition); x.set_editor_property("included_offsets",u.PositionIncludedOffsets.EXCLUDE_OFFSETS); r=(x,"")
        elif n=="LN": x=s.e(u.MaterialExpressionTransform); x.set_editor_property("transform_source_type",u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD); x.set_editor_property("transform_type",u.MaterialVectorCoordTransform.TRANSFORM_LOCAL); ME.connect_material_expressions(s.inp("VN")[0],"",x,""); r=(x,"")
        elif n=="DN":      # 凹陷法线：位移场的解析梯度，再加金属褶皱
            c=s.cu("if(DT<0.5) return 0; float3 o=0;"+"".join("{float3 e=LP-DP%d; float q=1-dot(e,e)/(DP%dA*DP%dA); if(q>0){float m=dot(DD%d,LN); o+=e*(4*q/(DP%dA*DP%dA))*m; float a=saturate((length(DD%d)-6)*0.022)*q; float3 w=LP+sin(LP.zxy*0.11+LP.yzx*0.07)*9.0; o+=a*(sin(w.yzx*0.19+sin(w.zxy*0.13)*2.6)*0.24+sin(w.zxy*0.47+sin(w*0.31)*1.7)*0.11);}}"%((i,)*7) for i in range(10))+" return o;",F3,None,LP="LP",LN="LN",DT="DT",**DENT)
            x=s.e(u.MaterialExpressionTransform); x.set_editor_property("transform_source_type",u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL); x.set_editor_property("transform_type",u.MaterialVectorCoordTransform.TRANSFORM_TANGENT); ME.connect_material_expressions(c,"",x,""); r=(x,"")
        else: return super().inp(n)
        s.c[n]=r; return r
    def cu(s,code,ty,prop,**I):
        if prop==X.MP_NORMAL: s.nrm=1; h,t=code.rsplit("return normalize(",1); code=h+"return normalize(DN+"+t; I["DN"]="DN"
        return super().cu(code,ty,prop,**I)
    def done(s):
        if not getattr(s,"nrm",0): s.cu("return normalize(float3(0,0,1));",F3,X.MP_NORMAL,UV="UV")
        c=s.cu("if(DT<0.5) return 0; float3 o=0;"+"".join("{float3 e=LP-DP%d; float q=saturate(1-dot(e,e)/(DP%dA*DP%dA)); o+=DD%d*q*q;}"%((i,)*4) for i in range(10))+" float l=length(o); return l>70?o*70/l:o;",F3,None,LP="LP",DT="DT",**DENT)
        x=s.e(u.MaterialExpressionTransform); x.set_editor_property("transform_source_type",u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL); x.set_editor_property("transform_type",u.MaterialVectorCoordTransform.TRANSFORM_WORLD); ME.connect_material_expressions(c,"",x,""); ME.connect_material_property(x,"",X.MP_WORLD_POSITION_OFFSET); super().done()
LT="float hl=max(HL,step(0.5,ST)*saturate(Night*3)); float br=max(BR,step(1.5,ST)); "                      # 近光/示廓、刹车状态
WV="float2 w=UV*float2(7.06,3.53)*125.0; float2 c=floor(w); float tw=fmod(abs(c.x+c.y),4.0)<2.0?1:0; float fd=saturate(1.5-length(fwidth(w))); float k=lerp(0.5,tw,fd); "   # 碳纤维 2×2 斜纹，远处淡成均色
if "-rematoff" not in CL and ("-remat" in CL or not EA.does_asset_exist(CM+"/M_CarBody")):
    m=Cm("CarBody"); m.m.set_editor_property("shading_model",u.MaterialShadingModel.MSM_CLEAR_COAT); L=dict(D="TD",M="TMK",UV="UV")
    m.cu("float4 m=Texture2DSample(M,MSampler,UV); float3 d=Texture2DSample(D,DSampler,UV).rgb; "+WV+"float3 p=lerp(d*1.2*PC.rgb*IC,lerp(0.008,0.030,k).xxx,CB); return lerp(d,p,saturate(m.r*4));",F3,X.MP_BASE_COLOR,**L,PC="PC",IC="IC",CB="CB")
    m.cu("float4 m=Texture2DSample(M,MSampler,UV); float3 b=PC.rgb*IC; float lum=dot(b,0.333); float fl=lerp(0.55,0.12,smoothstep(0.35,0.62,lum)); return m.r*lerp(fl,0.35,CB);",F1,X.MP_METALLIC,M="TMK",UV="UV",PC="PC",IC="IC",CB="CB")
    m.cu("float4 m=Texture2DSample(M,MSampler,UV); return lerp(m.a,0.36,m.r);",F1,X.MP_ROUGHNESS,M="TMK",UV="UV"); m.k(.5,X.MP_SPECULAR)
    m.cu("float3 q=UnpackNormalMap(Texture2DSample(N,NSampler,UV)); return normalize(q);",F3,X.MP_NORMAL,N="TN",UV="UV")
    m.cu("return saturate(Texture2DSample(M,MSampler,UV).r+Texture2DSample(M,MSampler,UV).g+Texture2DSample(M,MSampler,UV).b);",F1,X.MP_CUSTOM_DATA0,M="TMK",UV="UV"); m.k(.035,X.MP_CUSTOM_DATA1)
    m.cu(LT+"float4 m=Texture2DSample(M,MSampler,UV); float3 d=Texture2DSample(D,DSampler,UV).rgb; float l=dot(d,0.333); float3 h=lerp(l.xxx,d,0.4)*float3(1,0.93,0.80)*m.g*hl*4.0; float rd=saturate((d.r-max(d.g,d.b))*4); float3 t=(d*float3(1.4,0.35,0.3)+float3(0.10,0.002,0.001))*m.b*rd*(hl*2.2+br*9.0); return h+t;",F3,X.MP_EMISSIVE_COLOR,D="TD",M="TMK",UV="UV",HL="HL",BR="BR",ST="ST",Night="Night"); m.done()
    m=Cm("CarPart"); m.cu("return C.rgb;",F3,X.MP_BASE_COLOR,C="VC"); m.cu("return CA;",F1,X.MP_ROUGHNESS,CA="VA"); m.cu("return saturate(UV.x);",F1,X.MP_METALLIC,UV="UV"); m.done()
    m=Cm("CarBlack"); m.k(.012,X.MP_BASE_COLOR); m.k(.72,X.MP_ROUGHNESS); m.k(.25,X.MP_SPECULAR); m.done()
    m=Cm("CarChrome"); m.cu("return max(C.rgb,0.55);",F3,X.MP_BASE_COLOR,C="VC"); m.k(1.,X.MP_METALLIC); m.k(.09,X.MP_ROUGHNESS); m.cu(LT+"return C.rgb*hl*6.0*float3(1,0.93,0.80);",F3,X.MP_EMISSIVE_COLOR,C="VC",HL="HL",BR="BR",ST="ST",Night="Night"); m.done()
    m=Cm("CarLampH"); m.cu("return C.rgb*0.7;",F3,X.MP_BASE_COLOR,C="VC"); m.k(.08,X.MP_ROUGHNESS); m.cu(LT+"return C.rgb*float3(1,0.93,0.80)*hl*26.0;",F3,X.MP_EMISSIVE_COLOR,C="VC",HL="HL",BR="BR",ST="ST",Night="Night"); m.done()
    m=Cm("CarLampT"); m.cu("return C.rgb;",F3,X.MP_BASE_COLOR,C="VC"); m.k(.12,X.MP_ROUGHNESS); m.cu(LT+"return C.rgb*(hl*2.6+br*11.0);",F3,X.MP_EMISSIVE_COLOR,C="VC",HL="HL",BR="BR",ST="ST",Night="Night"); m.done()
    m=Cm("CarGlassT"); m.cu("return float3(0.010,0.013,0.015);",F3,X.MP_BASE_COLOR,C="VC"); m.k(.04,X.MP_ROUGHNESS); m.k(.9,X.MP_SPECULAR); m.done()
    m=Cm("TaxiGlow"); m.cu("return C.rgb*0.6;",F3,X.MP_BASE_COLOR,C="VC"); m.k(.3,X.MP_ROUGHNESS); m.cu("return C.rgb*lerp(0.15,3.5,Night);",F3,X.MP_EMISSIVE_COLOR,C="VC",Night="Night"); m.done()
    # 灯罩棱纹：UV 为米，UV.x 里每 10 米一档花纹（1 竖棱 8 mm、2 方格棱镜 6 mm、3 细菱形 4.5 mm），远处按像素覆盖率淡出
    PT="float p=round(UV.x/10); float2 q=UV; float2 w=p<1.5?q/0.008:(p<2.5?q/0.006:float2(q.x+q.y,q.x-q.y)/0.0064); float fd=saturate(1.6-1.3*max(length(ddx(w)),length(ddy(w)))); float2 s=frac(w)*2-1; float2 n=p<0.5?0:(p<1.5?float2(s.x,0):(p<2.5?s:float2(s.x+s.y,s.x-s.y)*0.6)); n*=fd; float gr=p<0.5?0:saturate((max(abs(s.x),p<1.5?0:abs(s.y))-0.72)*4)*fd; float tn=step(0.2,C.r-C.b); "
    for n in("CarLens","CarLensT"):
        a=dict(blend_mode=u.BlendMode.BLEND_TRANSLUCENT,translucency_lighting_mode=u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING,used_with_nanite=False) if n=="CarLens" else {}; L=dict(UV="UV",C="VC")
        m=Cm(n,**a); m.cu(PT+"return lerp(float3(0.05,0.055,0.06),C.rgb*0.75,tn)*(1-0.45*gr);",F3,X.MP_BASE_COLOR,**L); m.k(.06,X.MP_ROUGHNESS); m.k(.65,X.MP_SPECULAR)
        m.cu(PT+"return normalize(float3(n*0.55,1));",F3,X.MP_NORMAL,**L); m.cu(LT+PT+"return tn*C.rgb*CA*(1-0.4*gr)*(hl*2.4+br*10.0);",F3,X.MP_EMISSIVE_COLOR,CA="VA",HL="HL",BR="BR",ST="ST",Night="Night",**L)
        if n=="CarLens": m.cu(PT+"return lerp(0.10,0.56,tn)+0.16*gr;",F1,X.MP_OPACITY,**L)
        m.done()
    for n,b,o in(("CarGlass",(.010,.014,.015),.55),):
        m=Cm(n,blend_mode=u.BlendMode.BLEND_TRANSLUCENT,translucency_lighting_mode=u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING,used_with_nanite=False); m.cu("return float3(%g,%g,%g);"%b,F3,X.MP_BASE_COLOR,UV="UV"); m.k(.03,X.MP_ROUGHNESS); m.k(1. if n=="CarGlass" else .6,X.MP_SPECULAR); m.k(o,X.MP_OPACITY); m.done()
    log("SA_CARS 材质完成")
B=u.load_asset(CM+"/M_CarBody")
for k in IDS:
    p=CM+"/M_CarBody_"+k; x=u.load_asset(p) if EA.does_asset_exist(p) else AT.create_asset("M_CarBody_"+k,CM,u.MaterialInstanceConstant,u.MaterialInstanceConstantFactoryNew()); ME.set_material_instance_parent(x,B)
    for s in "DNM": ME.set_material_instance_texture_parameter_value(x,"Tex"+s,u.load_asset(CT+"/T_%s_%s"%(k,s)))
    EA.save_loaded_asset(x)
fs=[RT+"/stage3/export/%s.bin"%k for k in IDS]+([] if only else [RT+"/stage3/export/_wheels.bin"]); n=0
for f in fs: r=u.SACityLib.bake_meshes(f,CS,CM); n+=max(r,0); log("SA_CARS 烘焙 %s %d"%(os.path.basename(f),r))
log("SA_CARS 完成 网格 %d"%n)
