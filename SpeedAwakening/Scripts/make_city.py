"""导入贴图、生成城市材质、烘焙网格、搭建 /Game/Maps/Lizibei。-ReTex 重导全部贴图（-ReTex=guide,signs 只重导名字匹配的），-ReMat 重建材质，-NoBake 跳过网格"""
import unreal as u, os, glob, struct
CL=u.SystemLibrary.get_command_line().lower(); AT=u.AssetToolsHelpers.get_asset_tools(); ME=u.MaterialEditingLibrary; EA=u.EditorAssetLibrary; PR=os.path.abspath(u.Paths.project_dir()); RT=os.path.dirname(PR)
TD,MD,SD="/Game/City/Textures","/Game/City/Materials","/Game/City/Meshes"; log=u.log_warning
fs=sorted(glob.glob(RT+"/stage2/tex/*.png")); todo=[f for f in fs if ("-retex" in CL and "-retex=" not in CL) or any(k and k in os.path.basename(f).lower() for k in (CL.split("-retex=")[1].split()[0].split(",") if "-retex=" in CL else [])) or not EA.does_asset_exist(TD+"/"+os.path.basename(f)[:-4])]; ts=[]
for f in todo:
    t=u.AssetImportTask(); [t.set_editor_property(k,v) for k,v in dict(filename=f,destination_path=TD,automated=True,save=False,replace_existing=True).items()]; ts.append(t)
if ts: AT.import_asset_tasks(ts)
for f in todo:
    n=os.path.basename(f)[:-4]; x=u.load_asset(TD+"/"+n)
    if not x: log("SA_CITY 贴图导入失败 "+n); continue
    if n.endswith("_N"): x.set_editor_property("compression_settings",u.TextureCompressionSettings.TC_NORMALMAP); x.set_editor_property("srgb",False); x.set_editor_property("lod_group",u.TextureGroup.TEXTUREGROUP_WORLD_NORMAL_MAP)
    if n.startswith("T_mark"):                                             # 地面标识图集：材质里按世界坐标取样，流送系统算不出清晰度，常驻
        x.set_editor_property("srgb",False); x.set_editor_property("never_stream",True); x.set_editor_property("compression_settings",u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP if n=="T_markt" else u.TextureCompressionSettings.TC_MASKS if "markk" in n else u.TextureCompressionSettings.TC_ALPHA)
        if n=="T_markt": x.set_editor_property("mip_gen_settings",u.TextureMipGenSettings.TMGS_NO_MIPMAPS); x.set_editor_property("filter",u.TextureFilter.TF_NEAREST)
    if n=="T_noise": x.set_editor_property("srgb",False); x.set_editor_property("compression_settings",u.TextureCompressionSettings.TC_MASKS)
    EA.save_loaded_asset(x)
log("SA_CITY 贴图 %d 导入 %d"%(len(fs),len(todo)))
P=MD+"/MPC_City"
if not EA.does_asset_exist(P):
    c=AT.create_asset("MPC_City",MD,u.MaterialParameterCollection,u.MaterialParameterCollectionFactoryNew()); L=[]
    for n in("Night","Wet"): s=u.CollectionScalarParameter(); s.set_editor_property("parameter_name",n); s.set_editor_property("default_value",0.); L.append(s)
    c.set_editor_property("scalar_parameters",L); EA.save_loaded_asset(c)
GP="/Game/Ghost/MPC_Ghost"                                                 # 夜里女鬼周围熄灯：Red = (中心 x, 中心 y, 路灯也熄灭的程度 0~1, 半径)，由 SACity::Redden 写
if not EA.does_asset_exist(GP):
    c=AT.create_asset("MPC_Ghost","/Game/Ghost",u.MaterialParameterCollection,u.MaterialParameterCollectionFactoryNew()); v=u.CollectionVectorParameter(); v.set_editor_property("parameter_name","Red"); v.set_editor_property("default_value",u.LinearColor(0,0,0,0)); c.set_editor_property("vector_parameters",[v]); EA.save_loaded_asset(c)
GPC=u.load_asset(GP); LIT=("GlowCar","TrainGlass")                          # 公交、列车的灯不受影响
MPC=u.load_asset(P); X=u.MaterialProperty; F1,F3,F4=u.CustomMaterialOutputType.CMOT_FLOAT1,u.CustomMaterialOutputType.CMOT_FLOAT3,u.CustomMaterialOutputType.CMOT_FLOAT4
class Mt:
    def __init__(s,n,**k):
        p=MD+"/M_"+n; s.p=p; s.n=n
        if EA.does_asset_exist(p): s.m=u.load_asset(p); ME.delete_all_material_expressions(s.m)
        else: s.m=AT.create_asset("M_"+n,MD,u.Material,u.MaterialFactoryNew())
        s.m.set_editor_property("used_with_instanced_static_meshes",True); s.m.set_editor_property("used_with_nanite",True); [s.m.set_editor_property(a,b) for a,b in k.items()]; s.y=0; s.c={}
    def e(s,cls,**k): s.y+=110; x=ME.create_material_expression(s.m,cls,-900,s.y); [x.set_editor_property(a,b) for a,b in k.items()]; return x
    def inp(s,n):
        if n in s.c: return s.c[n]
        E=u
        if n=="WP": r=(s.e(E.MaterialExpressionWorldPosition),"")
        elif n=="VN": r=(s.e(E.MaterialExpressionVertexNormalWS),"")
        elif n=="VC": r=(s.e(E.MaterialExpressionVertexColor),"")
        elif n=="VA": r=(s.inp("VC")[0],"A")
        elif n=="UV": r=(s.e(E.MaterialExpressionTextureCoordinate),"")
        elif n=="IR": r=(s.e(E.MaterialExpressionPerInstanceRandom),"")
        elif n=="IC": x=s.e(E.MaterialExpressionPerInstanceCustomData3Vector); x.set_editor_property("const_default_value",u.LinearColor(1,1,1,1)); r=(x,"")
        elif n=="CP": r=(s.e(E.MaterialExpressionCameraPositionWS),"")
        elif n=="TM": r=(s.e(E.MaterialExpressionTime),"")
        elif n=="RED": x=s.e(E.MaterialExpressionCollectionParameter); x.set_editor_property("collection",GPC); x.set_editor_property("parameter_name","Red"); r=(x,"")
        elif n in("Night","Wet"): x=s.e(E.MaterialExpressionCollectionParameter); x.set_editor_property("collection",MPC); x.set_editor_property("parameter_name",n); r=(x,"")
        else: t=u.load_asset(TD+"/"+n); x=s.e(E.MaterialExpressionTextureObject,texture=t); x.set_editor_property("sampler_type",u.MaterialSamplerType.SAMPLERTYPE_NORMAL if n.endswith("_N") else u.MaterialSamplerType.SAMPLERTYPE_MASKS if n=="T_noise" or "markk" in n else u.MaterialSamplerType.SAMPLERTYPE_ALPHA if n.startswith("T_marks") else u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR if n=="T_markt" else u.MaterialSamplerType.SAMPLERTYPE_COLOR); r=(x,"")
        s.c[n]=r; return r
    def cu(s,code,ty,prop,**I):
        """I: 着色器变量名=输入名"""
        if prop==X.MP_EMISSIVE_COLOR and s.n not in LIT:                   # 灯：女鬼周围熄灭，边缘 20 m 过渡；远处路面上画的路灯光斑（Asphalt）跟着路灯先红后灭
            i=code.rindex("return "); e=code[i+7:].strip().rstrip(";"); I=dict(I,WP="WP",RED="RED"); off="float3(e_.r,e_.r*0.03,e_.r*0.015)*(1-RED.z)" if s.n=="Asphalt" else "float3(0,0,0)"
            code=code[:i]+"float3 e_="+e+"; if(RED.w<=0) return e_; float far_=saturate((distance(WP.xy,RED.xy)-RED.w)/2000.0+1); return lerp(%s,e_,far_);"%off
        x=s.e(u.MaterialExpressionCustom,output_type=ty,code=code); L=[]
        for k in I: i=u.CustomInput(); i.set_editor_property("input_name",k); L.append(i)
        x.set_editor_property("inputs",L)
        for k,v in I.items(): a,o=s.inp(v); ME.connect_material_expressions(a,o,x,k) or log("SA_CITY 连线失败 %s.%s"%(s.p,k))
        if prop: ME.connect_material_property(x,"",prop)
        return x
    def k(s,v,prop): x=s.e(u.MaterialExpressionConstant,r=v); ME.connect_material_property(x,"",prop)
    def done(s): ME.recompile_material(s.m); EA.save_loaded_asset(s.m)
UVW="""float3 n=normalize(VN); float3 T,Bi; float2 uv; if(abs(n.z)>0.7){T=float3(1,0,0);Bi=float3(0,1,0);uv=WP.xy;}else{T=normalize(cross(float3(0,0,1),n));Bi=float3(0,0,-1);float ga=round(atan2(T.y,T.x)/0.3926991)*0.3926991;uv=float2(dot(WP.xy,float2(cos(ga),sin(ga))),-WP.z);} uv/=100.0*float2(%g,%g);
"""
PUD="float up=saturate((n.z-0.9)*12); float pn=Texture2DSample(Z,ZSampler,WP.xy/1900.0).r*0.65+Texture2DSample(Z,ZSampler,WP.xy/430.0).r*0.35; float pud=smoothstep(0.62-0.22*Wet,0.70-0.16*Wet,pn)*Wet*up;"
MARK="""float4 o=0; float id=round(UV.x-10); if(UV.x>9.5&&abs(UV.x-10-id)<0.02&&VN.z>0.4){ float4 v[4]; for(int r=0;r<4;++r) v[r]=TB.Load(int3(int(id),r,0)); float4 d; for(int k=0;k<4;++k) d[k]=dot(round(v[k].rgb*255),float3(65536,256,1))/16777215.0; float2 t=d.xy*262144-131072; float2 e=d.zw*2-1;
float2 gx=ddx(WP.xy)/6,gy=ddy(WP.xy)/6,w=WP.xy/6; float2 p=float2(e.x*w.x-e.y*w.y,-e.y*w.x-e.x*w.y)+t; gx=float2(e.x*gx.x-e.y*gx.y,-e.y*gx.x-e.x*gx.y); gy=float2(e.x*gy.x-e.y*gy.y,-e.y*gy.x-e.x*gy.y); float f=max(length(gx),length(gy)); p/=8192; gx/=8192; gy/=8192; float a; float2 k2;
if(v[0].a*255<0.5){a=Texture2DSampleGrad(A0,A0Sampler,p,gx,gy).r;k2=Texture2DSampleGrad(K0,K0Sampler,p,gx,gy).rg;}else{a=Texture2DSampleGrad(A1,A1Sampler,p,gx,gy).r;k2=Texture2DSampleGrad(K1,K1Sampler,p,gx,gy).rg;}
o=float4(saturate((a-0.5)*max(2/max(f,0.05),1)+0.5),smoothstep(0.2,0.5,k2.x),k2.y,0);} return o;"""
def surf(n,tx,su,sv,rough,rv=.25,mul=1.,rock=False,puddle=True,nst=1.):
    m=Mt(n); m.m.set_editor_property("tangent_space_normal",False); U=UVW%(su,sv); I=dict(D=f"T_{tx}_D",Z="T_noise",WP="WP",VN="VN",C="VC",CA="VA",IC="IC",Wet="Wet"); mk=n=="Asphalt"
    if mk: m.c["MK"]=(m.cu(MARK,F4,None,UV="UV",VN="VN",WP="WP",TB="T_markt",A0="T_marks0",A1="T_marks1",K0="T_markk0",K1="T_markk1"),""); I["MK"]="MK"
    rk="float s=smoothstep(0.80,0.62,n.z+0.12*(Texture2DSample(Z,ZSampler,WP.xy/900.0).r-0.5)); c=lerp(c,Texture2DSample(RD,RDSampler,float2(dot(WP.xy,float2(cos(round(atan2(n.x,-n.y)/0.3926991)*0.3926991),sin(round(atan2(n.x,-n.y)/0.3926991)*0.3926991))),-WP.z)/float2(900,700)).rgb*0.85,s);" if rock else ""
    if rock: I["RD"]="T_rock_D"
    m.cu(U+PUD+"float3 c=Texture2DSample(D,DSampler,uv).rgb;"+rk+"float mc=Texture2DSample(Z,ZSampler,float2(uv.x*%g,uv.y*%g)/27.0).r; c*=lerp(0.72,1.18,mc); float3 t=C.rgb*(CA>0.99?IC:float3(1,1,1)); c*=t*%g; "%(su,sv,mul)+("c*=1-MK.z; float g=Texture2DSample(Z,ZSampler,float2(WP.x+WP.y,WP.z)/170.0).r; float wear=lerp(1,0.80,smoothstep(0.55,0.8,Texture2DSample(Z,ZSampler,WP.xy/260.0).r)); c=lerp(c,lerp(float3(0.72,0.72,0.68),float3(0.75,0.62,0.18),MK.y)*lerp(0.68,1.08,g),MK.x*wear); " if mk else "")+"c*=1-0.42*Wet*up-0.25*pud; return c;",F3,X.MP_BASE_COLOR,**I)
    I2=dict(D=f"T_{tx}_D",Z="T_noise",WP="WP",VN="VN",Wet="Wet",**({"MK":"MK"} if mk else {})); m.cu(U+PUD+"float l=dot(Texture2DSample(D,DSampler,uv).rgb,0.333); float r=saturate(%g+(0.45-l)*%g); "%(rough,rv)+("r=lerp(r,0.6,MK.x); " if mk else "")+"r=lerp(r,r*0.62,Wet*up); return lerp(r,0.05,pud);",F1,X.MP_ROUGHNESS,**I2)
    m.cu(U+PUD+"float3 q=Texture2DSample(N,NSampler,uv).xyz; q.xy=(q.xy*2-1)*%g*(1-pud); q.z=sqrt(saturate(1-dot(q.xy,q.xy))); return normalize(T*q.x+Bi*q.y+n*q.z);"%nst if False else U+PUD+"float3 q=UnpackNormalMap(Texture2DSample(N,NSampler,uv)); q.xy*=%g*(1-pud)"%nst+("*(1-0.55*MK.x)" if mk else "")+"; return normalize(T*q.x+Bi*q.y+n*q.z);",F3,X.MP_NORMAL,N=f"T_{tx}_N",Z="T_noise",WP="WP",VN="VN",Wet="Wet",**({"MK":"MK"} if mk else {}))
    if n=="Asphalt": m.cu(U+"float d=distance(WP,CP); return Texture2DSample(D,DSampler,uv).rgb*float3(1.0,0.60,0.28)*CA*CA*Night*1.5*smoothstep(7000,14000,d)*step(0.7,n.z)*(1-0.8*MK.x);",F3,X.MP_EMISSIVE_COLOR,MK="MK",D=f"T_{tx}_D",WP="WP",VN="VN",CA="VA",CP="CP",Night="Night")
    m.done()
if "-remat" in CL or not EA.does_asset_exist(MD+"/M_Asphalt"):
    surf("Asphalt","asphalt",5.5,2.75,.78,.3,.62); surf("Concrete","concrete",9.7,7.9,.82,.2,.95,nst=.55); surf("Tile","tile",3,1.5,.42,.35,1.05); surf("Plaster","plaster",5,4,.85,.2,.92); surf("Paver","paver",2.3,2.3,.82,.2,1.0); surf("Ground","ground",6,2,.88,.2,.9,rock=True); surf("Bark","concrete",1.2,2,.92,.1,1.2)
    for n,mt in(("Paint",0.),("Metal",.85)):
        m=Mt(n); m.cu("float g=Texture2DSample(Z,ZSampler,float2(WP.x+WP.y,WP.z)/170.0).r; return C.rgb*(CA>0.99?IC:float3(1,1,1))*lerp(0.68,1.08,g);",F3,X.MP_BASE_COLOR,C="VC",CA="VA",IC="IC",Z="T_noise",WP="WP"); m.cu("float g=Texture2DSample(Z,ZSampler,float2(WP.x+WP.y,WP.z)/90.0).r; return saturate((CA>0.99?0.5:CA)+0.25*(g-0.5));",F1,X.MP_ROUGHNESS,CA="VA",Z="T_noise",WP="WP"); m.k(mt,X.MP_METALLIC); m.done()
    m=Mt("Glow"); m.cu("return C.rgb*0.6;",F3,X.MP_BASE_COLOR,C="VC"); m.cu("return pow(C.rgb,1.2)*(CA>0.9?lerp(0.5,9.0,Night):lerp(0.03,2.4,Night));",F3,X.MP_EMISSIVE_COLOR,C="VC",CA="VA",Night="Night"); m.k(.2,X.MP_ROUGHNESS); m.done()
    m=Mt("GlowCar"); m.cu("return C.rgb*0.6;",F3,X.MP_BASE_COLOR,C="VC"); m.cu("return pow(C.rgb,1.2)*(CA>0.9?lerp(0.5,9.0,Night):lerp(0.03,2.4,Night));",F3,X.MP_EMISSIVE_COLOR,C="VC",CA="VA",Night="Night"); m.k(.2,X.MP_ROUGHNESS); m.done()   # 与 Glow 相同，给公交、列车用
    CELL="float r=frac(IR*7.31+dot(floor(WP/float3(290,290,300)),float3(0.371,0.713,0.197))); float k=floor(frac(r*13.7)*8); float2 q=(float2(fmod(k,4),floor(k/4))+clamp(UV,0.02,0.98))*float2(0.25,0.5); float3 c=Texture2DSample(D,DSampler,q).rgb;"
    m=Mt("Window"); I=dict(D="T_windows_D",UV="UV",IR="IR",WP="WP"); m.cu(CELL+"return c*0.55;",F3,X.MP_BASE_COLOR,**I)
    m.cu(CELL+"float on=step(frac(r*31.7),0.10+0.48*Night)*step(0.02,Night); float h=frac(r*57.1); float3 w=h<0.62?float3(1,0.62,0.30):h<0.88?float3(0.92,0.95,1.0):float3(0.30,0.55,1.0); return (c*0.9+0.10)*w*on*lerp(0.6,2.4,frac(r*91.3))*Night*1.6;",F3,X.MP_EMISSIVE_COLOR,Night="Night",**I); m.k(.09,X.MP_ROUGHNESS); m.k(.75,X.MP_SPECULAR); m.done()
    m=Mt("Shop"); m.cu(CELL+"return c*0.7;",F3,X.MP_BASE_COLOR,**{**I,"D":"T_shops_D"}); m.cu(CELL+"return pow(c,1.35)*lerp(0.30,1.35,Night);",F3,X.MP_EMISSIVE_COLOR,Night="Night",**{**I,"D":"T_shops_D"}); m.k(.35,X.MP_ROUGHNESS); m.done()
    SG="float r=frac(IR*97.17); float2 q=C.r>0.5?float2((floor(r*16)+UV.x)/16.0,0.5+UV.y*0.5):float2((floor(frac(r*7.7)*4)+UV.x)/4.0,(floor(r*8)+UV.y)/16.0); float3 c=Texture2DSample(D,DSampler,q).rgb;"
    J=dict(D="T_signs_D",UV="UV",IR="IR",WP="WP",C="VC"); m=Mt("Sign"); m.cu(SG+"return c*0.8;",F3,X.MP_BASE_COLOR,**J); m.cu(SG+"float fl=frac(r*23.3)<0.14?step(0.25,frac(sin(floor(TM*6.0+r*50))*43.7)):1; return c*c*lerp(0.12,3.6,Night)*fl;",F3,X.MP_EMISSIVE_COLOR,Night="Night",TM="TM",**J); m.k(.4,X.MP_ROUGHNESS); m.done()
    m=Mt("StationSign",blend_mode=u.BlendMode.BLEND_MASKED,two_sided=True); J=dict(D="T_station_D",UV="UV"); m.cu("return float3(0.01,0.32,0.26);",F3,X.MP_BASE_COLOR,UV="UV"); m.cu("return float3(0.05,1.0,0.80)*lerp(0.05,6,Night);",F3,X.MP_EMISSIVE_COLOR,Night="Night"); m.cu("return Texture2DSample(D,DSampler,UV).r;",F1,X.MP_OPACITY_MASK,**J); m.k(.4,X.MP_ROUGHNESS); m.done()
    m=Mt("Guide"); m.cu("return Texture2DSample(D,DSampler,UV).rgb*0.8;",F3,X.MP_BASE_COLOR,D="T_guide_D",UV="UV"); m.cu("float3 c=Texture2DSample(D,DSampler,UV).rgb; return CA>0.9?pow(c,1.55)*lerp(0.12,1.15,Night):c*0.22*Night;",F3,X.MP_EMISSIVE_COLOR,D="T_guide_D",UV="UV",CA="VA",Night="Night"); m.k(.35,X.MP_ROUGHNESS); m.done()
    m=Mt("Mural"); m.cu("float g=Texture2DSample(Z,ZSampler,WP.xz/600.0).r; return Texture2DSample(D,DSampler,UV).rgb*lerp(0.6,0.95,g);",F3,X.MP_BASE_COLOR,D="T_mural_D",UV="UV",Z="T_noise",WP="WP"); m.k(.7,X.MP_ROUGHNESS); m.done()
    for n in("Leaf1","Leaf2"):
        m=Mt(n,blend_mode=u.BlendMode.BLEND_MASKED,two_sided=True,shading_model=u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE,tangent_space_normal=False); D=dict(D="T_"+n.lower()+"_D",UV="UV"); m.cu("float4 t=Texture2DSample(D,DSampler,UV); return t.rgb*C.rgb*IC*1.05*lerp(float3(0.80,0.92,0.82),float3(1.18,1.05,0.80),IR);",F3,X.MP_BASE_COLOR,C="VC",IC="IC",IR="IR",**D)
        m.cu("return Texture2DSample(D,DSampler,UV).a;",F1,X.MP_OPACITY_MASK,**D); m.cu("float4 t=Texture2DSample(D,DSampler,UV); return t.rgb*C.rgb*float3(0.62,0.70,0.28)*0.34;",F3,X.MP_SUBSURFACE_COLOR,C="VC",**D); m.cu("return normalize(VN);",F3,X.MP_NORMAL,VN="VN"); m.cu("return 0.82-0.15*Wet;",F1,X.MP_ROUGHNESS,Wet="Wet"); m.k(.06,X.MP_SPECULAR); m.done()
    m=Mt("CarPaint"); m.cu("return C.rgb*(CA>0.99?IC:float3(1,1,1));",F3,X.MP_BASE_COLOR,C="VC",CA="VA",IC="IC"); m.k(.22,X.MP_ROUGHNESS); m.k(.25,X.MP_METALLIC); m.k(.6,X.MP_SPECULAR); m.done()
    m=Mt("Ped"); m.cu("return C.rgb*(CA>0.99?IC:float3(1,1,1));",F3,X.MP_BASE_COLOR,C="VC",CA="VA",IC="IC"); m.cu("return CA<0.52?0.42:CA<0.58?0.50:0.84;",F1,X.MP_ROUGHNESS,CA="VA")
    x=m.cu("float a=UV.x*0.52*sin(TM*5.6+IR*61.0); float d=UV.y*100.0; return float3(d*sin(a),0,d*(1-cos(a)));",F3,None,UV="UV",TM="TM",IR="IR"); y=m.e(u.MaterialExpressionTransform,transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_INSTANCE,transform_type=u.MaterialVectorCoordTransform.TRANSFORM_WORLD); ME.connect_material_expressions(x,"",y,"") or log("SA_CITY 行人位移连线失败"); ME.connect_material_property(y,"",X.MP_WORLD_POSITION_OFFSET); m.done()
    m=Mt("Human"); m.cu("float3 t=Texture2DSample(D,DSampler,UV).rgb; float l=dot(t,float3(0.3,0.59,0.11)); float k=C.b*step(0.45,frac(IR*13.7))*0.75; return lerp(t,l*IC*1.9,k)*0.92;",F3,X.MP_BASE_COLOR,D="T_people_D",UV="UV",C="VC",IC="IC",IR="IR"); m.cu("return CA<0.52?0.45:CA<0.58?0.52:0.86;",F1,X.MP_ROUGHNESS,CA="VA"); m.k(.35,X.MP_SPECULAR)
    x=m.cu("float w=C.r*2-1; w=abs(w)<0.02?0:w; float a=w*0.52*sin(TM*5.6+IR*61.0); float d=C.g*100.0; return float3(d*sin(a),0,d*(1-cos(a)));",F3,None,C="VC",TM="TM",IR="IR"); y=m.e(u.MaterialExpressionTransform,transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_INSTANCE,transform_type=u.MaterialVectorCoordTransform.TRANSFORM_WORLD); ME.connect_material_expressions(x,"",y,"") or log("SA_CITY 行人位移连线失败"); ME.connect_material_property(y,"",X.MP_WORLD_POSITION_OFFSET); m.done()
    m=Mt("Glass"); m.cu("if(C.g>0.55&&C.g<0.65){float2 f=frac(UV); float md=max(step(f.x,0.06),step(f.y,0.22)); float3 t=Texture2DSample(CT,CTSampler,float2(UV.x,-UV.y)/4.0).rgb; float h=frac(sin(dot(floor(UV),float2(7.1,31.7)))*4375.5); return t*lerp(0.35,0.62,h);} return C.g<0.2?float3(0.02,0.022,0.025):float3(0.035,0.055,0.065)*IC*1.6;",F3,X.MP_BASE_COLOR,C="VC",IC="IC",UV="UV",CT="T_curtain_D"); m.cu("if(C.g>0.55&&C.g<0.65){float2 q=floor(UV); float h=frac(sin(dot(q,float2(12.99,78.23)))*43758.5); float fl=frac(sin(q.y*7.13+3.1)*917.3); float2 f=frac(UV); float w=step(0.06,f.x)*step(0.22,f.y); float zn=frac(dot(floor(WP.xy/6000.0),float2(0.37,0.71))); return step(h,0.12+0.22*zn+(fl>0.88?0.5:0))*w*Night*lerp(0.10,0.9,frac(h*91.7))*(frac(h*57.1)<0.55?float3(1,0.70,0.40):float3(0.72,0.86,1));} float r=frac(IR*7.31+dot(floor(WP/float3(330,330,300)),float3(0.371,0.713,0.197))); return step(frac(r*31.7),0.10+0.30*frac(dot(floor(WP.xy/6000.0),float2(0.37,0.71))))*(C.g<0.2?0:C.g<0.7?0.08:1)*Night*lerp(0.06,0.95,frac(r*91.3))*(frac(r*57.1)<0.6?float3(1,0.72,0.42):float3(0.75,0.88,1));",F3,X.MP_EMISSIVE_COLOR,C="VC",IR="IR",WP="WP",Night="Night",UV="UV"); m.k(.06,X.MP_ROUGHNESS); m.k(1.,X.MP_SPECULAR); m.done()
    m=Mt("Water",tangent_space_normal=False); m.cu("return float3(0.085,0.082,0.050);",F3,X.MP_BASE_COLOR,WP="WP"); m.cu("float3 a=UnpackNormalMap(Texture2DSample(N,NSampler,WP.xy/2600.0+float2(TM*0.010,TM*0.006))); float3 b=UnpackNormalMap(Texture2DSample(N,NSampler,WP.xy/900.0-float2(TM*0.012,-TM*0.016))); float2 q=(a.xy*0.6+b.xy*0.5)*0.22; return normalize(float3(q,1));",F3,X.MP_NORMAL,N="T_water_N",WP="WP",TM="TM"); m.k(.07,X.MP_ROUGHNESS); m.k(.6,X.MP_SPECULAR); m.done()
    log("SA_CITY 材质完成")
if "-remat" in CL or not EA.does_asset_exist(MD+"/M_Blink"):               # 封路施工件：标志图集（夜里略带反光膜亮度）与警示灯（各件相位不同）
    m=Mt("Work"); m.cu("float g=Texture2DSample(Z,ZSampler,float2(WP.x+WP.y,WP.z)/170.0).r; return Texture2DSample(D,DSampler,UV).rgb*lerp(0.72,1.05,g);",F3,X.MP_BASE_COLOR,D="T_work_D",UV="UV",Z="T_noise",WP="WP"); m.cu("return Texture2DSample(D,DSampler,UV).rgb*0.10*Night;",F3,X.MP_EMISSIVE_COLOR,D="T_work_D",UV="UV",Night="Night"); m.k(.42,X.MP_ROUGHNESS); m.done()
    m=Mt("Blink"); m.cu("return C.rgb*0.55;",F3,X.MP_BASE_COLOR,C="VC"); m.cu("float t=frac(TM*0.95+frac(IR*17.3)); float on=smoothstep(0,0.04,t)*(1-smoothstep(0.34,0.46,t)); return C.rgb*(0.04+on*lerp(2.2,14.0,Night));",F3,X.MP_EMISSIVE_COLOR,C="VC",TM="TM",IR="IR",Night="Night"); m.k(.25,X.MP_ROUGHNESS); m.done()
    log("SA_CITY 施工材质完成")
if "-remat" in CL or "-trainglass" in CL or not EA.does_asset_exist(MD+"/M_TrainGlass"):          # 列车车窗：UV 是车内米数。白天深色玻璃，夜里透出车厢灯光（顶灯、对面车窗、座椅与站着的人，按视线俯仰错位出纵深）
    m=Mt("TrainGlass"); m.k(.06,X.MP_ROUGHNESS); m.k(.6,X.MP_SPECULAR); m.cu("return float3(0.018,0.022,0.026);",F3,X.MP_BASE_COLOR,C="VC")
    m.cu("""float3 v=normalize(WP-CP); float t=clamp(v.z/max(length(v.xy),0.2),-1.2,1.2); float zc=UV.y+t*1.5, zf=UV.y+t*2.7;
float3 c=float3(1,0.80,0.55)*lerp(0.55,1.0,saturate((zf-0.5)/1.8)); float fx=abs(frac(UV.x/2.05)-0.5); c*=lerp(0.35,1,1-smoothstep(0.05,0.08,zf-0.95)*(1-smoothstep(1.9,1.94,zf))*smoothstep(0.14,0.17,fx));
c+=float3(1,0.92,0.78)*1.9*smoothstep(2.12,2.18,zc)*(1-smoothstep(2.30,2.36,zc)); c*=lerp(0.30,1,smoothstep(0.92,0.98,zf));
float n=floor(UV.x/0.62); float h=frac(sin(n*12.9898+floor(IR*97)*4.1)*43758.5); float2 q=float2((frac(UV.x/0.62)-0.5)*0.62+(h-0.5)*0.16,UV.y+t*0.9-(1.34+0.22*frac(h*7.3))); float b=min(length(q*float2(1.2,1))-0.105,min(max(abs(q.x)-0.055,abs(q.y+0.10)-0.08),length(max(abs(q-float2(0,-0.87))-float2(0.13,0.63),0))-0.08)); c*=lerp(1,0.16,step(h,0.55)*(1-smoothstep(-0.01,0.015,b)));
return c*Night*0.42+float3(1,0.85,0.62)*0.012;""",F3,X.MP_EMISSIVE_COLOR,WP="WP",CP="CP",UV="UV",IR="IR",Night="Night"); m.done(); log("SA_CITY 列车车窗材质完成")
if "-nobake" not in CL:
    f=PR+"/Content/Data/city_mesh.bin"; n=u.SACityLib.bake_meshes(f,SD,MD); log("SA_CITY 烘焙网格 %d"%n)
    b=open(f,"rb").read(); o=8; out=[]; q=PR+"/Content/Data/city_static.txt"; off={l.split()[0] for l in open(q).read().split("\n") if l.endswith(" 0")} if os.path.exists(q) else set()   # cut_roads.py 关掉碰撞的画面网格
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        nm=b[o:o+48].split(b"\0")[0].decode(); col,_n,ns=struct.unpack_from("<iii",b,o+48); o+=60
        for _ in range(ns): nv,nt=struct.unpack_from("<ii",b,o+48); o+=56+nv*36+nt*12
        if nm[:2] in("W_","C_","L_","S_") and nm not in("S_h","S_v"): out.append("%s %d"%(nm,0 if nm in off or col!=1 else 1))
    open(PR+"/Content/Data/city_static.txt","w").write("\n".join(out)); log("SA_CITY 固定网格 %d"%len(out))
L=u.get_editor_subsystem(u.LevelEditorSubsystem); A=u.get_editor_subsystem(u.EditorActorSubsystem); M="/Game/Maps/Lizibei"
if EA.does_asset_exist(M): L.load_level(M); [A.destroy_actor(a) for a in A.get_all_level_actors() if not isinstance(a,(u.WorldSettings,u.Brush))]
else: L.new_level(M)
BAD=[]
def setp(o,**k):
    for n,x in k.items():
        try: o.set_editor_property(n,x)
        except Exception as e: BAD.append((type(o).__name__,n))
def sp(c,z=0,r=u.Rotator(0,0,0)): return A.spawn_actor_from_class(c,u.Vector(0,0,z),r)
def comp(a,c): return a.get_component_by_class(c)
sp(u.SACity).set_actor_label("李子坝城市")
s=comp(sp(u.DirectionalLight,30000,u.Rotator(roll=0,pitch=-38,yaw=35)),u.DirectionalLightComponent); s.set_mobility(u.ComponentMobility.MOVABLE); setp(s,intensity=4.2,atmosphere_sun_light=True,light_source_angle=1.2,volumetric_scattering_intensity=1.2,cast_cloud_shadows=False)
sp(u.SkyAtmosphere); k=comp(sp(u.SkyLight,30000),u.SkyLightComponent); k.set_mobility(u.ComponentMobility.MOVABLE); setp(k,real_time_capture=True,intensity=1.5)
c=comp(sp(u.VolumetricCloud),u.VolumetricCloudComponent); setp(c,layer_bottom_altitude=1.6,layer_height=5.,view_sample_count_scale=.6,shadow_view_sample_count_scale=.4)
f=comp(sp(u.ExponentialHeightFog),u.ExponentialHeightFogComponent); setp(f,fog_density=.02,fog_height_falloff=.055,fog_max_opacity=.96,enable_volumetric_fog=True,volumetric_fog_scattering_distribution=.45,volumetric_fog_extinction_scale=1.1,volumetric_fog_distance=9000.)
v=sp(u.PostProcessVolume); st=v.get_editor_property("settings")
for n,x in dict(auto_exposure_method=u.AutoExposureMethod.AEM_MANUAL,auto_exposure_apply_physical_camera_exposure=False,auto_exposure_bias=0.,bloom_intensity=.75,bloom_threshold=-1.,vignette_intensity=.42,film_grain_intensity=0.,scene_fringe_intensity=.08,motion_blur_amount=.35,color_saturation=u.Vector4(.96,.96,.96,1),color_contrast=u.Vector4(1.10,1.10,1.10,1),color_gain_shadows=u.Vector4(.94,1.0,1.06,1),color_gain_highlights=u.Vector4(1.05,1.0,.95,1),lumen_final_gather_quality=1.,lumen_skylight_leaking=.10,local_exposure_shadow_contrast_scale=.72).items(): setp(st,**{"override_"+n:True,n:x})
setp(v,unbound=True,settings=st); sp(u.PlayerStart,20000); ok=L.save_current_level(); log("SA_CITY 关卡 ok=%s 未生效属性=%s"%(ok,BAD))
