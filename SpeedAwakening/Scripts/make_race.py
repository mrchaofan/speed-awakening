"""比赛画面材质：光门与光圈的霓虹、幽灵车。生成到 /Game/Race，可重复运行。用法 ue.sh race"""
import unreal as u
AT=u.AssetToolsHelpers.get_asset_tools(); ME=u.MaterialEditingLibrary; EA=u.EditorAssetLibrary; X=u.MaterialProperty; D="/Game/Race"; F1,F3=u.CustomMaterialOutputType.CMOT_FLOAT1,u.CustomMaterialOutputType.CMOT_FLOAT3; bad=0
class Mt:
    def __init__(s,n,**k):
        p=D+"/M_"+n; s.p=p; s.y=0; s.c={}
        if EA.does_asset_exist(p): s.m=u.load_asset(p); ME.delete_all_material_expressions(s.m)
        else: s.m=AT.create_asset("M_"+n,D,u.Material,u.MaterialFactoryNew())
        [s.m.set_editor_property(a,b) for a,b in k.items()]
    def e(s,cls,**k): s.y+=110; x=ME.create_material_expression(s.m,cls,-900,s.y); [x.set_editor_property(a,b) for a,b in k.items()]; return x
    def inp(s,n):
        if n in s.c: return s.c[n]
        if n.startswith("P_"): a,v=n[2:].split("="); r=s.e(u.MaterialExpressionScalarParameter,parameter_name=a,default_value=float(v))
        elif n=="Night": r=s.e(u.MaterialExpressionCollectionParameter); r.set_editor_property("collection",u.load_asset("/Game/City/Materials/MPC_City")); r.set_editor_property("parameter_name",n)
        else: r=s.e(dict(UV=u.MaterialExpressionTextureCoordinate,VC=u.MaterialExpressionVertexColor,PD=u.MaterialExpressionPixelDepth,FR=u.MaterialExpressionFresnel,WP=u.MaterialExpressionWorldPosition,TM=u.MaterialExpressionTime,VN=u.MaterialExpressionVertexNormalWS)[n])
        s.c[n]=r; return r
    def cu(s,code,ty,**I):
        global bad
        x=s.e(u.MaterialExpressionCustom,output_type=ty,code=code); L=[]
        for k in I: i=u.CustomInput(); i.set_editor_property("input_name",k); L.append(i)
        x.set_editor_property("inputs",L)
        for k,v in I.items():
            if not ME.connect_material_expressions(s.inp(v),"",x,k): bad+=1; u.log_warning("SA_RACE 连线失败 %s.%s"%(s.p,k))
        return x
    def out(s,x,prop):
        global bad
        if not ME.connect_material_property(x,"",prop): bad+=1; u.log_warning("SA_RACE 属性失败 %s"%s.p)
    def steady(s,x):
        """按当前曝光反算，昼夜在屏幕上一样亮"""
        global bad
        e=s.e(u.MaterialExpressionEyeAdaptationInverse); n=[str(i) for i in ME.get_material_expression_input_names(e)]
        if not ME.connect_material_expressions(x,"",e,n[0]): bad+=1; u.log_warning("SA_RACE 曝光节点失败 %s"%n)
        return e
    def done(s): ME.recompile_material(s.m); EA.save_loaded_asset(s.m)
UN=dict(shading_model=u.MaterialShadingModel.MSM_UNLIT)
# 白天背景亮，靠颜色浓度而不是亮度显出来，所以昼夜两套系数
# 霓虹：UV.y=1 灯芯；UV.y=0 柔光，沿 UV.x 向两侧衰减。Near>0 时只在这个距离内显示（地面箭头）
m=Mt("RaceNeon",blend_mode=u.BlendMode.BLEND_TRANSLUCENT,two_sided=True,**UN)
m.out(m.steady(m.cu("float core=UV.y>0.5; float3 c=pow(C.rgb,lerp(2.1,1.6,Night)); return lerp(c*lerp(1.1,1.35,Night),lerp(c,float3(1,1,1),lerp(0.05,0.30,Night))*lerp(1.7,2.6,Night),core)*(1+Fl*1.6);",F3,UV="UV",C="VC",Fl="P_Flash=0",Night="Night")),X.MP_EMISSIVE_COLOR)
m.out(m.cu("float core=UV.y>0.5; float x=UV.x*2-1; float g=exp(-x*x*5.0)-0.0067; float far=Nr>0?1-smoothstep(Nr*0.6,Nr,PD):1; return saturate(lerp(g*lerp(0.62,0.42,Night),1,core)*A*(1+Fl*0.6))*far*smoothstep(120,420,PD);",F1,UV="UV",A="P_Amt=1",Fl="P_Flash=0",Nr="P_Near=0",PD="PD",Night="Night"),X.MP_OPACITY)
m.done()
# 幽灵车：抖动镂空而不是真半透明，自身前后遮挡正确，看不到车里的零件；边缘亮、中间暗
m=Mt("RaceGhost",blend_mode=u.BlendMode.BLEND_MASKED,two_sided=False,used_with_nanite=True,dither_opacity_mask=True,**UN)
fr=m.e(u.MaterialExpressionFresnel,exponent=2.2,base_reflect_fraction=0.04); m.c["FR"]=fr
m.out(m.steady(m.cu("return lerp(float3(0.020,0.075,0.110),float3(0.22,0.95,1.25),saturate(F*1.15));",F3,F="FR")),X.MP_EMISSIVE_COLOR)
m.out(m.cu("return saturate(A*lerp(0.55,1.35,F));",F1,A="P_Amt=0.6",F="FR"),X.MP_OPACITY_MASK)
m.done()
# 雨丝：UV.x 每 1 一列，UV.y 沿下落方向（米）；三层圆筒套着镜头（SASky.cpp RainMesh）。顶点色 R 为两端淡出，G 为第几层
m=Mt("Rain",blend_mode=u.BlendMode.BLEND_TRANSLUCENT,two_sided=True,**UN)
m.out(m.steady(m.cu("return float3(0.74,0.80,0.86)*lerp(0.95,0.20,Night);",F3,Night="Night")),X.MP_EMISSIVE_COLOR)
m.out(m.cu("float w=max(fwidth(UV.x),0.02); float c=floor(UV.x); float h=frac(sin(c*127.1)*43758.5453),h2=frac(h*91.73); float v=UV.y*0.5+Ph*lerp(0.88,1.12,h2)+h*37.0; float r=frac(sin(floor(v)*269.5+c*183.3)*43758.5453); float f=frac(v); float st=smoothstep(0,0.05,f)*(1-smoothstep(Ln*0.55,Ln,f)); float x=abs(frac(UV.x)-0.5-(h2-0.5)*0.5); float ln=(1-smoothstep(0.03,0.03+w,x))*saturate(0.09/w); return saturate(ln*st*step(r,0.62*Amt)*C.r*lerp(0.34,0.20,saturate(C.g*2)));",F1,UV="UV",C="VC",Ph="P_Ph=0",Ln="P_Ln=0.2",Amt="P_Amt=0",Night="Night"),X.MP_OPACITY)
m.done(); u.log_warning("SA_RACE 资产完成 失败 %d"%bad)
