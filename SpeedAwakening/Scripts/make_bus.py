"""被撞时用的公交车：与 T_car4 同一外形、同一配色，网格细分到 14 cm 以内，5 种城市材质各加凹陷 → /Game/City/Meshes/T_car4_d。网格先由 stage3/scripts/bus_mesh.py 生成。用法 ue.sh bus"""
import unreal as u, os
D0=os.path.join(os.path.abspath(u.Paths.project_dir()),"Scripts"); S=open(D0+"/make_cars.py").read(); exec(S[S.index("SRC=open"):S.index("CT,CM,CS=")].replace("exec(SRC","import glob,json; exec(SRC",1)); CT="/Game/Cars/Textures"; exec(S[S.index("ST=u.MaterialSamplerType"):S.index('LT="float hl')]); MD="/Game/City/Materials"
SM=open(D0+"/make_city.py").read().split("\n"); N=("Glow","CarPaint","Glass")
for n in N: l=[x for x in SM if 'm=Mt("%s")'%n in x][0].strip(); exec(l.replace('Mt("%s")'%n,'Cm("%s_d")'%n))
i=[k for k,x in enumerate(SM) if 'for n,mt in(("Paint",0.)' in x][0]; exec("\n".join(x[4:] for x in SM[i:i+2]).replace("Mt(n)",'Cm(n+"_d")'))
r=u.SACityLib.bake_meshes(RT+"/stage3/export/_bus_d.bin","/Game/City/Meshes",MD); log("SA_BUS 完成 网格 %d"%r)
