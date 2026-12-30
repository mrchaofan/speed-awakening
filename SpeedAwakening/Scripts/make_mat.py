"""只重建城市材质：执行 make_city.py 里烘焙网格之前的部分。不重烘网格，不重建关卡。用法 ue.sh mat"""
import unreal as u, os
S=open(os.path.join(os.path.abspath(u.Paths.project_dir()),"Scripts/make_city.py")).read(); S=S[:S.index('if "-nobake" not in CL:')]
a='CL=u.SystemLibrary.get_command_line().lower();'; assert S.count(a)==1; exec(S.replace(a,a+' CL+=" -remat";')); log("SA_MAT 完成")
