"""把建模结果拆成独立零件模型：Models/Cars/{车}/{零件}.glb + car.json（拼装清单）。之后游戏只读这些文件。
用法 modelize.py [id...]。零件局部原点在铰链/安装点；玻璃跟着所属的门或掀背门走。"""
import sys,os,json,pickle,numpy as np; sys.path[:0]=["stage3/scripts","stage2/scripts"]
import carglb; from assemble import wheelset; from wheels import wheel,brake,STY,STOCK
ROOT="Models/Cars/"; HATCH=("golf2","v60","ae86","supra","fd3s"); FRONT=("e30m3","f40")          # 掀背；机盖前铰链
CN=dict(Body="车身骨架与车顶",BumperF="前保险杠",BumperR="后保险杠",DoorL="左前门",DoorR="右前门",DoorRL="左后门",DoorRR="右后门",FenderL="左前翼子板",FenderR="右前翼子板",Floor="底盘",Glass="固定玻璃",Hood="发动机盖",LampF="前灯总成",LampR="尾灯总成",SkirtL="左侧裙",SkirtR="右侧裙",Trunk="后备箱盖",Interior="内饰",MirrorL="左后视镜",MirrorR="右后视镜",Spoiler="原厂尾翼",Spoiler_gt="GT 高翼",Spoiler_duck="鸭尾",Lip_cf="碳纤维前铲",Skirt_cf="碳纤维侧裙",Diff_cf="碳纤维扩散器",Engine="发动机舱",PopUp="跳灯总成")
from glazing import parent,SIDE
from mesh_integrity import finalize
from arches import BUMP_MM
CN.update(Diffuser='原厂扩散器',Exhaust='尾管总成',FuelDoorL='后翻罩左加油口盖',FuelDoorR='后翻罩右加油口盖',WiperF='前雨刮总成',WiperR='后雨刮总成',FuelDoor='加油口盖',Glass='前风挡及密封条',Backglass='后风挡及密封条',TailgateLamp='后盖灯组',Reflector='后保险杠反光片')
for code,label in [('WindowF','前门窗'),('WindowR','后门窗'),('FrontVent','前门三角窗'),('RearVent','后门三角窗'),('Quarter','后侧定窗')]:
    for suffix,hand in [('L','左'),('R','右')]:CN[code+suffix]=hand+label+'及密封条'
def title(k,n):
    if n in ('GrilleL','GrilleR'):return ('左' if n.endswith('L') else '右')+'肾形格栅总成'
    if n=='PlateF':return '前牌照架及固定座'
    if n=='Grille':return '前格栅总成'
    if n.startswith('Duct'):return ('左' if n.endswith('L') else '右')+'前杠'+('下' if 'Lower' in n else '')+'导风口'
    if n.startswith('Intake'):return '前杠进气格栅'+('上' if n.endswith('Upper') else '下' if n.endswith('Lower') else '')
    if n=='Intercooler':return '中冷器总成'
    special={('f40','Hood'):'整体前翻罩',('f40','Trunk'):'整体后翻发动机罩',('p993','Hood'):'前行李厢盖',
             ('p993','Trunk'):'后置发动机盖',('nsx','Trunk'):'后盖及通风区',('nsx','Hood'):'前舱盖'}
    if n=='Trunk' and k in HATCH:return '掀背尾门'
    return special.get((k,n),CN.get(n,n))
def hinge(k,n,L,info):
    """→ (铰链点, 轴, 开启角度°)：按右手系绕轴旋转；没有铰链的返回安装中心"""
    B=[x[1] for x in L if x[0]=="CarBody"] or [x[1] for x in L]; V=np.vstack(B); lo,hi=V.min(0),V.max(0); mid=(lo+hi)/2
    if n.startswith('Door'):
        # 安装耳在门前角，铰轴接近外门皮切平面。过度向内会在开启初段割穿翼板。
        side=1 if mid[1]>0 else -1
        leading=V[V[:,0]>=hi[0]-.09]
        # F40、NSX 座舱收腰明显，略向车内倾的上铰点使后角在开启时随之上升。
        axis=np.array([0.,-.055*side if k in ('f40','nsx') else 0.,1.])
        axis=(axis/np.linalg.norm(axis)).tolist()
        return [float(hi[0]+.015),float(side*(np.abs(leading[:,1]).max()+.003)),
                float(np.median(leading[:,2]))],axis,-62.*side
    if n in ('Hood','Trunk'):
        # 两铰点连线落在盖板最外一对转角。掀背门前缘转到车顶，F40 翻罩则在车端下铰。
        ahead=(n=='Hood' and k in FRONT) or (n=='Trunk' and k!='f40')
        x=float(hi[0]+.008 if ahead else lo[0]-.008)
        q=V[np.abs(V[:,0]-x)<.110]
        h=float(max(q[:,2])+.013)
        if k=='f40':
            x,h=(info['L']-.050,.350) if n=='Hood' else (-.006,.446)
            a=51. if n=='Hood' else -48.
        elif n=='Hood':a=58. if ahead else -55.
        else:a=62.
        return [x,0.,h],[0,1,0],a
    if n=="PopUp" and info.get("pop"): x,z,a=info["pop"]; return [float(x),0.,float(z)],[0,1,0],-float(a)
    return [float(mid[0]),float(mid[1]) if abs(mid[1])>.2 else 0.,float(lo[2])],None,0.
def one(k):
    info,parts=pickle.load(open(f"stage3/build/{k}.pkl","rb"))
    if 'Backglass' not in parts or len([pn for pn,L in parts.items() if any(x[0]=='CarGlass' for x in L)])!=2+2*len(SIDE[k]):
        raise ValueError(k+' 缺少有归属的车窗，请先从母面重建')
    d=ROOT+k
    os.makedirs(d,exist_ok=True)
    R=[]
    for n,L in parts.items():
        if not L: continue
        L=finalize(L,k+'/'+n)
        host=info.get('intake_parents',{}).get(n,parent(k,n))
        if host and host not in parts:raise KeyError((n,host))
        if not L: raise ValueError(f'{k}/{n} 空零件')
        p,ax,a=hinge(k,n,L,info)
        motion=dict(axis=ax,open_deg=a,parent=host)
        t=carglb.write(f"{d}/{n}.glb",f"{k}_{n}",L,p,motion)
        R.append(dict(name=n,title=title(k,n),file=n+".glb",pivot=p,optional="_" in n,tris=t,**motion))
    W=[]
    for a,(r,w,y,Wh,D,Cal) in zip((1,0),wheelset(k,info)):
        t="F" if a else "R"; carglb.write(f"{d}/Wheel_{t}.glb",f"{k}_Wheel_{t}",finalize(list(Wh)+list(D),k+"/wheel")); carglb.write(f"{d}/Caliper_{t}.glb",f"{k}_Caliper_{t}",finalize(Cal,k+"/caliper")); W.append(dict(axle=t,bump_m=BUMP_MM[k][1-a]*.001,file=f"Wheel_{t}.glb",caliper=f"Caliper_{t}.glb",x=float(info["wx"][a]),y=float(y),r=float(r),w=float(w)))
    old=set(os.listdir(d))-{x["file"] for x in R}-{f for x in W for f in(x["file"],x["caliper"])}-{"car.json","surface.json"}
    cv=lambda o:o.tolist() if hasattr(o,"tolist") else str(o); json.dump(dict(id=k,units="m",surface="surface.json",version=2,axes="x 车头, y 左, z 上；glb 内为 glTF 标准轴",parts=R,wheels=W,info=info),open(d+"/car.json","w"),ensure_ascii=False,indent=1,default=cv); print(k,"零件",len(R),"面",sum(x["tris"] for x in R),"多余文件",sorted(old)); 
def load(k):
    """按清单把零件模型读回来：→ info, {零件:[网格]}, 轮组"""
    d=ROOT+k+"/"; J=json.load(open(d+"car.json")); return J,{p["name"]:carglb.read(d+p["file"]) for p in J["parts"]},[(w["r"],w["w"],w["y"],carglb.read(d+w["file"]),[],carglb.read(d+w["caliper"])) for w in J["wheels"]]
def rims():
    d="Models/Wheels"; os.makedirs(d,exist_ok=True)
    for s in STY:
        W=wheel(.32,.235,s,.68,(.42,.43,.44))
        D,_=brake(.32*.68*.84,cover=bool(STY[s].get('cover')))
        carglb.write(f"{d}/{s}.glb",s,finalize(list(W)+list(D),s))
    for end in ('F','R'):
        _,cal=brake(.32*.68*.84,front=end=='F')
        carglb.write(f"{d}/Caliper_{end}.glb",'Caliper_'+end,finalize(cal,'Caliper_'+end))
    spec=dict(units='m',radius=.32,width=.235,styles=list(STY),caliper=['Caliper_F.glb','Caliper_R.glb'])
    with open(f'{d}/wheels.json','w') as dst:json.dump(spec,dst,indent=2)
if __name__=="__main__":
    from multiprocessing import Pool
    ids=sys.argv[1:] or [k for k in STOCK if os.path.exists(f"stage3/build/{k}.pkl")]
    if not sys.argv[1:]: rims()
    with Pool(4) as p: p.map(one,ids,chunksize=1)
