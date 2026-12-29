"""读取 Models/Cars/{车}/ 里的独立零件模型（.glb）按 car.json 拼装，导出给引擎：每车一个 SAM1（玩家零件 + 原厂轮 + 车流合并版），一个通用轮毂库，以及 cars.json。
用法 export_cars.py [id...]；不带参数导出全部已建成的车。引擎侧车坐标：前后轴中点为原点，x 朝车头，z=0 为地面。"""
import sys,os,glob,pickle,json; sys.path[:0]=["stage3/scripts","stage2/scripts"]; import numpy as np
from meshlib import G,write; from wheels import wheel,brake,STY,STOCK; from assemble import wheelset,tyre,SPEC,poprot,offset
OUT="stage3/export/"; os.makedirs(OUT,exist_ok=True); BLEND={"CarGlass","CarLens"}
CLR=dict(e46gtr=(.30,.31,.33),ae86=(.80,.80,.78),e30m3=(.42,.015,.012),santana=(.55,.55,.53),golf2=(.02,.09,.05),r34=(.015,.07,.34),supra=(.62,.12,.01),fd3s=(.50,.36,.01),nsx=(.45,.012,.010),evo9=(.78,.78,.77),p993=(.40,.42,.45),r35=(.24,.25,.27),f40=(.50,.010,.008),p406=(.03,.07,.16),v60=(.55,.56,.56))
def mat(m,k): return f"CarBody_{k}" if m=="CarBody" else m
import vehicle_lod
def g_of(L,k,xo,T=None):
    g=G()
    for m,V,N,U,F,c in L: g.add(mat(m,k),np.asarray(V,float)-[xo,0,0],F,U,c,N=N)
    return g
def lampcent(L,name):
    """正 Y 一侧发光三角形的面积重心。一个 primitive 可同时包含多个灯碗和左右两侧。"""
    tris=[v[f] for m,v,n,u,f,c in L if m==name]
    if not tris:return None
    t=np.vstack(tris)
    t=t[t[:,:,1].mean(1)>.075]
    if not len(t):return None
    ar=np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1)
    if not ar.sum():return None
    return np.average(t.mean(1),axis=0,weights=ar)
def car(k):
    import modelize; JM,parts,WS=modelize.load(k); info=JM["info"]; xo=float(sum(info["wx"])/2); mv=0; M={}; names=[]; HG=[dict(name=p["name"],p=[p["pivot"][0]-xo,*p["pivot"][1:]],axis=p["axis"],deg=p["open_deg"]) for p in JM["parts"] if p["axis"]]
    for n,L in parts.items():
        S=[x for x in L if x[0] not in BLEND]; B=[x for x in L if x[0] in BLEND]
        if S: M[f"K_{k}_{n}"]=(g_of(S,k,xo),0,1)
        if B: M[f"KG_{k}_{n}"]=(g_of(B,k,xo),0,0)
        names.append(n)
    wl=[]
    for a,(R,w,y,W,D,Cal) in zip((1,0),WS):
        t="F" if a else "R"; M[f"KW_{k}_{t}"]=(g_of(list(W)+list(D),k,0),0,1); M[f"KB_{k}_{t}"]=(g_of(Cal,k,0),0,1); wl.append(dict(bump_m=JM["wheels"][1-a]["bump_m"],x=float(info["wx"][a])-xo,y=float(y),r=float(R),w=float(w)))
    # 车流与审阅文件的 LOD2 用同一组简化参数。只转动真正的升灯件，一次简化供两态复用。
    low=vehicle_lod.reduce({p['name']:parts[p['name']] for p in JM['parts'] if not p['optional']},2)
    wheels=vehicle_lod.reduce({'Wheel'+str(a):list(w)+list(d)
                              for a,(r,width,y,w,d,cal) in zip((1,0),WS)},2)
    for up in ((0,1) if "PopUp" in parts else (0,)):
        g=G()
        for n,L in low.items():
            if n=='PopUp' and up:L=poprot(L,info['pop'])
            for m,V,N,U,F,c in vehicle_lod.traffic(L):
                g.add(mat(m,k),np.asarray(V,float)-[xo,0,0],F,U,c,N=N)
        for a,(R,w,y,W,D,Cal) in zip((1,0),WS):
            for s in (1,-1):
                for m,V,N,U,F,c in wheels['Wheel'+str(a)]:
                    g.add(mat(m,k),V*[1,s,1]+[info["wx"][a]-xo,s*y,R],F if s>0 else F[:,::-1],U,c,N=N*[1,s,1])
        M[f'T_car_{k}'+('_up' if up else '')]=(g,0,1)
    if k=="santana":                                                          # 出租车：同一车身加无字顶灯
        t=G(); t.d={m:list(v) for m,v in g.d.items()}; t.box("CarPart",(-.10,0,info["H"]+.005),(.24,.50,.02),(.03,.03,.03,.5)); t.box("TaxiGlow",(-.10,0,info["H"]+.075),(.15,.44,.12),(1,.62,.16,1)); M["T_car_taxi"]=(t,0,1)
    write(OUT+k+".bin",M); allp=[x for x in(poprot(parts["PopUp"],info["pop"]) if "PopUp" in parts else parts["LampF"])]; h=lampcent(allp,"CarLampH"); t=lampcent(parts["LampR"],"CarLampT"); s=SPEC[k]
    h=[float(h[0]-xo),float(h[1]),float(h[2])] if h is not None else [info["L"]-.2-xo,info["W"]*.37,float(info["lampz"][0])]; t=[float(t[0]-xo),float(t[1]),float(t[2])] if t is not None else [.05-xo,info["W"]*.38,float(info["lampz"][1])]
    P_=info.get("pop") or (0,0,0)
    links=[dict(child=x['name'],parent=x['parent']) for x in JM['parts'] if x.get('parent')]
    J=dict(id=k,links=links,explode={n:offset(n,k) for n in names},name=s["model_full"],code=s.get("chassis_code") or "",years=f"{s.get('year_from')}–{s.get('year_to') or '今'}",engine=s.get("engine_code") or "",power=s.get("power_kw") or 0,torque=s.get("torque_nm") or 0,mass=s.get("curb_weight_kg") or 0,drive=s.get("drivetrain") or "",L=info["L"],W=info["W"],H=info["H"],xo=xo,wheels=wl,head=h,tail=t,pop=P_[2],popx=float(P_[0])-xo if P_[2] else 0,popz=float(P_[1]),color=CLR[k],hinges=HG,rr=STOCK[k][1],parts=names,tris=int(sum(len(x[4]) for L in parts.values() for x in L)))
    # 同一个零件可能只有实体、只有透镜，或两者都有。清单中只列本次实际导出的载荷。
    J['part_meshes']=[m for m in M if m.startswith(('K_', 'KG_'))]
    print(k,"父子连接",len(links),"网格",len(M),"面",J["tris"],"灯",np.round(h,2),np.round(t,2),"轮",[round(x["y"],2) for x in wl]); return J
def styles():
    M={}
    import carglb
    # 与原厂件一样，从实际游戏零件源读取，不能另造一套无关的盘、钳。
    spec=json.load(open('Models/Wheels/wheels.json'))
    for s in spec['styles']:
        M['KW_'+s]=(g_of(carglb.read(f'Models/Wheels/{s}.glb'),'e46gtr',0),0,1)
    for end,path in zip(('F','R'),spec['caliper']):
        M['KB_Custom_'+end]=(g_of(carglb.read('Models/Wheels/'+path),'e46gtr',0),0,1)
    write(OUT+"_wheels.bin",M)
if __name__=="__main__":
    from multiprocessing import Pool
    ids=sys.argv[1:] or [k for k in STOCK if os.path.exists(f"Models/Cars/{k}/car.json")]
    if not sys.argv[1:]: styles()
    with Pool(int(os.environ.get('SA_WORKERS',3))) as p: R=p.map(car,ids,chunksize=1)
    f="SpeedAwakening/Content/Data/cars.json"; J=json.load(open(f)) if os.path.exists(f) else []; J={x["id"]:x for x in J}; J.update({x["id"]:x for x in R}); json.dump([J[k] for k in STOCK if k in J],open(f,"w"),ensure_ascii=False,indent=1)
