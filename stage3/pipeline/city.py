#!/usr/bin/env python3
"""城市流水线总入口（在工程根目录运行，用 .venv/bin/python）：
  city.py update            日常：改完 gen_city / bridge 等生成脚本后运行，改楼、改街具、改道路都走这里。重新生成 → 只合并变化处 → 局部补洞、局部落座 → 裁边、标线、切块 → 全图验证 → 换入正式数据 → 只烘焙变了的网格
  city.py update -n         只算到检查为止，不换入、不烘焙
  city.py full              在隔离工作区完整重建，通过后换入正式数据、更新基准并烘焙。只有动了封洞等修补脚本、或构件本身的形状时才需要
  city.py full -r           以当前正式数据的路线作生成起点
  city.py full -n           只在工作区重建，不换入；之后可用 adopt 收下
  city.py adopt 工作区      把跑完的全量工作区换入正式数据、收为基准并烘焙
  city.py rollback          换回上一版正式数据并烘焙
  city.py status            看基准与正式数据是否一致
基准在 stage3/基准城市/：in（生成前的路线等小文件）、raw（刚生成）、walled（路面与护墙成形后）、mid（封洞落座后、裁边前）、final（完成）、meta.json。复制一律用 APFS 克隆，几乎不占空间。"""
import sys,os,json,time,subprocess,hashlib,shutil,re; from pathlib import Path
R=Path(__file__).resolve().parents[2]; os.chdir(R); LIVE=R/"SpeedAwakening/Content/Data"; BASE=R/"stage3/基准城市"; PREV=R/"stage3/基准城市_上一版正式数据"; PY=[str(R/".venv/bin/python"),"-W","ignore"]; PL=R/"stage3/pipeline"; W=Path("/tmp/sa/city_work"); T0=time.time()
CITY=["city_mesh.bin","city_inst.bin","city_static.txt","city_path.bin","city_move.bin","guards.bin","props.bin","map.bin","roadnet.bin","zones.bin","spots.txt",*[f"route{i}.bin" for i in(1,3,7,9,10)]]; ROUTES=CITY[-5:]; IN=CITY[2:]   # IN：生成与修补会读到的上一版小文件，固定下来，同样的脚本才会得到同样的城市
REPAIR=["guard_segments","seal_city","seal_road","seal_shape","seal_lips","seal_audit","close_city","roadwork_kit","reach_audit","settle_cars","settle_props","plinth","road_block","smooth_all","fast_heights","road_surf","road_walls","road_clip","road_proof","fast_over","road_marks","cut_roads","slivers","split_col","drape_moves","citybin","make_spots"]
MID=["seal_city","seal_road","seal_shape","seal_lips","seal_audit","close_city","roadwork_kit","settle_cars","settle_props","plinth","road_block","smooth_all"]   # 只在全量里跑的修补：改了它们才必须全量；路面、护墙、裁边、标线等每次更新都会整套重算
say=lambda *a:print("[%4.0fs]"%(time.time()-T0),*a,flush=True); sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()[:16]
def die(m,c=1): say("停止：",m); sys.exit(c)
def clone(a,b): shutil.rmtree(b,ignore_errors=True); Path(b).parent.mkdir(parents=True,exist_ok=True); subprocess.run(["cp","-Rc",str(a),str(b)],check=True)
def cp(a,b): t=Path(str(b)+".new"); t.unlink(missing_ok=True); subprocess.run(["cp","-c",str(a),str(t)],check=True); os.replace(t,b)
def hashes(d,L=CITY):
    """city_static.txt 按行排序后再算：烘焙会按网格次序重写它，内容不变、行序会变"""
    return {f:hashlib.sha256("\n".join(sorted(l for l in (d/f).read_text().splitlines() if l)).encode()).hexdigest()[:16] if f=="city_static.txt" else sha(d/f) for f in L if (d/f).exists()}
def repair(root=R): return {n:sha(root/f"stage3/scripts/{n}.py") for n in REPAIR if (root/f"stage3/scripts/{n}.py").exists()}
def meta(): return json.loads((BASE/"meta.json").read_text()) if (BASE/"meta.json").exists() else die("还没有基准，先跑 city.py full")
def step(n,cmd,cwd,log,ok=(0,)):
    s=time.time(); r=subprocess.run([str(x) for x in cmd],cwd=cwd,stdout=open(log,"w"),stderr=subprocess.STDOUT).returncode; say(n,"用时 %.0fs"%(time.time()-s),"" if r in ok else "退出 %d，日志 %s"%(r,log)); return r
def together(jobs,cwd,log):
    s=time.time(); P=[(n,subprocess.Popen([str(x) for x in c],cwd=cwd,stdout=open(f"{log}/{n}.log","w"),stderr=subprocess.STDOUT)) for n,c in jobs]; bad=[n for n,p in P if p.wait()]; say("、".join(n for n,_ in P),"用时 %.0fs"%(time.time()-s)); return bad
def work():
    if W.exists(): shutil.rmtree(W)
    subprocess.run([str(PL/"clone.sh"),str(W)],check=True)
def baseline(w,note):
    """工作区 → 基准。in 是这次生成时读到的路线文件；gen_city 用它让护栏端头避开行车线，必须与下次生成时相同，差异才只来自改动本身"""
    w=Path(w); t=BASE.with_name("基准城市.new"); shutil.rmtree(t,ignore_errors=True); t.mkdir(parents=True); clone(w/"in",t/"in"); clone(w/"raw",t/"raw"); [clone(w/n,t/n) for n in("walled","mid")]; (t/"final").mkdir(); (t/"过程记录").mkdir(); X=w/"SpeedAwakening/Content/Data"; [cp(X/f,t/"final"/f) for f in CITY if (X/f).exists()]; [cp(f,t/"过程记录"/f.name) for f in X.glob("seal_*")]   # 修补的中间记录不进随包数据
    (t/"meta.json").write_text(json.dumps(dict(时间=time.strftime("%Y-%m-%d %H:%M"),来源=note,修补脚本=repair(w),成品=hashes(t/"final")),ensure_ascii=False,indent=1)); old=BASE.with_name("基准城市.old"); shutil.rmtree(old,ignore_errors=True)
    if BASE.exists(): os.replace(BASE,old)
    os.replace(t,BASE); shutil.rmtree(old,ignore_errors=True); say("基准已更新",note)
def publish(d):
    clone(LIVE,PREV); [cp(d/f,LIVE/f) for f in CITY if (d/f).exists()]; say("已换入正式数据；上一版在",PREV.name)
def bake(tex=False):
    log=W/"bake.log"; W.mkdir(parents=True,exist_ok=True); s=time.time(); L=Path("/tmp/sa/gpu.lock")
    while True:                                                          # 同机只让一个引擎任务占显卡
        try: L.mkdir(parents=True); break
        except FileExistsError: time.sleep(.5)
    try: r=subprocess.run([str(R/"SpeedAwakening/Scripts/ue.sh"),"city",*(["-ReTex=t_mark"] if tex else [])],stdout=open(log,"w"),stderr=subprocess.STDOUT).returncode
    finally: L.rmdir()
    t=log.read_text(errors="ignore"); k=re.search(r"跳过未变 (\d+) / (\d+)",t); ok="SA_CITY 关卡 ok=True 未生效属性=[]" in t and k; say("烘焙","重做 %d / %s 个网格"%(int(k[2])-int(k[1]),k[2]) if k else "没有结果","用时 %.0fs"%(time.time()-s)); return ok or die(f"烘焙失败，日志 {log}；可用 city.py rollback 换回")
def check(D,log):
    """每次都查全图，互不依赖的一起跑：路面扫描、几何验证、标线接缝、小地图、重置区、可达性缺口"""
    j=[("路面扫描",["bash",PL/"road_scan.sh",D]),("几何验证",PY+["stage3/scripts/road_proof.py",D]),("小地图",PY+["stage3/scripts/make_map.py","--data",D]),("重置区",PY+["stage3/scripts/zones.py",D]),("标线接缝",PY+["stage3/scripts/marks_check.py",D]),("缺口",PY+["stage3/scripts/reach_audit.py",D,"-o",log])]; bad=together(j,W,log); g=re.findall(r"^(\S+) 处 (\d+)",(Path(log)/"缺口.log").read_text(),re.M)
    if bad or len(g)<7 or any(int(n) for _,n in g): die("检查没过 %s %s，日志 %s"%(bad,[x for x in g if x[1]!="0"],log))
    say("全图缺口 0，几何验证全部成立")
def update(dry):
    m=meta(); c=repair(); d=[k for k in MID if c.get(k)!=m["修补脚本"].get(k)]
    if d: die("修补脚本改过，结果会影响全城，请跑 city.py full："+" ".join(d),3)
    d=[f for f,h in hashes(LIVE).items() if h!=m["成品"].get(f)]
    if d: die("正式数据与基准不一致（有人绕过流水线改过），请跑 city.py full："+" ".join(d),3)
    work(); D="SpeedAwakening/Content/Data"; X=W/D; L=W/"log"; L.mkdir(); [cp(BASE/"in"/f,X/f) for f in IN]; go=lambda n,*c:step(n,PY+[*c],W,L/f"{n}.log") and die(n+"失败，日志 "+str(L/f"{n}.log"))
    go("生成","stage2/scripts/gen_city.py"); clone(X,W/"raw"); (W/"in").mkdir(); [cp(BASE/"in"/f,W/"in"/f) for f in IN]
    go("护栏分段","stage3/scripts/guard_segments.py"); go("路面","stage3/scripts/road_surf.py",D,"raw"); go("护墙","stage3/scripts/road_walls.py",D,"raw"); clone(X,W/"walled"); [cp(BASE/"mid"/f,X/f) for f in CITY if (BASE/"mid"/f).exists()]
    r=step("合并",PY+[PL/"merge.py",BASE/"walled",BASE/"mid",W/"walled",X],W,L/"合并.log",(0,3)); print((L/"合并.log").read_text().strip())
    if r==3: die("这次改动要跑 city.py full",3)
    if r: die("合并失败")
    go("补洞",PL/"patch.py",X); go("落座",PL/"local.py",X); clone(X,W/"mid")
    go("裁边","stage3/scripts/road_clip.py",D); go("标线","stage3/scripts/road_marks.py",D); go("切块","stage3/scripts/cut_roads.py","cut",D); go("碰撞面","stage3/scripts/split_col.py",D); go("车流贴地","stage3/scripts/drape_moves.py",D); go("停车点","stage3/scripts/make_spots.py","write",D); check(D,str(L))      # 护墙一动，车位可能放不下车，每次重找并复核
    if dry: say("只算不换入，结果在",X); return
    adopt(W,"update",any(sha(f)!=sha(R/"stage2/tex"/f.name) for f in (W/"stage2/tex").glob("T_mark*.png")))
def adopt(w,note,tex):
    """工作区 → 正式数据 + 基准 + 烘焙"""
    w=Path(w); publish(w/"SpeedAwakening/Content/Data"); [cp(f,R/"stage2/tex"/f.name) for f in(w/"stage2/tex").glob("T_mark*.png")]; baseline(w,note); bake(tex); say("完成")
def full(dry=False,new=False):
    """起点用基准里固定的小文件；new=True（改了道路走向时）改用当前正式数据里的路线作起点"""
    work(); (W/"in").mkdir(); X=W/"SpeedAwakening/Content/Data"; S=LIVE if new or not (BASE/"in").exists() else BASE/"in"; [(cp(S/f,W/"in"/f),cp(S/f,X/f)) for f in IN]
    if subprocess.run([str(PL/"full.sh"),str(W)]).returncode: die("全量重建失败")
    g=re.findall(r"^(\S+) 处 (\d+)",(W/"full.log").read_text(),re.M)
    if len(g)<7 or any(int(n) for _,n in g): die("全图还有缺口")
    if dry: say("只算不换入，结果在",W); return
    adopt(W,"full",True)
def status():
    m=meta(); print("基准",m["时间"],m["来源"]); d=[f for f,h in hashes(LIVE).items() if h!=m["成品"].get(f)]; print("正式数据与基准",("不同："+" ".join(d)) if d else "一致"); c=repair(); d=[k for k in c if c[k]!=m["修补脚本"].get(k)]; print("修补脚本",("改过："+" ".join(d)) if d else "没改过")
if __name__=="__main__":
    a=sys.argv[1:] or ["-h"]; c=a[0]; n="-n" in a
    if c in("update","full","adopt","rollback"):                          # 同一时间只许一个在跑：工作区与正式数据都只有一份
        import fcntl; Path("/tmp/sa").mkdir(exist_ok=True); LK=open("/tmp/sa/city.lock","w")
        try: fcntl.flock(LK,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: die("另一个 city.py 正在跑")
    if c=="update": update(n)
    elif c=="full": full(n,"-r" in a)
    elif c=="adopt": adopt(a[1],"全量重建",True)
    elif c=="rollback": [cp(PREV/f,LIVE/f) for f in CITY if (PREV/f).exists()]; say("已换回上一版"); bake()
    elif c=="status": status()
    else: print(__doc__)
