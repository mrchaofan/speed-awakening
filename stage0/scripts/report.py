import sys,csv,json,urllib.request; sys.path.insert(0,"stage0/scripts")
from network import *; from check import *
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"]=["Hiragino Sans GB"]; plt.rcParams["axes.unicode_minus"]=False
C={"L0":"#0a84d6","L1":"#e88a00","L2":"#1a9850","L3":"#c51b7d"}; lay=lambda h:"L0" if h<35 else "L1" if h<65 else "L2" if h<100 else "L3"
# 剖面
f,ax=plt.subplots(5,2,figsize=(18,21)); out={}; rows=[]
rail=[w["p"] for w in ways.values() if w["t"].get("railway")=="monorail"]
for a,(n,r) in zip(ax.ravel(),ROUTES.items()):
    v,t=sim(r); B=braking(r,v); L=[lay(h) for h in r["z"]]; k=0
    for i in range(1,len(L)+1):
        if i==len(L) or L[i]!=L[k]: a.fill_between(r["s"][k:i+1],0,r["z"][k:i+1],color=C[L[k]],alpha=.35,lw=0); a.plot(r["s"][k:i+1],r["z"][k:i+1],color=C[L[k]],lw=2.5); k=i
    for q,(s,v0,v1,m) in enumerate(B[:2]): h=np.interp(s,r["s"],r["z"]); a.plot(s,h,"kv",ms=8); a.annotate(f"超车{q+1}: {v0:.0f}→{v1:.0f}",(s,h),xytext=(0,9),textcoords="offset points",ha="center",fontsize=9)
    a.set(title=f"{n}  {r['L']/1000:.2f} km",ylim=(0,195),xlim=(0,r["L"]),xlabel="距离 (m)",ylabel="相对江面 (m)"); a.grid(alpha=.25)
    dz=np.diff(np.r_[r["z"],r["z"][0]] if r["loop"] else r["z"]); g=dz/(r["L"]/len(r["z"]))*100
    order=[]; [order.append(q) for q in L if not order or order[-1]!=q]
    rl=sorted({(int(p[0]),int(p[1]),int(h)) for P in rail for p,h,_ in crossings(r["xy"],r["z"],P,np.zeros(len(P)))})
    rows.append((n,"环道" if r["loop"] else "A→B",f"{r['L']/1000:.2f}"," → ".join(order),f"{dz[dz>0].sum():.0f}/{-dz[dz<0].sum():.0f}",f"{g.min():.1f}~{g.max():.1f}",f"{r['w'].min():.0f}~{r['w'].max():.0f}",f"{t:.0f}","；".join(f"{s:.0f} m（{q}，{a_:.0f}→{b_:.0f} km/h）" for s,a_,b_,q in B[:2])))
    print(n,order,"宽",r["w"].min(),r["w"].max(),"轨道交叉(x,y,路高)",rl); out[n]=dict(loop=r["loop"],length=round(r["L"],1),xyz=np.c_[r["xy"],r["z"]].round(2).tolist(),width=r["w"].round(1).tolist())
f.tight_layout(); f.savefig("stage0/赛事路线标高剖面.png",dpi=75); json.dump(out,open("stage0/data/routes.json","w"),ensure_ascii=False)
json.dump({n:dict(xyz=np.c_[d["xy"],d["z"]].round(2).tolist(),real=d["real"],layer=d["layer"],width=d["width"]) for n,d in S.items()},open("stage0/data/network.json","w"),ensure_ascii=False)
# 标高表
def at(n,q): d=S[n]; i=int(q*(len(d["s"])-1)); return d["xy"][i],d["z"][i]
K=[("滨江路 东段",*at("滨江路·东段",.4)),("滨江路 站前",*at("滨江路·东行",.7)),("滨江路 西段",*at("滨江路·中段",.8)),("李子坝正街 站前",*at("正街·站前段",.5)),("李子坝正街 西段",*at("正街·远西段",.5)),("李子坝正街 东端",*at("正街·东上行",1)),("嘉陵新路 与桂花园路口",JJ,52),("嘉陵新路 西回头弯",*at("嘉陵新路",.36)),("嘉陵新路 中段",*at("嘉陵新路",.65)),("嘉陵新路/鹅岭正街口",*at("嘉陵新路",1)),("桂花园路 中段",*at("桂花园路",.5)),("桂花园路/体育路口",*at("桂花园路",1)),("健康路 中段",*at("健康路",.5)),("鹅岭正街 最高段",*at("鹅岭正街",.83)),("长江一路 西端",*at("长江一路",1)),("对岸 千厮门桥头",*at("对岸·千厮门隧道",0)),("对岸 陕西路",*at("对岸·陕西路",.3)),("对岸 朝天门码头",*at("对岸·朝天门码头",.5)),("对岸 江尖环路",*at("对岸·江尖环路",.5)),("对岸 朝天门隧道最高点",*at("对岸·朝天门隧道",.5)),("对岸 新华路 北段",*at("对岸·新华路",.3)),("对岸 沧白路",*at("对岸·沧白路",.5)),("对岸 临江路",*at("对岸·临江路",.5)),("对岸 五一路",*at("对岸·五一路",.5)),("对岸 解放东路",*at("对岸·解放东路",.5))]
nn=[k[0].startswith("对岸") for k in K]; P=np.array([k[1] for k in K]); q=l2ctm(P)
loc=[(CLA+b[1]/KY,CLO+b[0]/CKX) if o else ll(*p) for o,p,b in zip(nn,P,q)]
S3=[r["elevation"] for r in json.load(urllib.request.urlopen("https://api.opentopodata.org/v1/srtm30m?locations="+"|".join("%.6f,%.6f"%p for p in loc),timeout=30))["results"]]
tab=[("嘉陵江江面",29.5597,106.5339,168.0,0,168.0,158,"±2","Copernicus 水面值；随三峡蓄水水位变化")]
for (n,p,h),(la,lo),o,s in zip(K,loc,nn,S3):
    c=(zctm(p[None]) if o else z(*p)-WATER)[0]+WATER; tab.append((n,round(la,5),round(lo,5),round(h+WATER,1),round(float(h)),round(float(c),1),s,("±15" if h>60 else "±10") if o else "±10" if abs(c-WATER-h)>10 else "±6","全网标高平差推定，DSM 含楼顶，崖顶可能偏高" if o else "采用值由沿路 DSM 剖面平滑推定"))
tab.insert(8,("轻轨 2 号线轨面（李子坝站）",29.55566,106.53392,230.0,62,round(float(z(0,0)[0]),1),218,"±8","无直接轨面数据，按站房两端 DSM 60~65m 推定，须实测"))
hd=["位置","纬度","经度","采用海拔 m","相对江面 m","Copernicus DSM m","SRTM m","估计误差 m","说明"]
with open("stage0/标高对照表.csv","w",newline="",encoding="utf-8-sig") as o: w=csv.writer(o); w.writerow(hd); w.writerows(tab)
md=lambda h,R:"| "+" | ".join(h)+" |\n|"+"---|"*len(h)+"\n"+"\n".join("| "+" | ".join(map(str,x))+" |" for x in R)
open("stage0/data/table_elev.md","w").write(md(hd,tab)); open("stage0/data/table_routes.md","w").write(md(["路线","类型","长度 km","经过标高层","爬升/下降 m","坡度 %","路宽 m","理想估时 s","超车点（起刹位置）"],rows))
X=[]
for (a,x),(b,y) in combinations(S.items(),2):
    for p,za,zb in crossings(x["xy"],x["z"],y["xy"],y["z"]):
        if abs(za-zb)>=5 and not any(q[-1]==(a,b) and np.hypot(*(p-q[-2]))<40 for q in X): X.append((f"({p[0]:.0f}, {p[1]:.0f})",a if za>zb else b,round(max(za,zb)),b if za>zb else a,round(min(za,zb)),round(abs(za-zb),1),p,(a,b)))
open("stage0/data/table_cross.md","w").write(md(["位置 (x, y)","上层","高度","下层","高度","高差 m"],[q[:6] for q in X]))
print("立体交叉",len(X),"最小高差",min(x[5] for x in X)); print("互通连接",LINKWAYS,round(S["上清寺—体育路连接"]["s"][-1]),"m")
yy=np.array([p for n in S if n.startswith("对岸") for p in S[n]["xy"]]); from shapely import distance,points; print("对岸赛道距李子坝岸线最近",round(float(distance(points(yy),SHORE).min())),"m（水面保留",CHANNEL,"m）")
