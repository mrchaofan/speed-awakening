import sys; sys.path.insert(0,"stage0/scripts")
from geo import *
print("相对江面(168m)高度；沿路每10m采样，中心线±25m内取最低值作为路面估计下界")
for n in ["嘉陵江滨江路","李子坝正街","嘉陵新路","桂花园路","健康路","鹅岭正街","长江一路","上清寺路","体育路","渝澳大桥","2号线","四新路","培唐路","北滨一路"]:
    for i,w in ways.items():
        if w["t"].get("name")!=n or np.hypot(*w["p"].T).min()>1000: continue
        P,q=resample(w["p"]); c=z(*P.T)-WATER
        lo=np.min([z(P[:,0]+dx,P[:,1]+dy)-WATER for dx in(-25,0,25) for dy in(-25,0,25)],axis=0)
        k=np.linspace(0,len(P)-1,7).astype(int)
        print(n,i,"%dm"%q[-1],"桥" if "bridge" in w["t"] else "隧" if "tunnel" in w["t"] else "地面","中心线",c[k].round().astype(int).tolist(),"下界",lo[k].round().astype(int).tolist())
print("\n核心区路网节点连接（李子坝正街/嘉陵新路/滨江路 与其他路的共享节点）")
import collections
use=collections.defaultdict(set); pos={}
for i,w in ways.items():
    if "highway" in w["t"]:
        for m,p in zip(w["n"],w["p"]): use[m].add(i); pos[m]=p
for m,s in use.items():
    if np.hypot(*pos[m])<1100 and len(s)>1:
        N={ways[i]["t"].get("name") or ways[i]["t"]["highway"]+str(i) for i in s}
        if len(N)>1 and N&{"李子坝正街","嘉陵新路","嘉陵江滨江路","桂花园路","鹅岭正街","健康路"}: print(tuple(pos[m].round().astype(int)),sorted(N))
