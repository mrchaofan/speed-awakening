import json, math
E=json.load(open("stage0/data/osm_raw.json"))["elements"]
la0,lo0=29.5556616,106.5339223
R={"motorway","trunk","primary","secondary","tertiary","residential","unclassified","service"}
print("以李子坝站为原点；x 向东、y 向北，单位米；半径 900 米内、长度 >=60 米的车行路")
for e in E:
    t=e.get("tags",{})
    if e["type"]!="way": continue
    h=t.get("highway",""); rail=t.get("railway") in ("monorail","subway")
    if h.replace("_link","") not in R and not rail: continue
    P=[((p["lon"]-lo0)*111320*math.cos(math.radians(la0)),(p["lat"]-la0)*110950) for p in e["geometry"]]
    if min(math.hypot(*p) for p in P)>900: continue
    L=sum(math.dist(a,b) for a,b in zip(P,P[1:]))
    if L<60: continue
    k=("RAIL:"+t["railway"]) if rail else h
    print(e["id"],k,t.get("name",""),"%dm"%L,"(%d,%d)->(%d,%d)"%(*P[0],*P[-1]),*(f"{q}={t[q]}" for q in("layer","bridge","tunnel","oneway","lanes","width","ele") if q in t))
