import sys; sys.path.insert(0,"stage0/scripts")
from geo import *
from shapely.geometry import LineString
from itertools import combinations
W=[(i,w,LineString(w["p"])) for i,w in ways.items() if np.hypot(*w["p"].T).min()<1000 and w["t"].get("highway")!="service"]
def nm(i,w): return (w["t"].get("name") or w["t"].get("highway","rail"))+f"#{i}"
for (i,a,A),(j,b,B) in combinations(W,2):
    la,lb=a["t"].get("layer","0"),b["t"].get("layer","0")
    if la==lb or set(a["n"])&set(b["n"]): continue
    g=A.intersection(B)
    for p in getattr(g,"geoms",[g]):
        if p.geom_type=="Point" and np.hypot(p.x,p.y)<1100: print("(%d,%d)"%(p.x,p.y),nm(i,a),"L"+la,"×",nm(j,b),"L"+lb)
print("\n嘉陵新路几何(x,y,相对江面):")
for i in (831047033,60104526):
    P,q=resample(ways[i]["p"],40); print(i,[(int(x),int(y),int(h)) for (x,y),h in zip(P,z(*P.T)-WATER)])
for i in (482912399,832123490,482912402,482912569):
    P,q=resample(ways[i]["p"],30); print(i,ways[i]["t"].get("oneway"),"%dm"%q[-1],P.round().astype(int).tolist())
