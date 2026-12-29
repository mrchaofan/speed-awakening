import json, math, numpy as np, rasterio
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"]=["Hiragino Sans GB"]; plt.rcParams["axes.unicode_minus"]=False
la0,lo0=29.5650,106.5830; kx=111320*math.cos(math.radians(la0)); ky=110950
with rasterio.open("stage0/data/cop30_ctm.tif") as s: D=s.read(1).astype(float)-168; b=s.bounds; inv=~s.transform
ext=[(b.left-lo0)*kx,(b.right-lo0)*kx,(b.bottom-la0)*ky,(b.top-la0)*ky]
f,a=plt.subplots(figsize=(18,15)); a.contourf(D[::-1],levels=[-20,2,10,20,30,40,50,60,70,80,100,150,250],extent=ext,cmap="terrain",alpha=.45)
C={"trunk":"#a0f","primary":"#d33","secondary":"#e80","tertiary":"#080","residential":"#06c","unclassified":"#808","service":"#999"}; seen={}
for e in json.load(open("stage0/data/osm_ctm.json"))["elements"]:
    t=e.get("tags",{}); h=t.get("highway","").replace("_link","")
    if e["type"]!="way" or (h not in C and t.get("railway") not in("monorail","subway")): continue
    P=np.array([((q["lon"]-lo0)*kx,(q["lat"]-la0)*ky) for q in e["geometry"]]); L=np.hypot(*np.diff(P,axis=0).T).sum()
    a.plot(*P.T,color=C.get(h,"#0cc"),lw=.8 if h=="service" else 2,ls="--" if "tunnel" in t else "-")
    if h in C and h!="service" and t.get("name") and L>120:
        m=P[len(P)//2]; a.text(*m,t["name"],fontsize=8)
        z=[int(D[min(max(int(r),0),D.shape[0]-1),min(max(int(c),0),D.shape[1]-1)]) for c,r in (inv*(lo0+x/kx,la0+y/ky) for x,y in P[np.linspace(0,len(P)-1,5).astype(int)])]
        if np.hypot(*P.T).min()<900: print(e["id"],t["name"],h,"%dm"%L,P[0].astype(int).tolist(),"->",P[-1].astype(int).tolist(),"高",z,*(f"{k}={t[k]}" for k in("layer","bridge","tunnel","oneway") if k in t))
a.set(xlim=(-1600,1000),ylim=(-1200,900),aspect="equal",xticks=range(-1600,1001,200),yticks=range(-1200,901,200)); a.grid(alpha=.3); f.savefig("stage0/data/ctm_map.png",dpi=75,bbox_inches="tight")
