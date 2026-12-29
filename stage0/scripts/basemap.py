import sys; sys.path.insert(0,"stage0/scripts")
from geo import *
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"]=["Hiragino Sans GB","Arial Unicode MS"]; plt.rcParams["axes.unicode_minus"]=False
f,a=plt.subplots(figsize=(18,13)); X,Y=np.meshgrid(np.arange(-1700,1101,20),np.arange(-1000,1001,20)); Z=z(X.ravel(),Y.ravel()).reshape(X.shape)-WATER
a.contourf(X,Y,Z,levels=range(0,220,10),cmap="Greys",alpha=.55); 
C={"primary":"#d33","secondary":"#e80","tertiary":"#080","residential":"#06c","unclassified":"#808","service":"#999"}; seen=set()
for i,w in ways.items():
    h=w["t"].get("highway","rail").replace("_link",""); a.plot(*w["p"].T,color=C.get(h,"#0cc"),lw=1 if h=="service" else 2,ls="--" if "tunnel" in w["t"] else "-")
    m=w["p"][len(w["p"])//2]
    if -1700<m[0]<1100 and -1000<m[1]<1000 and h!="service": a.text(*m,(w["t"].get("name") or str(i)),fontsize=7)
a.set(xlim=(-1700,1100),ylim=(-1000,1000),aspect="equal",xticks=range(-1700,1101,200),yticks=range(-1000,1001,200)); a.grid(alpha=.3); f.savefig("stage0/data/basemap.png",dpi=90,bbox_inches="tight")
