import sys; sys.path.insert(0,"stage0/scripts")
from network import *
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"]=["Hiragino Sans GB"]; plt.rcParams["axes.unicode_minus"]=False
f,a=plt.subplots(figsize=(20,20)); gx,gy=np.arange(-1700,901,20),np.arange(-800,1701,20); X,Y=np.meshgrid(gx,gy); Q=np.c_[X.ravel(),Y.ravel()]
H=terrain(Q).reshape(X.shape)
a.contourf(X,Y,H,levels=[-30,4],colors=["#cfe3f2"]); a.contourf(X,Y,H,levels=[4,20,40,60,80,100,120,140,160,180,260],cmap="Greys",alpha=.55)
from shapely import distance, points
for w in cw.values():
    q=ctm2l(w["p"]); k=is_north(q)&(distance(points(q),SHORE)>CHANNEL+30); q=np.where(k[:,None],q,np.nan); a.plot(*q.T,color="#999",lw=.6)
for w in ways.values():
    if w["t"].get("railway"): q=w["p"]; k=~is_north(q); a.plot(*np.where(k[:,None],q,np.nan).T,color="#00a5b5",lw=1.5,ls=":")
C={"L0":"#0a84d6","L1":"#e88a00","L2":"#1a9850","L3":"#c51b7d"}
def lay(h): return "L0" if h<35 else "L1" if h<65 else "L2" if h<100 else "L3"
for n,d in S.items():
    P,h=d["xy"],d["z"]
    for i in range(0,len(P)-1,2): a.plot(*P[i:i+3].T,color=C[lay(h[i])],lw=4.5 if d["real"] else 3,ls="-" if d["real"] else (0,(2,.6)))
    m=P[len(P)//2]; a.annotate(n.replace("对岸·","").replace("(虚构)","*").replace("(移植)","*"),m,fontsize=9,xytext=(5,5),textcoords="offset points",bbox=dict(fc="w",ec="none",alpha=.7,pad=1))
for k,c in C.items(): a.plot([],[],color=c,lw=5,label={"L0":"L0 滨江 <35m","L1":"L1 正街/轻轨 35~65m","L2":"L2 山腰 65~100m","L3":"L3 高架/山顶 ≥100m"}[k])
a.plot(0,0,"k*",ms=16); a.text(12,-28,"李子坝站",fontsize=11); a.legend(fontsize=12,loc="lower right",title="高度相对江面 168.0m；带 * = 虚构/移植连接")
a.set(xlim=(-1700,900),ylim=(-800,1700),aspect="equal",xlabel="东 (m)",ylabel="北 (m)"); a.set_title("分层路网拓扑草图（李子坝 + 移植朝天门，v2）",fontsize=16); a.grid(alpha=.25)
f.savefig("stage0/路网拓扑草图.png",dpi=80,bbox_inches="tight")
