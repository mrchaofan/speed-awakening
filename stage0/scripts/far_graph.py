"""朝天门半岛路网图：OSM 共享节点保证连通，路面标高由低分位地表 + 坡度平滑统一求解。"""
import sys; sys.path.insert(0,"stage0/scripts")
from geo import *
import networkx as nx
from scipy.ndimage import percentile_filter
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import spsolve
CLA,CLO=29.5650,106.5830; CKX=111320*math.cos(math.radians(CLA))
with rasterio.open("stage0/data/cop30_ctm.tif") as s: _D=s.read(1).astype(float); _I=~s.transform
_G=percentile_filter(_D,20,size=3)-WATER     # 约 90m 窗口低分位：压掉楼顶，保留坡势
def ground(P):
    P=np.atleast_2d(P); c,r=_I*(CLO+P[:,0]/CKX,CLA+P[:,1]/KY); return map_coordinates(_G,[r-.5,c-.5],order=1,mode="nearest")
BOX=(-1330,-1150,260,480)
W={}
for e in json.load(open("stage0/data/osm_ctm.json"))["elements"]:
    t=e.get("tags",{}); h=t.get("highway","").replace("_link","")
    if e["type"]=="way" and h in R-{"service"}:
        W[e["id"]]=dict(t=t,n=e["nodes"],p=np.array([((q["lon"]-CLO)*CKX,(q["lat"]-CLA)*KY) for q in e["geometry"]]))
FLAT={i:23. for i in (804790948,1466747853,754858721,1466747852,1564776557,1562233442,804790944,176330516,831047009,831047010,672167670,672167671,672167672,831047039)}  # 滨江层：桥面/堤路，DSM 噪声大，按 L0 平台处理
FLAT.update({i:27. for i in (176330524,672167677,176330529,176330532)})  # 朝天门隧道两端引桥
CREST={59146722:87.}   # 沧白路：在千厮门隧道口上方，保持崖顶标高
def solve(pins={},lam=5000.,cap=.10,free=("bridge","tunnel")):
    pos={}; ed=[]; fr=set()
    for i,w in W.items():
        for a,p in zip(w["n"],w["p"]): pos[a]=p
        for a,b in zip(w["n"],w["n"][1:]): ed.append((a,b,i))
        if any(k in w["t"] for k in free): fr|=set(w["n"][1:-1])
    N=list(pos); ix={n:k for k,n in enumerate(N)}; P=np.array([pos[n] for n in N]); g=np.maximum(ground(P),20)
    a=np.array([ix[e[0]] for e in ed]); b=np.array([ix[e[1]] for e in ed]); L=np.maximum(np.hypot(*(P[a]-P[b]).T),.5)
    lw=np.zeros(len(N)); np.add.at(lw,a,L/2); np.add.at(lw,b,L/2)
    w=np.where([n in fr for n in N],1e-4,1.)*lw
    for tab in (FLAT,CREST):
        for i,h in tab.items():
            for n in (W[i]["n"] if i in W else []): w[ix[n]]=max(lw[ix[n]],1)*20; g[ix[n]]=h
    for n,h in pins.items(): w[ix[n]]=1e5; g[ix[n]]=h
    k=np.ones(len(ed))
    for _ in range(40):          # 超坡边逐步加劲
        c=lam*k/L; A=coo_matrix((np.r_[-c,-c],(np.r_[a,b],np.r_[b,a])),shape=(len(N),)*2).tocsr(); d=np.asarray(-A.sum(1)).ravel()
        H=spsolve((A+diags(d+w)).tocsc(),w*g); s=abs(H[a]-H[b])/L; k=np.where(s>cap,k*np.minimum(s/cap,2)**1.0,k)
    G=nx.Graph()
    for (p,q,i),l in zip(ed,L): G.add_edge(p,q,weight=float(l),way=i)
    return G,pos,{n:float(H[ix[n]]) for n in N},s.max()
if __name__=="__main__":
    G,pos,H,sm=solve(); print("节点",len(pos),"最大坡度 %.3f"%sm)
    inb=lambda p:BOX[0]<p[0]<BOX[2] and BOX[1]<p[1]<BOX[3]
    use={}
    for i,w in W.items():
        for n in set(w["n"]): use.setdefault(n,set()).add(i)
    J=[]
    for n,s in use.items():
        if G.degree(n)>=3 and inb(pos[n]): J.append(n)
    print("路口",len(J))
    nm=lambda i:(W[i]["t"].get("name") or W[i]["t"]["highway"])
    for n in sorted(J,key=lambda n:(round(pos[n][0]/100),pos[n][1])):
        big=[i for i in use[n] if W[i]["t"]["highway"].replace("_link","") in("primary","secondary","tertiary")]
        if len(big)>=2: print(n,pos[n].round().astype(int).tolist(),"h%.0f"%H[n],"g%.0f"%ground(pos[n])[0],sorted({nm(i) for i in use[n]}))
