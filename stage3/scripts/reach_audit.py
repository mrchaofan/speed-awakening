"""可达性审计：从五条路线出发按车宽、坡度、台阶洪泛，列出能开进建筑、站房、路基内部、轨道或开出地图边缘的缺口。
用法 reach_audit.py [数据目录] [-o 输出目录]。只读输入；缺口数不为 0 时退出码 1。
撞得断的护栏按“已经断掉”算；街具只有撞不动的才算墙。"""
import sys,os,struct,ctypes as ct,subprocess,hashlib,json,re,time
from pathlib import Path
import numpy as np
CS=.5; UP=.40                        # 栅格 0.5 m；每格最多上升 0.4 m（坡度 0.8）
FAR=40.                              # 只看离开硬路面 40 m 以内（更远由重置区兜底）
KIND=dict(terrain=0,road=1,side=2,wall=3,build=4,station=5,g2=6,g3=7,deck=8,prop=9,rail=10,close=11)
HARD=sum(1<<KIND[k] for k in("road","side"))
def lib():
    c=Path(__file__).with_suffix(".cpp"); f=Path("/tmp/sa_reach_%s.dylib"%hashlib.sha256(c.read_bytes()).hexdigest()[:12])
    if not f.exists(): t=str(f)+str(os.getpid()); subprocess.run(["clang++","-O3","-std=c++17","-shared","-fPIC",str(c),"-o",t],check=True); os.replace(t,f)
    L=ct.CDLL(str(f)); L.sa_build.restype=ct.c_void_p; L.sa_nf.restype=L.sa_flood.restype=ct.c_long; return L
P=lambda a:a.ctypes.data_as(ct.c_void_p)
def meshes(p):
    b=open(p,"rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; R=[]
    for _ in range(n):
        nm=b[o:o+48].split(b"\0")[0].decode(); c,na,ns=struct.unpack_from("<iii",b,o+48); o+=60; S={}
        for _ in range(ns):
            mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; g=lambda t,k,off:np.frombuffer(b,t,nv*k,o+off).reshape(-1,k)
            S[mt]=(g("<f4",3,0),g("<f4",3,12*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3)); o+=36*nv+12*nt
        R.append((nm,c,na,S))
    return R
def inst(p):
    b=open(p,"rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; I={}
    for _ in range(n): nm=b[o:o+48].split(b"\0")[0].decode(); k=struct.unpack_from("<i",b,o+48)[0]; o+=52; I[nm]=np.frombuffer(b,"<f4",k*11,o).reshape(-1,11); o+=44*k
    return I
def guards(p):
    """[(名, [段 Mx5 厘米])], 级别数组（0 可断 1 撞不动；旧文件没有就全 0）"""
    b=open(p,"rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; G=[]
    for _ in range(n):
        nm=b[o:o+32].split(b"\0")[0].decode(); m=struct.unpack_from("<i",b,o+32)[0]; o+=36; L=[]
        for _ in range(m): k=struct.unpack_from("<i",b,o)[0]; L.append(np.frombuffer(b,"<f4",k*5,o+4).reshape(-1,5)); o+=4+20*k
        G.append((nm,L))
    ns=sum(len(L) for _,L in G); C=np.frombuffer(b,"u1",ns,o+4) if b[o:o+4]==b"SAGC" else np.zeros(ns,"u1"); return G,C
def props(p):
    b=open(p,"rb").read(); n=struct.unpack_from("<i",b,4)[0]; o=8; R={}
    for _ in range(n):
        nm=b[o:o+32].split(b"\0")[0].decode(); k,E,m=struct.unpack_from("<ifi",b,o+32); o+=44; Q=[]
        for _ in range(m):
            q=b[o:o+32].split(b"\0")[0].decode(); ms,x,y,z,h=struct.unpack_from("<4fi",b,o+32); o+=52; H=[]
            for _ in range(h): v=struct.unpack_from("<i",b,o)[0]; H.append(np.frombuffer(b,"<f4",v*3,o+4).reshape(-1,3)+[x,y,z]); o+=4+12*v
            Q.append((q,ms,H))
        R[nm]=(k,E,Q)
    return R
def route(p): b=open(p,"rb").read(); return np.frombuffer(b,"<f4",struct.unpack_from("<i",b,4)[0]*5,8).reshape(-1,5)
def movers(p):
    b=open(p,"rb").read(); nl,nt=struct.unpack_from("<ii",b,4); o=12; L=[]
    for _ in range(nl): n=struct.unpack_from("<i",b,o)[0]; L.append(np.frombuffer(b,"<f4",n*3,o+4).reshape(-1,3)/100); o+=4+12*n
    use={}
    for _ in range(nt):
        nm=b[o:o+48].split(b"\0")[0].decode(); n=struct.unpack_from("<i",b,o+48)[0]; o+=52
        for i in range(n): use.setdefault(struct.unpack_from("<i",b,o+24*i)[0],set()).add(nm[:2])
        o+=24*n
    return L,use
def kind_of(nm):
    for k,v in (("W_terrain","terrain"),("W_road","road"),("W_junction","road"),("C_drive","road"),("C_face","build"),("W_side","side"),("W_plaza","side"),("C_deck","deck"),("L_station","station"),("C_station","station"),("L_beam","rail"),("L_","build"),("S_","build"),("X_","close"),("C_close","close")):
        if nm.startswith(k): return KIND[v]
    return KIND["wall"]
def tri_of(S,skip=()):
    T=[];N=[]
    for m,(V,Nn,F) in S.items():
        if m in skip or not len(F): continue
        T.append(V[F].reshape(-1,9)/100); N.append(Nn[F[:,0]])
    return (np.vstack(T),np.vstack(N)) if T else (np.zeros((0,9),"f4"),np.zeros((0,3),"f4"))
PRO=np.array([(0,-10),(0,50),(6,58),(29,58),(35,50),(35,-120)],float)
def guard_tris(G,C,broken=True):
    """护栏按级别生成碰撞面：可断的（broken）不生成"""
    T=[];N=[];K=[]; i=0
    for nm,L in G:
        for q in L:
            c=C[i]; i+=1
            if broken and not c: continue
            q=q[[0,-1]].astype(float)
            for x,s in((0,-1),(35,1)):
                a=np.c_[q[:,:2]+q[:,2:4]*x,q[:,4]-10]; b=a+[0,0,117]; T+=[np.r_[a[0],a[1],b[1]],np.r_[a[0],b[1],b[0]]]; n=np.r_[q[0,2:4]*s,0]; N+=[n,n]; K+=[KIND["g3" if c else "g2"]]*2
    return np.array(T).reshape(-1,9)/100,np.array(N).reshape(-1,3),np.array(K,"u1")
def hull_tris(Pr,I,only=None):
    from scipy.spatial import ConvexHull
    T=[];N=[]
    for nm,(k,E,Q) in Pr.items():
        if k!=2 or nm not in I or nm.startswith(("V_","T_")) or (only and not nm.startswith(only)): continue
        A=I[nm]; y=np.radians(A[:,3]); cy,sy=np.cos(y),np.sin(y)
        for q,ms,H in Q:
            for h in H:
                c=ConvexHull(h); F=h[c.simplices]; n0=c.equations[:,:3]
                X=F[None]*abs(A[:,None,None,5:8]); X=np.stack([X[...,0]*cy[:,None,None]-X[...,1]*sy[:,None,None],X[...,0]*sy[:,None,None]+X[...,1]*cy[:,None,None],X[...,2]],-1)+A[:,None,None,:3]; T.append(X.reshape(-1,9)/100)
                N.append(np.stack([n0[None,:,0]*cy[:,None]-n0[None,:,1]*sy[:,None],n0[None,:,0]*sy[:,None]+n0[None,:,1]*cy[:,None],np.broadcast_to(n0[None,:,2],(len(A),len(n0)))],-1).reshape(-1,3))
    return (np.vstack(T),np.vstack(N)) if T else (np.zeros((0,9)),np.zeros((0,3)))
class World:
    def __init__(s,D,R=None,I=None,G=None,Pr=None,broken=True,extra=()):
        s.L=lib(); s.R=R or meshes(D/"city_mesh.bin"); s.I=I or inst(D/"city_inst.bin"); g,c=G or guards(D/"guards.bin"); s.Pr=Pr or props(D/"props.bin"); T=[];N=[];K=[];SL=[]
        for nm,col,na,S in s.R:
            nm=nm[2:] if nm[:4] in("C_W_","C_S_","C_L_") else nm
            if col!=1 or nm[:2] not in("W_","C_","L_","S_","X_") or "guard" in nm: continue
            for sk,only,k in ((("Paver",),(),kind_of(nm)),((),("Paver",),KIND["side"])) if nm.startswith("S_") else (((),(),kind_of(nm)),):
                t,n=tri_of({m:x for m,x in S.items() if not only or m in only},sk); T.append(t);N.append(n);K.append(np.full(len(t),k,"u1")); SL.append(np.full(len(t),nm.startswith("W_seal")))
        for t,n,k in (guard_tris(g,c,broken),(*hull_tris(s.Pr,s.I),None),*extra): T.append(t);N.append(n);K.append(np.full(len(t),KIND["prop"],"u1") if k is None else k); SL.append(np.zeros(len(t),bool))
        T,N,K=np.vstack(T).astype("f4"),np.vstack(N).astype("f4"),np.concatenate(K); s.T,s.N,s.K=np.ascontiguousarray(T),np.ascontiguousarray(N),np.ascontiguousarray(K)
        if any(r[0].startswith("W_seal") for r in s.R):                      # seal_city.py 给薄面补了同位置的反向面：去掉，否则分不清壳体内外
            key=np.round(T.reshape(-1,3,3).mean(1)*50).astype("i8")@np.array([1,1<<21,1<<42]); seal=np.concatenate(SL); k=np.ones(len(key),bool); k[seal]=~np.isin(key[seal],key[~seal]); print("去掉重合反向面",int((~k).sum())); T,N,K=T[k],N[k],K[k]; s.T,s.N,s.K=[np.ascontiguousarray(x) for x in(T,N,K)]
        q=T.reshape(-1,3); s.ox,s.oy=np.floor(q[:,:2].min(0))-4; s.W,s.H=[int(x) for x in np.ceil((q[:,:2].max(0)+4-(s.ox,s.oy))/CS)]
        s.g=s.L.sa_build(len(T),P(s.T),P(s.N),P(s.K),ct.c_float(s.ox),ct.c_float(s.oy),ct.c_float(CS),s.W,s.H); s.g=ct.c_void_p(s.g)
    def flood(s,seeds,far=FAR):
        S=np.ascontiguousarray(seeds,"f4"); r=s.L.sa_flood(s.g,len(S),P(S),ct.c_float(UP),ct.c_uint32(HARD),int(far/CS)); n=s.L.sa_nf(s.g); s.c=np.empty(n,"i4");s.z=np.empty(n,"f4");s.k=np.empty(n,"u1");s.ok=np.empty(n,"u1");s.fw=np.empty(n,"u1");s.rv=np.empty(n,"u1");s.par=np.empty(n,"i4");s.ds=np.empty(n,"u1"); s.L.sa_get(s.g,P(s.c),P(s.z),P(s.k),P(s.ok),P(s.fw),P(s.rv),P(s.par),P(s.ds)); s.ux=s.k>127; s.k&=127; return r
    def xy(s,i): c=s.c[i]; return np.c_[s.ox+(c%s.W+.5)*CS,s.oy+(c//s.W+.5)*CS]
    def inside(s,p,rng=45.):
        p=np.ascontiguousarray(p,"f4"); o=np.empty((len(p),2),"i4"); s.L.sa_inside(s.g,len(p),P(p),ct.c_float(rng),P(o)); return o
def seeds(D):
    return np.vstack([route(D/f"route{r}.bin")[:,:3]/100 for r in(1,3,7,9,10)])
def cluster(p,r=6.):
    from scipy.spatial import cKDTree; from scipy.sparse.csgraph import connected_components
    if not len(p): return np.zeros(0,int)
    t=cKDTree(p); return connected_components(t.sparse_distance_matrix(t,r,output_type="coo_matrix"),directed=False)[1]
def findings(w,cap=1.8):
    """返回 [(类, 面下标数组)]。封闭壳体：头顶有面且 16 向多数看到墙的背面"""
    n=len(w.c); nx=np.r_[w.c[1:]==w.c[:-1],False]; up=np.full(n,np.inf); up[:-1]=np.where(nx[:-1],w.z[1:]-w.z[:-1],np.inf); f=np.flatnonzero(w.fw); o=[]
    q=f[(up[f]<400)]; xy=w.xy(q); v=w.inside(np.c_[xy,w.z[q]+.9]); ins=q[(v[:,1]>=8)&(v[:,0]>=v[:,1]*.6)]
    top=np.array([w.k[np.searchsorted(w.c,c,"right")-1] for c in w.c[ins]]) if len(ins) else np.zeros(0)
    o.append(("站房内部",ins[top==KIND["station"]])); o.append(("建筑内部",ins[top==KIND["build"]])); o.append(("路基/桥底封闭空间",ins[(top!=KIND["station"])&(top!=KIND["build"])&(w.k[ins]!=KIND["road"])]))
    T=np.zeros(w.W*w.H,"f4")-99; t=w.k==0; T[w.c[t]]=w.z[t]; o.append(("地形以下",f[(T[w.c[f]]>w.z[f]+1.5)&(w.k[f]!=1)]))
    xy=w.xy(f); tb=w.T[w.K==0].reshape(-1,3)[:,:2]; a,b=tb.min(0),tb.max(0); o.append(("地图边缘",f[(w.k[f]==0)&((xy[:,0]<a[0]+3)|(xy[:,1]<a[1]+3)|(xy[:,0]>b[0]-3)|(xy[:,1]>b[1]-3))&(w.z[f]>-.3)]))
    o.append(("轨道梁上",f[w.k[f]==KIND["rail"]])); o.append(("屋顶",f[(w.k[f]==KIND["build"])&(~w.ux[f])&(T[w.c[f]]<w.z[f]-2.5)])); return o
def main():
    a=[x for x,q in zip(sys.argv[1:],sys.argv) if not x.startswith("-") and q!="-o"]; D=Path(a[0] if a else "SpeedAwakening/Content/Data"); O=Path(sys.argv[sys.argv.index("-o")+1]) if "-o" in sys.argv else Path("out"); t0=time.time(); w=World(D); r=w.flood(seeds(D)); print("面 %d 可达 %d（%.2f km²）能开回 %d 用时 %.0fs"%(len(w.c),r,r*CS*CS/1e6,w.rv.sum(),time.time()-t0)); J=[]
    for nm,ix in findings(w):
        l=cluster(np.c_[w.xy(ix),w.z[ix]]) if len(ix) and len(ix)<4e5 else np.zeros(len(ix),int); m=[ix[l==i] for i in range(l.max()+1)] if len(ix) else []; m=[x for x in m if len(x)>=12]; print("%s 处 %d 面积 %.0f m²"%(nm,len(m),sum(map(len,m))*CS*CS))
        for x in sorted(m,key=len,reverse=True): J.append(dict(cls=nm,area=round(len(x)*CS*CS,1),at=[round(float(v),1) for v in np.r_[np.median(w.xy(x),axis=0),np.median(w.z[x])]],lo=[round(float(v),1) for v in np.r_[w.xy(x).min(0),w.z[x].min()]],hi=[round(float(v),1) for v in np.r_[w.xy(x).max(0),w.z[x].max()]]))
        for j in [j for j in J if j["cls"]==nm][:14]: print("   ",j["area"],"m²",j["at"],j["lo"],j["hi"])
    json.dump(J,open(O/"缺口清单.json","w"),ensure_ascii=False,indent=0); return w,J
if __name__=="__main__": w,J=main(); sys.exit(bool(J))
