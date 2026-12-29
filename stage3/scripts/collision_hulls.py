"""逐零件凸包：由 Models/Cars/{车}/ 的零件网格计算，写 Content/Data/hulls.bin 与 stage3/export/hulls_report.json。
格式 SAH1, 车数; 每车 id[16], 凸包数; 每凸包 零件名[32], 顶点数, 顶点 float3（厘米，UE 车坐标：两轴中点落地为原点）。
左右包裹或前后跨度大的零件先切段，避免一个凸包把凹处填成空气。"""
import sys,os,json,struct; sys.path[:0]=["stage3/scripts","stage2/scripts"]
import numpy as np
from scipy.spatial import ConvexHull,cKDTree
SKIP=("Interior","Engine","Intake","Duct","Exhaust","Wiper","Grille","Plate","FuelDoor","Diffuser","Window","Quarter","Glass","Backglass","TailgateLamp","Diff_cf","Skirt_cf")
FLOOR=.12          # 底部离地余量，米：路面支撑只来自悬挂
g=(1+5**.5)/2; i=np.arange(160)+.5; ph=np.arccos(1-2*i/160); th=np.pi*(1+5**.5)*i; DIR=np.c_[np.cos(th)*np.sin(ph),np.sin(th)*np.sin(ph),np.cos(ph)]
AXES=np.vstack([np.eye(3),-np.eye(3),[[x,y,z] for x in(-1,1) for y in(-1,1) for z in(-1,1)],[[x,y,0] for x in(-1,1) for y in(-1,1)],[[x,0,z] for x in(-1,1) for z in(-1,1)],[[0,y,z] for y in(-1,1) for z in(-1,1)]]).astype(float); AXES/=np.linalg.norm(AXES,axis=1)[:,None]
def simple(P,n=28):
    """保留支撑点，先取坐标轴与对角方向，再按误差补点"""
    ix=list(dict.fromkeys((P@AXES.T).argmax(0)))
    while len(ix)<n:
        gap=(P@DIR.T).max(0)-(P[ix]@DIR.T).max(0); j=gap.argmax()
        if gap[j]<.004: break
        k=int((P@DIR[j]).argmax())
        if k in ix: break
        ix.append(k)
    return P[ix]
def clip(T,ax,a,b):
    """三角形按平面裁到 [a,b] 段，返回顶点"""
    out=[T[(T[:,:,ax]>=a).all(1)&(T[:,:,ax]<=b).all(1)].reshape(-1,3)]
    for e in((0,1),(1,2),(2,0)):
        p,q=T[:,e[0]],T[:,e[1]]
        out.append(p[(p[:,ax]>=a)&(p[:,ax]<=b)])
        for c in(a,b):
            m=(p[:,ax]-c)*(q[:,ax]-c)<0; t=((c-p[m,ax])/(q[m,ax]-p[m,ax]))[:,None]; out.append(p[m]+t*(q[m]-p[m]))
    return np.vstack(out)
def car(k):
    import modelize; JM,parts,WS=modelize.load(k); xo=float(sum(JM["info"]["wx"])/2); H=[]; tri={}
    for n,L in parts.items():
        if n.startswith(SKIP): continue
        T=np.vstack([np.asarray(V,float)[F] for m,V,N,U,F,c in L])-[xo,0,0]; tri[n]=T
        def add(P):
            P=P[np.isfinite(P).all(1)]; P=P.copy(); P[:,2]=np.maximum(P[:,2],FLOOR)
            if len(P)<8 or (np.ptp(P,axis=0)<.008).sum()>1: return
            S=simple(P); 
            if (np.ptp(S,axis=0)<.02).any(): S=np.vstack([S,S+np.eye(3)[np.ptp(S,axis=0).argmin()]*.02])
            try: h=ConvexHull(S)
            except Exception: return
            H.append((n,S[h.vertices],h.volume))
        lo,hi=T.reshape(-1,3).min(0),T.reshape(-1,3).max(0)
        if n=="Body": 
            e_=np.linspace(lo[0],hi[0],14)
            for a,b in zip(e_[:-1],e_[1:]):
                P=clip(T,0,a,b)
                if len(P)<8: continue
                z=np.percentile(P[:,2],99.5); belt=JM["info"]["H"]*.62
                if z>belt+.10: up=P[P[:,2]>belt-.05]; dn=P[P[:,2]<=belt+.02]; add(up); add(dn)   # 车顶与车身分开，车窗上方收窄处不被填满
                else: add(P)
        elif n=="Floor":
            for a,b in zip(np.linspace(lo[0],hi[0],4)[:-1],np.linspace(lo[0],hi[0],4)[1:]): add(clip(T,0,a,b))
        elif n in("BumperF","BumperR","Lip_cf","LampF","LampR","Hood","Trunk") or n.startswith("Spoiler") or hi[1]-lo[1]>1.0:
            e=np.array([-1,-.72,-.34,.34,.72,1])*max(-lo[1],hi[1])*1.001
            for a,b in zip(e[:-1],e[1:]):
                P=clip(T,1,a,b)
                if n=="Hood" and np.ptp(P[:,0])>.5 and len(P)>8:
                    m=np.median([P[:,0].min(),P[:,0].max()]); t=clip(T,1,a,b); add(t[t[:,0]>=m-.02]); add(t[t[:,0]<=m+.02])
                else: add(P)
        elif n.startswith(("Fender","Door","Skirt")) :
            z=np.linspace(max(lo[2],FLOOR),hi[2],3) if not n.startswith("Skirt") else [lo[2],hi[2]]; x=np.linspace(lo[0],hi[0],4 if n.startswith('Fender') else 3)
            for a,b in zip(x[:-1],x[1:]):
                P=clip(T,0,a,b)
                for c,d in zip(z[:-1],z[1:]): add(P[(P[:,2]>=c-.03)&(P[:,2]<=d+.03)])
        else: add(T.reshape(-1,3))
    for a,(R,w,y,W,D,C) in zip((1,0),WS):          # 车轮：比轮胎略小的圆柱，抬离地面
        for s in(1,-1):
            t=np.linspace(0,2*np.pi,13)[:-1]; r=R*.92; x=float(JM["info"]["wx"][a])-xo; P=np.vstack([np.c_[x+r*np.cos(t),np.full(12,s*(y+o*w*.48)),np.maximum(R+r*np.sin(t),FLOOR)] for o in(-1,1)]); h=ConvexHull(P); H.append((("WheelF" if a else "WheelR")+("L" if s>0 else "R"),P[h.vertices],h.volume))
    return k,[(n,p) for n,p,v in H],check(H,parts,WS,JM,xo)
def seen(V,cell=.025,tol=.012):
    """从前后左右上五个方向看得见的点"""
    vis=np.zeros(len(V),bool)
    for ax,sg in((0,1),(0,-1),(1,1),(1,-1),(2,1)):
        o=[i for i in range(3) if i!=ax]; key=np.floor(V[:,o]/cell).astype(int); kk=(key[:,0]+5000)*100000+key[:,1]+5000; d=V[:,ax]*sg; od=np.lexsort((-d,kk)); f=np.r_[True,kk[od][1:]!=kk[od][:-1]]; r=np.zeros(len(V)); r[od]=d[od][np.maximum.accumulate(np.where(f,np.arange(len(V)),0))]; vis|=d>r-tol
    return vis
def check(H,parts,WS,JM,xo):
    """外板 → 凸包表面的距离；看得见的凸包表面 → 最近外板的距离（“空气”）；体积与整车包围盒之比"""
    rng=np.random.default_rng(3); opt=("Spoiler_","Lip_cf","Skirt_cf","Diff_cf"); hs=[h for h in H if not h[0].startswith(opt)]
    def samp(T,m):
        ar=np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1); q=T[rng.choice(len(T),m,p=ar/ar.sum())]; u=np.sort(rng.random((m,2)),1); return q[:,0]*u[:,:1]+q[:,1]*(u[:,1:]-u[:,:1])+q[:,2]*(1-u[:,1:])
    E=[ConvexHull(P).equations for n,P,v in hs]; ins=lambda q:np.max([(-(q@e[:,:3].T+e[:,3])).min(1) for e in E],axis=0)
    tri=[np.asarray(V,float)[F]-[xo,0,0] for n,L in parts.items() if not n.startswith(opt) for m,V,N,U,F,c in L]
    for a,(R,w,y,W,D,C) in zip((1,0),WS):
        for m,V,N,U,F,c in W:
            for sd in(1,-1): tri.append((np.asarray(V,float)*[1,sd,1]+[float(JM["info"]["wx"][a])-xo,sd*y,R])[F])
    M=np.vstack(tri); V=samp(M,160000); well=lambda q:np.min([np.hypot(q[:,0]-(float(JM['info']['wx'][a])-xo),q[:,2]-R)-(R+.09)+np.where(np.abs(q[:,1])>y+w*.5+.03,9,0) for a,(R,w,y,*_) in zip((1,0),WS)],axis=0)>0   # 轮拱内侧有车轮占着
    O=V[seen(V)]; O=O[(O[:,2]>FLOOR+.02)&well(O)]; dO=np.abs(ins(O))
    S=np.vstack([samp(P[ConvexHull(P).simplices],1500) for n,P,v in hs]); S=S[seen(S)&(S[:,2]>FLOOR+.02)&well(S)]; dS=cKDTree(V).query(S)[0]
    B=M.reshape(-1,3); box=np.prod(np.ptp(B,axis=0)); vox=np.stack(np.meshgrid(*[np.arange(a,b,.04) for a,b in zip(B.min(0),B.max(0))],indexing='ij'),-1).reshape(-1,3); r1=lambda x:round(float(x)*1e3,1)
    if os.environ.get("SA_WORST"):
        for q,d in((O,dO),(S,dS)): j=np.argsort(-d)[:len(d)//20]; print(np.unique(np.round(q[j]/.25).astype(int)*.25,axis=0,return_counts=True)[0][:0],"最差区",[(tuple(c),int(m)) for c,m in sorted(zip(*np.unique(np.round(np.abs(q[j])*[1,1,1]/.3).astype(int)*.3,axis=0,return_counts=True)),key=lambda t:-t[1])[:8]])
    return dict(hulls=len(H),verts=int(sum(len(p) for n,p,v in H)),panel_p50_mm=r1(np.percentile(dO,50)),panel_p95_mm=r1(np.percentile(dO,95)),air_p50_mm=r1(np.percentile(dS,50)),air_p95_mm=r1(np.percentile(dS,95)),fill_vs_box=round(float((ins(vox)>0).mean()),3))
if __name__=="__main__":
    from multiprocessing import Pool; C=json.load(open("SpeedAwakening/Content/Data/cars.json")); ids=sys.argv[1:] or [c["id"] for c in C]
    with Pool(4) as p: R=p.map(car,ids,chunksize=1)
    for k,H,r in R: print(k,r)
    if not sys.argv[1:]:
        with open("SpeedAwakening/Content/Data/hulls.bin","wb") as f:
            f.write(struct.pack("<4si",b"SAH1",len(R)))
            for k,H,r in R:
                f.write(struct.pack("<16si",k.encode(),len(H)))
                for n,P in H: f.write(struct.pack("<32si",n.encode(),len(P))); f.write((P*[100,-100,100]).astype("<f4").tobytes())
        json.dump({k:r for k,H,r in R},open("stage3/export/hulls_report.json","w"),indent=1)
