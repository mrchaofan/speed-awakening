"""场景封闭审计：在可驾驶面上取视点，向四周投射射线。最先碰到的是看不见的背面（引擎剔除，会看穿），或地平线以下什么都碰不到，记为漏点。
用法 seal_audit.py [Data目录] [-o 输出.json] [-n 每视点射线数] [-s 随机种子]   （约半分钟；同一目录结果可重复）
材质口径：双面/镂空材质（Leaf1 Leaf2 StationSign）不挡射线、不算漏；C_rail 是隐藏网格，不参与；行人与车辆不参与。"""
import sys,os,json,subprocess,tempfile,time; sys.path.insert(0,os.path.dirname(__file__))
import numpy as np, citybin as cb
from collections import defaultdict
HERE=os.path.dirname(os.path.abspath(__file__)); TWO=("Leaf1","Leaf2","StationSign"); DRIVE=("W_road","W_junction","W_side","W_plaza"); SKIP=("H_","T_car","T_head","T_mid","C_","Z_")
def core():
    x=os.path.join(HERE,"..","build","seal_audit"); s=os.path.join(HERE,"seal_audit.cpp")
    if not os.path.exists(x) or os.path.getmtime(x)<os.path.getmtime(s): os.makedirs(os.path.dirname(x),exist_ok=True); subprocess.check_call(["clang++","-O3","-std=c++17","-march=native","-ffast-math","-o",x,s])
    return x
class Scene:
    def __init__(s,D,M=None,I=None,skip=SKIP,extra=()):
        s.M=M or cb.read_mesh(D+"city_mesh.bin"); s.I=I if I is not None else cb.read_inst(D+"city_inst.bin"); s.tag=[]; s.ms=[]
        st=[k for k in s.M if k not in s.I and k[:2] in("W_","L_","S_") and not k.startswith(skip)]+list(extra); s.add([(k,s.M[k]) for k in st]); s.inst=[]
        for k,A in s.I.items():
            if k in s.M and len(A) and not k.startswith(skip): s.add([(k,s.M[k])]); s.inst.append((len(s.ms)-1,k,A))
        s.iname=np.concatenate([np.full(len(A),i) for i,(_,_,A) in enumerate(s.inst)]) if s.inst else np.zeros(0,int); s.ipos=np.vstack([A[:,:3] for _,_,A in s.inst]) if s.inst else np.zeros((0,3))
    def add(s,L):
        T=[];f=[];t=[]
        for k,m in L:
            for mt,V,N,U,C,F in m.S: T.append(V[F]/100); f.append(np.full(len(F),(mt in TWO)+2*(k=="W_water"),"u1")); t.append((k,mt,len(F)))
        s.ms.append((np.vstack(T).astype("<f4"),np.concatenate(f))); s.tag.append(t)
    def dump(s,p,mode,R,Dr=np.zeros((0,3))):
        with open(p,"wb") as f:
            i4=lambda x:f.write(np.int32(x).tobytes()); i4(len(s.ms))
            for T,q in s.ms: i4(len(T)); f.write(T.tobytes()); f.write(q.tobytes())
            i4(len(s.iname))
            for m,k,A in s.inst:
                X=cb.xform(A.astype(float)); X[:,:,3]/=100; inv=np.linalg.inv(X[:,:,:3]); W=np.concatenate([inv,-inv@X[:,:,3:]],2); r=np.zeros((len(A),25),"<f4"); r[:,1:13]=X.reshape(-1,12); r[:,13:]=W.reshape(-1,12); r[:,0]=np.full(len(A),m,"<i4").view("<f4"); f.write(r.tobytes())
            i4(mode); i4(len(R)); f.write(np.asarray(R,"<f4").tobytes()); i4(len(Dr)); f.write(np.asarray(Dr,"<f4").tobytes())
    def cast(s,mode,R,Dr=np.zeros((0,3))):
        t=tempfile.mkdtemp(prefix="seal_"); a,b=t+"/s.bin",t+"/o.bin"; s.dump(a,mode,R,Dr); subprocess.check_output([core(),a,b]); r=np.fromfile(b,np.dtype([("o","<f4",3),("d","<f4",3),("tb","<f4"),("tf","<f4"),("kind","<i4"),("tri","<i4"),("inst","<i4"),("ray","<i4")])); os.remove(a); os.remove(b); os.rmdir(t); return r[np.argsort(r["ray"],kind="stable")]
    def who(s,h,loc=False):
        """命中 → (网格, 材质)；没命中为 天空"""
        nm=np.full(len(h),"天空",dtype=object); mt=np.full(len(h),"",dtype=object); lc=np.full(len(h),-1); mi=np.where(h["inst"]<0,0,[s.inst[s.iname[i]][0] if i>=0 else 0 for i in h["inst"]]); ok=h["tri"]>=0
        for m in np.unique(mi[ok]):
            j=np.flatnonzero(ok&(mi==m)); e=np.cumsum([c for _,_,c in s.tag[m]]); q=np.searchsorted(e,h["tri"][j],side="right"); nm[j]=[s.tag[m][x][0] for x in q]; mt[j]=[s.tag[m][x][1] for x in q]; lc[j]=h["tri"][j]-np.r_[0,e][q]
        return (nm,mt,lc) if loc else (nm,mt)
def views(M,cell=4.,seed=7):
    """可驾驶面上每 4 m 一格取一点，离地 0.5~6 m 随机"""
    T=np.vstack([M[k].tri(("Asphalt","Paver")) for k in M if k.startswith(DRIVE)]).astype(float)/100; n=-np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); a=np.linalg.norm(n,axis=1)/2; T=T[(n[:,2]>a)&(a>1e-4)]; a=a[(n[:,2]>a)&(a>1e-4)]; g=np.random.default_rng(seed)
    k=np.maximum(1,np.ceil(a/2)).astype(int); i=np.repeat(np.arange(len(T)),k); r=g.random((len(i),2)); r=np.where(r.sum(1)[:,None]>1,1-r,r); P=T[i,0]+r[:,:1]*(T[i,1]-T[i,0])+r[:,1:]*(T[i,2]-T[i,0])
    P=P[g.permutation(len(P))]; _,u=np.unique(np.floor(P/[cell,cell,3]).astype(int),axis=0,return_index=True); return P[np.sort(u)]
def dirs(n):
    """仰角 -65°~+50°，水平附近更密"""
    i=np.arange(n)+.5; u=2*i/n-1; e=np.radians(np.where(u<0,-65,50)*np.abs(u)**1.6); t=i*2.399963; return np.c_[np.cos(e)*np.cos(t),np.cos(e)*np.sin(t),np.sin(e)]
def confirm(sc,H,j,n=8,ang=.0018):
    """对第 j 批漏点在周围约 0.1°（1600 宽、80° 视角下约 2 像素）抖动 8 条射线复核；一半以上仍看到背面才是真漏，否则是比像素还细的接缝擦边"""
    if not len(j): return np.zeros(0,bool)
    d=H["d"][j].astype(float); a=np.cross(d,np.where(abs(d[:,2:])<.9,[0,0,1.],[1.,0,0])); a/=np.linalg.norm(a,axis=1)[:,None]; b=np.cross(d,a); t=np.arange(n)*2*np.pi/n; D=(d[:,None]+ang*(np.cos(t)[None,:,None]*a[:,None]+np.sin(t)[None,:,None]*b[:,None])).reshape(-1,3); O=np.repeat(H["o"][j],n,0); q=sc.cast(2,np.c_[O,D]); k=np.where(H["kind"][j]==3,3,1); r=q["kind"].reshape(-1,n); m=(r==k[:,None])
    w=np.flatnonzero(k==3)                                      # 看到水面的：抖动后仍落在相近距离的水面
    if len(w): m[w]&=np.abs(q["tf"].reshape(-1,n)[w]/H["tf"][j[w]][:,None]-1)<.05
    return m.sum(1)>=n/2
def leaks(sc,D,nd=220,seed=7):
    """射线与判定。返回 H 命中、nm/mt 网格与材质、loc 该材质段内的三角形号、keep 计入漏点"""
    P=views(sc.M,seed=seed); up=sc.cast(2,np.c_[P+[0,0,.05],np.tile([0,0,1.],(len(P),1))]); room=np.minimum(up["tf"],up["tb"]); un,_=sc.who(up); under=(up["tb"]<up["tf"]-.01)&np.array([str(x).startswith(("W_terrain","S_","W_side","W_road","W_junction")) for x in un]); ok=(room>1.5)&~under;      # 视点须在路面之上、净空够 1.5 m；头顶第一面是地面/路面/楼板背面的在地下，剔除
    g=np.random.default_rng(seed-2); h=.5+5.5*g.random(len(P))**1.7; h=np.minimum(h,room-.2); V=P[ok]+np.c_[np.zeros((ok.sum(),2)),h[ok]]
    H=sc.cast(0,V,dirs(nd)); vi=H["ray"]//nd; c=np.bincount(vi[H["kind"]==1],minlength=len(V)); c2=np.bincount(vi[(H["kind"]==1)&(H["tb"]<2.5)],minlength=len(V)); ins=(c>nd*.35)|(c2>nd*.16);      # 视点陷在桥墩、灯箱等实心物里
    nm,mt,loc=sc.who(H,True); hit=H["o"]+H["d"]*np.where(H["kind"]==1,H["tb"],0)[:,None]; w=np.flatnonzero(H["kind"]==2)
    # 地平线以下见天：换算到水面 z=0 处的位置；超出水面范围（±4 km）即为地图尽头
    hit[w]=(H["o"]+H["d"]*(H["o"][:,2]/np.maximum(-H["d"][:,2],1e-4))[:,None])[w]; wt=np.flatnonzero(H["kind"]==3); hit[wt]=(H["o"]+H["d"]*H["tf"][:,None])[wt]; ok3=np.zeros(len(H),bool)
    if len(wt): u,iv=np.unique(np.round(hit[wt,:2]/2).astype(int),axis=0,return_inverse=True); g3=Scene(D,{"W_terrain":sc.M["W_terrain"]},{}); q=g3.cast(2,np.c_[u*2.,np.full(len(u),.05),np.tile([0,0,1.],(len(u),1))]); ok3[wt]=((q["tb"]<1e8)&(q["tb"]>.6))[iv.ravel()]      # 水面点正上方是地形：从缝里看到了陆地底下
    wt=wt[ok3[wt]] if len(wt) else wt                           # 上面按 2 m 取整只是粗筛；岸线附近要用精确位置再验
    if len(wt): q=g3.cast(2,np.c_[hit[wt,:2],np.full(len(wt),.05),np.tile([0,0,1.],(len(wt),1))]); ok3[wt]=(q["tb"]<1e8)&(q["tb"]>.1)
    far=np.zeros(len(H),bool); far[w]=np.abs(hit[w,:2]).max(1)>3990; keep=~far&~ins[vi]&((H["kind"]!=3)|ok3); j=np.flatnonzero(keep); real=np.zeros(len(H),bool); real[j[confirm(sc,H,j)]]=True
    return dict(raw=keep,H=H,nm=nm,mt=mt,loc=loc,hit=hit,keep=real,far=far,ins=ins,V=V,drop=int((~ok).sum()))
def audit(D,out=None,nd=220,M=None,I=None,sc=None,seed=7):
    t0=time.time(); sc=sc or Scene(D,M,I); d=leaks(sc,D,nd,seed); H,nm,mt,hit,keep,far,ins,V=[d[k] for k in("H","nm","mt","hit","keep","far","ins","V")]
    G=defaultdict(list)
    for i in np.flatnonzero(keep): G[nm[i] if H["kind"][i]==1 else "见天" if H["kind"][i]==2 else "陆地底下的水面",mt[i]].append(i)
    rows=[]
    for (a,b),L in G.items():
        L=np.array(L); q=np.round(hit[L]/12).astype(int); u,inv,ct=np.unique(q,axis=0,return_inverse=True,return_counts=True); o=np.argsort(-ct)[:6]; ds=np.minimum(H["tb"],H["tf"])[L]
        rows.append(dict(网格=a,材质=b,漏点=len(L),处数=len(u),中位距离=round(float(np.median(ds)),1),例=[dict(位置=hit[L][inv.ravel()==k][0].round(1).tolist(),视点=H["o"][L][inv.ravel()==k][0].round(1).tolist(),数=int(ct[k])) for k in o]))
    rows.sort(key=lambda r:-r["漏点"]); R=dict(视点=len(V),剔除视点=d.get('drop',0),射线=len(V)*nd,擦缝亚像素=int(d["raw"].sum()-keep.sum()),漏点=int(keep.sum()),背面=int((keep&(H["kind"]==1)).sum()),陆下见水=int((keep&(H["kind"]==3)).sum()),见天=int((keep&(H["kind"]==2)).sum()),水面尽头=int(far.sum()),视点在物体内=int(ins.sum()),物体内视点=V[ins].round(1).tolist(),用时=round(time.time()-t0,1),清单=rows)
    if out: json.dump(R,open(out,"w"),ensure_ascii=False,indent=1); np.save(out[:-5]+".npy",dict(H=H,nm=nm,mt=mt,hit=hit,keep=keep),allow_pickle=True)
    return R
def fam(n): return n.rstrip("0123456789").split("_c")[0].rstrip("0123456789") if n[:2]!="S_" or n[2:3] in "hv" else "S_楼壳"
def show(R):
    print({k:v for k,v in R.items() if k not in("清单","物体内视点")}); F=defaultdict(lambda:[0,0,""])
    for r in R["清单"]: q=F[fam(r["网格"]),r["材质"]]; q[0]+=r["漏点"]; q[1]+=r["处数"]; q[2]=q[2] or f'{r["网格"]} {r["例"][0]}'
    for k,v in sorted(F.items(),key=lambda x:-x[1][0]): print("%-22s %7d 点 %5d 处  %s"%("/".join(k),*v))
if __name__=="__main__":
    a=sys.argv[1:]; g=lambda k,d:a[a.index(k)+1] if k in a else d; D=a[0].rstrip("/")+"/" if a and a[0][0]!="-" else "SpeedAwakening/Content/Data/"; show(audit(D,g("-o",None),int(g("-n",220)),seed=int(g("-s",7))))
