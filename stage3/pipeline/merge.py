"""三方合并：merge.py 基准生成目录 基准成品目录 新生成目录 输出目录
基准生成 = 上次跑到 road_walls 为止（路面、护墙、桥底、人行道都已成形）的数据；基准成品 = 它接着封洞、落座之后、裁边之前的数据；新生成 = 这次跑到 road_walls 为止的数据。
成品 − (基准生成 − 新生成) + (新生成 − 基准生成)，网格按三角形、实例按行。没动过的内容逐字节沿用成品，所以烘焙会自动跳过。
道路改动也走这里：路面、护墙等按 200 m 方格分块，只有碰到的方格会不同。裁边、标线、切块、验证在合并之后对全图重跑。
退出码 0 合并完成；3 构件本身变了，必须跑全量；2 数据不一致。"""
import sys,os,json,time; from pathlib import Path
H=Path(__file__).resolve().parent; sys.path.insert(0,str(H.parent/"scripts"))
import numpy as np, citybin as cb
FULL=3
SPLIT={"W_bridge":("Concrete","Plaster","Metal"),"W_mural":("Mural",)}       # 与 close_city.SOLID 一致：这些材质带碰撞，其余拆到 W_trim_*
SETTLE=("F_","H_","V_","M_","P_")                                            # 新增这些实例后要重新落座、清路
def tris(q,pos=False):
    """每个三角形一个键。pos=True 只看顶点位置且不分正反（用来在成品里找，补在背后的反向面也一起找到）；否则含法线、UV、颜色与绕序"""
    _,V,N,U,C,F=q
    if not len(F): return np.zeros(0,"V8")
    P=np.round(np.asarray(V)[F].astype("f8")*(20 if pos else 100)).astype("i8")
    if pos: o=np.lexsort((P[...,2],P[...,1],P[...,0]),axis=1); P=np.take_along_axis(P,o[...,None],1)
    A=P.reshape(len(F),-1)
    if not pos: A=np.c_[A,np.round(np.asarray(N)[F].reshape(len(F),-1)*100).astype("i8"),np.round(np.asarray(U)[F].reshape(len(F),-1).astype("f8")*1000).astype("i8"),np.asarray(C)[F].reshape(len(F),-1)]
    return key(A)
def key(A): A=np.ascontiguousarray(A); return A.view(np.dtype((np.void,A.dtype.itemsize*A.shape[1]))).ravel()
def minus(a,b):
    """多重集 a−b 的布尔选择（同键多份按份数抵消）"""
    if not len(a): return np.zeros(0,bool)
    if not len(b): return np.ones(len(a),bool)
    u,i=np.unique(np.concatenate([a,b]),return_inverse=True); i=i.ravel(); ia,ib=i[:len(a)],i[len(a):]; n=np.bincount(ib,minlength=len(u)); o=np.argsort(ia,kind="stable"); s=ia[o]; st=np.r_[True,s[1:]!=s[:-1]]; r=np.arange(len(s))-np.maximum.accumulate(np.where(st,np.arange(len(s)),0)); k=np.zeros(len(a),bool); k[o]=r>=n[s]; return k
def same(a,b): return a.col==b.col and a.nan==b.nan and len(a.S)==len(b.S) and all(x[0]==y[0] and all(np.array_equal(p,q) for p,q in zip(x[1:],y[1:])) for x,y in zip(a.S,b.S))
def take(q,k): F=q[5][k]; u,i=np.unique(F,return_inverse=True); return [q[0]]+[np.asarray(q[x])[u] for x in(1,2,3,4)]+[i.reshape(-1,3).astype("i4")]
def dest(k,mt):
    for p,ms in SPLIT.items():
        if k.startswith(p): return k if mt in ms else "W_trim_"+k[2:]
    return k
def join(q,p):
    o=len(q[1]); return [q[0]]+[np.vstack([q[x],p[x]]) for x in(1,2,3,4)]+[np.vstack([q[5],p[5]+o]).astype("i4")]
def pieces(T,X):
    """X 中由 T 这几个三角形细分、微调而来的碎片：重心落在 T 内（重心坐标留 4% 余量）、离平面 6 cm 以内、朝向一致或相反。厘米"""
    o=np.zeros(len(X),bool); c=X.mean(1); f=lambda Q:np.cross(Q[...,1,:]-Q[...,0,:],Q[...,2,:]-Q[...,0,:]); nx=f(X); ax=np.linalg.norm(nx,axis=1); nx=nx/np.maximum(ax,1e-9)[:,None]
    for t in T:
        lo,hi=t.min(0)-8,t.max(0)+8; j=np.flatnonzero(((X.min(1)>=lo)&(X.max(1)<=hi)).all(1)&~o)
        if not len(j): continue
        n=f(t); a=n@n; u=n/a**.5; p=c[j]-t[0]; d=p@u; p=p-d[:,None]*u; v=np.cross(p,t[2]-t[0])@n/a; w=np.cross(t[1]-t[0],p)@n/a; o[j]=(abs(d)<6)&(v>-.04)&(w>-.04)&(v+w<1.04)&(abs(nx[j]@u)>.98)
    return o,ax.astype(float)/2
def guards(BR,BF,NR,OUT):
    """护墙骨架：没变的段沿用成品（含撞不动标记），变了的段用新的，标记取最近旧段"""
    from scipy.spatial import cKDTree; import reach_audit as ra
    (a,_),(f,cf),(n,cn)=[ra.guards(d+"guards.bin") for d in(BR,BF,NR)]; a,f,m=[[(k,q) for k,L in g for q in L] for g in(a,f,n)]; same_=len(a)==len(f); old={q.tobytes():i for i,(_,q) in enumerate(a)}; P=np.vstack([q[:,[0,1,4]] for _,q in f]); own=np.repeat(np.arange(len(f)),[len(q) for _,q in f]); t=cKDTree(P); c=[]; out={}; new=0
    for k,q in m:
        i=old.get(q.tobytes()) if same_ else None
        if i is None: d,j=t.query(q[:,[0,1,4]]); c.append((k,q,int(cf[np.bincount(own[j]).argmax()]) if np.median(d)<300 else 1)); new+=1
        else: c.append((k,f[i][1],int(cf[i])))
    for k,q,x in c: out.setdefault(k,[]).append((q,x))
    cb.write_guards(OUT+"guards.bin",[(k,[q for q,_ in L]) for k,L in out.items()]); open(OUT+"guards.bin","ab").write(b"SAGC"+np.array([x for L in out.values() for _,x in L],"u1").tobytes()); return new
def full(why): print("需要全量：",why); sys.exit(FULL)
def main(BR,BF,NR,OUT):
    t=time.time(); BR,BF,NR,OUT=[str(x).rstrip("/")+"/" for x in(BR,BF,NR,OUT)]
    rd=lambda d,f:open(d+f,"rb").read(); net=[f for f in["city_path.bin","city_move.bin","roadnet.bin"]+[f"route{i}.bin" for i in(1,3,7,9,10)] if rd(BR,f)!=rd(NR,f)]
    for f in net: open(OUT+f,"wb").write(rd(NR,f))                        # 路线、车流线变了就用新的，高程随后重新贴到路面
    gn=guards(BR,BF,NR,OUT)
    A,B=cb.read_mesh(BR+"city_mesh.bin"),cb.read_mesh(NR+"city_mesh.bin"); I,J=cb.read_inst(BR+"city_inst.bin"),cb.read_inst(NR+"city_inst.bin")
    ch=[k for k in dict.fromkeys([*A,*B]) if k not in A or k not in B or not same(A[k],B[k])]
    part=[k for k in ch if k in I or k in J]
    if part: full("构件本身的形状变了，会影响全城每一处摆放 "+" ".join(part[:12]))
    if set(J)-set(I): full("出现新构件 "+" ".join(sorted(set(J)-set(I))))
    M,K=cb.read_mesh(BF+"city_mesh.bin"),cb.read_inst(BF+"city_inst.bin"); rep=dict(网格=[],实例={},重新落座=False,路线变了=net,护墙段变了=gn); touched=set(); gone=[]; add=[]; lost=[]
    for k in ch:
        sa={q[0]:q for q in A[k].S} if k in A else {}; sb={q[0]:q for q in B[k].S} if k in B else {}; nd=na=0
        for mt in dict.fromkeys([*sa,*sb]):
            ka=tris(sa[mt]) if mt in sa else np.zeros(0,"V8"); kb=tris(sb[mt]) if mt in sb else np.zeros(0,"V8"); d=minus(ka,kb) if len(ka) and len(kb) else np.ones(len(ka),bool); n=minus(kb,ka) if len(ka) and len(kb) else np.ones(len(kb),bool); to=dest(k,mt); nd+=int(d.sum()); na+=int(n.sum())
            if d.any():
                x=take(sa[mt],d); xk=tris(x,True); w=np.unique(xk); own=tris(sa[mt],True); hit=np.zeros(len(w),bool); m=M.get(to)
                for q in (m.S if m else []):
                    if q[0]!=mt: continue
                    pk=tris(q,True); z=np.isin(pk,w); hit|=np.isin(w,pk)
                    if z.any(): q[:]=take(q,~z); touched.add(to)
                gone.append(w)
                if (~hit).any():                                         # 修补时被细分或挪动过几厘米的
                    T=x[1][x[5]].astype(float)[np.isin(xk,w[~hit])]; T=T[np.unique(tris([mt,*x[1:5],x[5][np.isin(xk,w[~hit])]],True),return_index=True)[1]]; g=lambda Q:np.linalg.norm(np.cross(Q[:,1]-Q[:,0],Q[:,2]-Q[:,0]),axis=1)/2; T=T[g(T)>1]; got=0.
                    for q in (m.S if m else []):
                        if q[0]!=mt or not len(T): continue
                        pk=tris(q,True); z=~np.isin(pk,own); j=np.flatnonzero(z); o,ar=pieces(T,q[1][q[5][j]].astype(float)); got+=ar[o].sum()
                        if o.any(): gone.append(pk[j[o]]); r=np.ones(len(pk),bool); r[j[o]]=False; q[:]=take(q,r); touched.add(to)
                    want=g(T).sum() if len(T) else 0.; rep.setdefault("修补改过的面",[]).append((to,mt,len(T),round(want/1e4,1),round(got/1e4,1)))
                    if abs(got-want)>.12*want+2e4: lost.append((to,mt,len(T),round(want/1e4,1),round(got/1e4,1)))
            if n.any(): add.append((to,mt,take(sb[mt],n),B[k]))
        rep["网格"].append((k,nd,na))
    if lost: rep["面积对不上"]=lost; print("修补时改过、面积对不上的旧面（按位置已尽量删净，靠后面的检查兜底）",len(lost),"处，相差最多 m²",max(round(abs(x[3]-x[4]),1) for x in lost),lost[:4])
    if gone:                                                             # 封口网格里补在旧面背后的反向面
        w=np.unique(np.concatenate(gone)); c=0
        for k,m in M.items():
            if not k.startswith("W_seal_"): continue
            for q in m.S:
                z=np.isin(tris(q,True),w)
                if z.any(): q[:]=take(q,~z); c+=int(z.sum()); touched.add(k)
        rep["撤掉旧面的反向补片"]=c
    new=[]; nk={}
    for to,mt,p,src in add:
        m=M.get(to) or M.setdefault(to,cb.Mesh(to,0 if to.startswith("W_trim_") else 1 if any(to.startswith(s) for s in SPLIT) else src.col,src.nan)); q=next((q for q in m.S if q[0]==mt),None); touched.add(to); new.append(p[1][p[5]].reshape(-1,3)); nk.setdefault(to,[]).append(tris(p,True))
        if q is None: m.S.append(p)
        else: q[:]=join(q,p)
    for k in touched: M[k].S=[q for q in M[k].S if len(q[5])]
    for k in [k for k in touched if not M[k].S]: del M[k]
    pts=[np.vstack(new)/100] if new else []; lay=[]
    for k in dict.fromkeys([*I,*J]):
        a,b=I.get(k,np.zeros((0,11),"f4")),J.get(k,np.zeros((0,11),"f4")); 
        if len(a)==len(b) and np.array_equal(a,b): continue
        d,n=a[minus(key(a),key(b))],b[minus(key(b),key(a))]; f=K.get(k,np.zeros((0,11),"f4")); miss=0
        if not len(d) and not len(n): continue                          # 只是次序不同
        if len(d):
            z=np.isin(key(f),key(d)); rest=d[~np.isin(key(d),key(f))]
            for v in rest:                                              # 修补时挪过位置的：认 1.5 m 内最近、大小相同的一件
                q=np.linalg.norm(f[:,:3]-v[:3],axis=1)+1e6*(z|(np.abs(f[:,5:8]-v[5:8]).max(1)>.01))
                if len(q) and q.min()<150: z[q.argmin()]=True
                else: miss+=1                                           # 修补时已经清掉了
            f=f[~z]
        K[k]=np.vstack([f,n]); rep["实例"][k]=(len(d),len(n),miss); pts.append(n[:,:3]/100)
        if len(n) and k.startswith(SETTLE): rep["重新落座"]=True; k not in("F_drain","F_manhole") and not k.startswith("H_walk") and lay.append((k,n))
    if lay:                                                              # 新摆的树、街具、灯杆落在路面上：要整套清路，成品上做不了
        import seal_road as sr; P=np.vstack([n[:,:3] for _,n in lay]).astype(float)/100; nm=np.concatenate([[k]*len(n) for k,n in lay]); T=sr.road_tris(M); i,z=sr.heights(sr.near(T,P,2),P[:,:2]); on=np.unique(i[abs(z-P[i,2])<.6])
        for x in on: k=str(nm[x]); A_=K[k]; K[k]=A_[~(abs(A_[:,:3]-P[x]*100).max(1)<1)]     # 新摆的东西落在车道上：不要
        rep["落在车道上不要的"]=len(on)
    pts=np.vstack(pts) if pts else np.zeros((0,3)); os.makedirs(OUT,exist_ok=True); cb.write_mesh(OUT+"city_mesh.bin",M); cb.write_inst(OUT+"city_inst.bin",K); cb.write_static(OUT,M)
    np.save(OUT+"../changed.npy",pts.astype("f4")); np.save(OUT+"../newpos.npy",(np.vstack(new)/100 if new else np.zeros((0,3))).astype("f4")); np.save(OUT+"../newtri.npy",{k:np.concatenate(v) for k,v in nk.items() if k[:2] in("W_","S_")},allow_pickle=True); rep.update(动过的网格=sorted(touched),用时=round(time.time()-t,1)); json.dump(rep,open(OUT+"../changed.json","w"),ensure_ascii=False,indent=1)
    print("改动网格 %d（删 %d 加 %d 三角形）"%(len(ch),sum(x[1] for x in rep["网格"]),sum(x[2] for x in rep["网格"])),"要重烘",len(touched),"实例",{k:v[:2] for k,v in rep["实例"].items()},"旧反向补片",rep.get("撤掉旧面的反向补片",0),"用时 %.1fs"%rep["用时"])
if __name__=="__main__": main(*sys.argv[1:5])
