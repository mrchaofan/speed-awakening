import sys; sys.path.insert(0,"stage0/scripts")
from network import *
from itertools import combinations
T={"1":(3500,4200),"2":(3500,4200),"3":(1800,2400),"4":(2500,3000),"5":(2500,3000),"6":(1200,1600),"7":(4500,6500),"8":(3000,4000),"9":(2400,3500),"10":(3000,4200)}
def curv(r):
    p=r["xy"]; md=dict(mode="wrap") if r["loop"] else {}
    if r["loop"]: d1=(np.roll(p,-1,0)-np.roll(p,1,0))/2; d2=np.roll(p,-1,0)-2*p+np.roll(p,1,0)
    else: d1=np.gradient(p,axis=0); d2=np.gradient(d1,axis=0)
    return (d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/np.maximum(np.hypot(*d1.T)**3,1e-6)
def sim(r,g=9.81,mu=1.15,V=61):
    """准静态估算：抓地 1.15g、约 300 kW/1400 kg、极速 220 km/h；不含 AI/人为失误。"""
    k=abs(curv(r)); v=np.minimum(np.sqrt(mu*g/np.maximum(k,1e-5)),V); n=len(v); ds=r["L"]/n; sl=np.gradient(r["z"])/ds
    if not r["loop"]: v[0]=1
    for _ in range(2):
        for i in range(n if r["loop"] else n-1):
            j=(i+1)%n; a=min(.7*g,214/max(v[i],3))-.0006*v[i]**2-g*sl[i]; v[j]=min(v[j],np.sqrt(max(v[i]**2+2*a*ds,1)))
        for i in range(n-1,-1 if r["loop"] else 0,-1):
            j=i-1; v[j]=min(v[j],np.sqrt(v[i]**2+2*(1.05*g+g*sl[i])*ds))
    return v,(ds/v).sum()
def braking(r,v):
    out=[];i=0;n=len(v)
    while i<n-1:
        if v[i+1]<v[i]-.01:
            j=i
            while j<n-1 and v[j+1]<=v[j]+.05: j+=1
            if (v[i]-v[j])*3.6>=35: out.append((r["s"][i],v[i]*3.6,v[j]*3.6,r["name"][j]))
            i=j
        i+=1
    return sorted(out,key=lambda q:q[2]-q[1])[:4]
def crossings(P,z,Q=None,zq=None):
    """返回平面交叉点与两条路高差。"""
    out=[]; same=Q is None; Q=P if same else Q; zq=z if same else zq
    a,b=P[:-1],P[1:]; c,d=Q[:-1],Q[1:]
    r=b-a
    for i in range(len(a)):
        s=d-c; den=r[i,0]*s[:,1]-r[i,1]*s[:,0]; w=c-a[i]
        with np.errstate(all="ignore"): t=(w[:,0]*s[:,1]-w[:,1]*s[:,0])/den; u_=(w[:,0]*r[i,1]-w[:,1]*r[i,0])/den
        par=abs(den)<.02*np.hypot(*r[i])*np.hypot(*s.T)  # 夹角<约1.1°视为同向重合，不算交叉
        for j in np.where(~par&(t>=0)&(t<1)&(u_>=0)&(u_<1))[0]:
            if same and j<i+8: continue
            out.append((a[i]+t[j]*r[i],float(z[i]),float(zq[j])))
    return out
def hairpins(r):
    k=curv(r)*r["L"]/len(r["z"]); n=0; i=0; acc=0; sg=0
    for q in k:
        if abs(q)<.03: 
            if abs(acc)>2.4: n+=1
            acc=0; continue
        if q*acc<0:
            if abs(acc)>2.4: n+=1
            acc=0
        acc+=q
    return n+(abs(acc)>2.4)
if __name__=="__main__":
    for n,r in ROUTES.items():
        ds=r["L"]/len(r["z"]); dz=np.diff(np.r_[r["z"],r["z"][0]] if r["loop"] else r["z"]); sl=dz/ds*100; v,t=sim(r); lo,hi=T[n.split()[0]]
        jump=np.hypot(*np.diff(r["xy"],axis=0).T).max(); k=abs(curv(r))
        X=crossings(np.vstack([r["xy"],r["xy"][:1]]) if r["loop"] else r["xy"],np.r_[r["z"],r["z"][0]] if r["loop"] else r["z"])
        print(f"\n{n}: {r['L']:.0f}m {'OK' if lo<=r['L']<=hi else '超出'+str((lo,hi))} | 爬升 {dz[dz>0].sum():.0f} 下降 {-dz[dz<0].sum():.0f} | 高度 {r['z'].min():.0f}~{r['z'].max():.0f} | 坡度 {sl.min():.1f}~{sl.max():.1f}% | 最小半径 {1/k.max():.0f}m @ {r['name'][k.argmax()]} | 发卡 {hairpins(r)} | 估时 {t:.0f}s 均速 {r['L']/t*3.6:.0f} 极速 {v.max()*3.6:.0f} | 点距最大 {jump:.1f}")
        D=[(p.round().astype(int).tolist(),round(abs(a-b),1)) for p,a,b in X]; print("  自交:",len(D),"处 最小高差",min([d for _,d in D],default="-"),D[:6])
        print("  刹车区:",[f"{s:.0f}m {a:.0f}->{b:.0f} {q}" for s,a,b,q in braking(r,v)])
    print("\n路段:"); tot=fic=0
    for n,d in S.items():
        L=d["s"][-1]; tot+=L; fic+=0 if d["real"] else L; g=np.gradient(d["z"],d["s"])*100
        print(f"  {n} {L:.0f}m {d['z'][0]:.0f}->{d['z'][-1]:.0f} 坡度 {g.min():.1f}~{g.max():.1f}% {d['layer']}")
    seen=set(); dup=0
    for n,e in FEDGE.items():
        for a,b in e: dup+=np.hypot(*(FP[a]-FP[b])) if (a,b) in seen else 0; seen.add((a,b))
    far_=sum(d["s"][-1] for n,d in S.items() if n.startswith("对岸") or n[:2] in("天际","汇流")); print(f"对岸 {far_:.0f}m 李子坝侧(含跨江桥) {tot-far_:.0f}m；对岸路段共用重复 {dup:.0f}m")
    print(f"总长 {tot:.0f}m 虚构 {fic:.0f}m 占 {fic/tot*100:.1f}%")
    print("\n立体交叉(高差>=5):"); bad=[]
    for (a,x),(b,y) in combinations(S.items(),2):
        for p,za,zb in crossings(x["xy"],x["z"],y["xy"],y["z"]):
            (print if abs(za-zb)>=5 else lambda *q:bad.append(q))(" ",p.round().astype(int).tolist(),a,round(za),"/",b,round(zb))
    print("高差不足(含正常平交):"); [print(*q) for q in bad]

    # 连通性：平面 <9m 且高差 <2m 视为相接
    from scipy.spatial import cKDTree
    N=list(S); par={n:n for n in N}
    def f(n):
        while par[n]!=n: n=par[n]
        return n
    T3={n:cKDTree(np.c_[S[n]["xy"],S[n]["z"]*4.5]) for n in N}; deg={n:0 for n in N}
    for a,b in combinations(N,2):
        if T3[a].count_neighbors(T3[b],9): deg[a]+=1; deg[b]+=1; par[f(a)]=f(b)
    G={}
    for n in N: G.setdefault(f(n),[]).append(n)
    print("\n连通分量",len(G),[g if len(g)<8 else len(g) for g in G.values()]); print("只有一处相接的尽端路:",[n for n in N if deg[n]<=1])
    for hi,lo in ((35,"L0/L1"),(65,"L1/L2"),(100,"L2/L3")):
        print("层间互通",lo,"李子坝:",[n for n in N if S[n]["z"].min()<hi<S[n]["z"].max() and S[n]["xy"][:,0].mean()>-450 and "对岸" not in n],"对岸:",[n for n in N if S[n]["z"].min()<hi<S[n]["z"].max() and ("对岸" in n or n[:2] in("天际","汇流"))])
