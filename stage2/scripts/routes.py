# 环线寻路：节点为各路中心点；换路连线（含车宽余量 3.4 m）必须完整落在同标高的路面/路口铺面内。由 gen_city.py exec。
import heapq
from shapely.prepared import prep
NID={(int(r_),int(j_)):k for k,(r_,j_) in enumerate(zip(RI,RJ))}
XE={}
def cross_edges(k):
    if k in XE: return XE[k]
    out=[]; p=RP[k]; z=RZ[k]; ids=[q for q in tr3.query_ball_point(p,30) if RI[q]!=RI[k] and abs(RZ[q]-z)<3.2]
    pgs=[J["pg"] for J in JN if abs(J["z"]-z)<4 and J["pg"].distance(Point(p))<20]
    if ids and pgs:
        U=prep(unary_union([q.buffer(.06) for *_,q in quads(p,z,34,3.6)]+[g_.buffer(.06) for g_ in pgs]))
        for q in ids:
            ln=LineString([p,RP[q]])
            if min(g_.distance(ln) for g_ in pgs)<.5 and U.contains(ln.buffer(1.7,cap_style="flat")): out.append((q,ln.length*1.03+.2))
    XE[k]=out; return out
def plan(a,b,ok):
    D_={a:0.}; B={}; h=[(0.,a)]
    while h:
        d,k=heapq.heappop(h)
        if k==b: break
        if d>D_[k]: continue
        r,j=int(RI[k]),int(RJ[k]); n_=len(RD[r]["P"]); E=[]
        for jj in(j-1,j+1):
            if RD[r]["closed"]: jj%=n_
            if (r,jj) in NID: q=NID[r,jj]; E.append((q,float(np.hypot(*(RP[q]-RP[k])))))
        for q,c in E+cross_edges(k):
            if q in ok and d+c<D_.get(q,1e18): D_[q]=d+c; B[q]=k; heapq.heappush(h,(d+c,q))
    if b not in D_: return None
    p=[b]
    while p[-1]!=a: p.append(B[p[-1]])
    return p[::-1]
def fit(xy,z):
    ok=set(); way=[]; last=-99
    for i in range(len(xy)):
        ids=[k for k in tr3.query_ball_point(xy[i],24) if abs(RZ[k]-z[i])<5.4]; ok.update(ids); rs_={int(RI[k]) for k in ids if np.hypot(*(RP[k]-xy[i]))<20}
        if len(rs_)==1 and i-last>40:
            k=min(ids,key=lambda k:np.hypot(*(RP[k]-xy[i])))
            if np.hypot(*(RP[k]-xy[i]))<2.5: way.append(k); last=i
    out=[]; bad=[]
    for a,b in zip(way,way[1:]+way[:1]):
        if a==b: continue
        p=plan(a,b,ok)
        if p is None: bad.append((RD[RI[a]]["n"],RP[a].round(),RD[RI[b]]["n"],RP[b].round())); p=[a]
        out+=p[:-1] if len(p)>1 else p
    st=[]                                                                  # 去掉"进去又原路退回"的折返
    for k in out:
        if k in st[-60:]: del st[len(st)-st[::-1].index(k):]
        else: st.append(k)
    return st,bad
for nm in("3 滨江短环","7 两江跨越环","9 朝天门两江环","10 天际云廊环"):
    r_=ROUTES[nm]; seq,bad=fit(np.asarray(r_["xy"],float),np.asarray(r_["z"],float)); A_=np.c_[RP[seq],RZ[seq],RW[seq]]; L_=np.r_[0,np.cumsum(np.hypot(*np.diff(np.vstack([A_,A_[:1]])[:,:2],axis=0).T))]; n_=int(L_[-1]/3); q=np.arange(n_)*L_[-1]/n_; A_=np.vstack([A_,A_[:1]]); A2=np.c_[[np.interp(q,L_,A_[:,k]) for k in range(4)]].T; A2[:,:3]=gaussian_filter1d(A2[:,:3],1.6,axis=0,mode="wrap")
    v,t=sim(dict(r_,xy=A2[:,:2],z=A2[:,2],w=A2[:,3],L=L_[-1],s=q))
    with open(O+"route%s.bin"%nm.split()[0],"wb") as f: f.write(struct.pack("<4si",b"SAR1",n_)); f.write(np.c_[A2[:,0]*100,-A2[:,1]*100,A2[:,2]*100,A2[:,3]*100,v*100].astype("<f4").tobytes())
    print("路线",nm,"点",n_,"长 %.0f m（原 %.0f）"%(L_[-1],r_["L"]),"理论 %.0fs"%t,"断开",bad)
