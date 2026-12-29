"""远景简化：每 200 m 一格，把楼面开间（窗、空调、阳台等）合并成一个低面数网格 Z_i_j（材质相同，夜间窗灯保留）；树用少面版 V_treeNf。由 gen_city.py 在写文件前 exec。"""
TILE=200.
def far_part(n):
    g=G(); w=W_/2; k=n.split("_"); mt="Tile" if k[-1]=="T" else "Plaster"; q=lambda m,x0,x1,z0,z1,y,c=(1,1,1,1):g.quad(m,(x1,y,z0),(x0,y,z0),(x0,y,z1),(x1,y,z1),c); DK=(.10,.10,.11,.6)
    if n=="B_glass": q("Glass",-w,w,.5,3.,0); q("Paint",-w,w,0,.5,.05,(.62,.64,.66,1)); q("Window",.1,w*.9,.55,2.9,.05); return g
    q(mt,-w,w,0,3.,0); t=k[1]
    if t=="win": q("Window",-.8,.8,.95,2.4,.05)
    if t=="ac": q("Window",-1.,.6,.95,2.4,.05); g.box("Paint",(1.1,.25,.75),(.86,.36,.6),(.82,.82,.80,.5),skip=("-y","b"))
    if t=="cage": q("Window",-.9,.9,.95,2.4,.05); g.box("Paint",(0,.28,.80),(2.1,.5,.07),(.30,.17,.10,.75),skip=("-y",)); g.box("Metal",(0,.28,2.53),(2.2,.6,.05),(.35,.42,.5,.5),skip=("-y",))
    if t=="bath": q("Window",-.35,.35,1.5,2.2,.05)
    if t[:4]=="balc":
        h=w-.1; q("Window",-1.3,1.3,.05,2.45,.05); g.box("Concrete",(0,.62,-.06),(W_-.1,1.25,.14),skip=("-y",))
        if t[4]=="0": g.box(mt,(0,.62,.52),(2*h,1.24,1.04),skip=("-y","b"))
        if t[4]=="1": g.box(mt,(0,.62,.45),(2*h,1.24,.9),skip=("-y","b","t")); q("Window",-h,h,.9,2.75,1.24); g.box("Metal",(0,.67,2.8),(2*h+.1,1.38,.05),(.30,.42,.55,.5),skip=("-y",))
        if t[4]=="2": q("Paint",-h,h,.94,1.04,1.2,DK); g.box("Paint",(.9,.60,.7),(.86,.36,.6),(.82,.82,.80,.5),skip=("-y","b"))
    return g
FB=[k for k in I if k.startswith("B_") and k!="B_shop"]; ZT={}
for k in FB:
    A=np.asarray(I[k],float).reshape(-1,11); T_=far_part(k).d; ij=np.floor(A[:,:2]*[1,-1]/TILE).astype(int)+50; c_,s_=np.cos(A[:,3]),np.sin(A[:,3])
    for key in np.unique(ij,axis=0):
        a=np.nonzero((ij==key).all(1))[0]; g=ZT.setdefault(tuple(key),G()); m_=len(a)
        for mt,L_ in T_.items():
            V=np.vstack([x[0] for x in L_]); N=np.vstack([x[1] for x in L_]); U=np.vstack([x[2] for x in L_]); C=np.vstack([x[3] for x in L_]); of=np.cumsum([0]+[len(x[0]) for x in L_[:-1]]); F=np.vstack([x[4]+o for x,o in zip(L_,of)]); n_=len(V)
            p=V[None]*A[a][:,None,5:8]; P3=np.stack([p[...,0]*c_[a,None]-p[...,1]*s_[a,None]+A[a,0,None],p[...,0]*s_[a,None]+p[...,1]*c_[a,None]+A[a,1,None],p[...,2]+A[a,2,None]],-1); N3=np.stack([N[None,:,0]*c_[a,None]-N[None,:,1]*s_[a,None],N[None,:,0]*s_[a,None]+N[None,:,1]*c_[a,None],np.tile(N[:,2],(m_,1))],-1)
            CC=np.tile(C,(m_,1,1)); tn=C[:,3]>.99; CC[:,tn,:3]*=A[a][:,None,8:11]; CC[:,tn,3]=.5; g.add(mt,P3.reshape(-1,3),(F[None]+np.arange(m_)[:,None,None]*n_).reshape(-1,3),np.tile(U,(m_,1)),CC.reshape(-1,4),N=N3.reshape(-1,3))
for (i,j),g in ZT.items(): M[f"Z_{i}_{j}"]=(g,0,1)
print("远景格",len(ZT),"三角形",sum(g.tris() for g in ZT.values()),"替代开间实例",sum(len(I[k]) for k in FB))
