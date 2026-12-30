"""台基：plinth.py 数据目录 [-n 只算不写]。在 settle_props.py 之后运行；它在放宽范围里仍放不平的桌子、站亭，脚下砌一块混凝土台基，整组落在台面上。可重复执行。
只加不删：面写进 W_plinth_*（Concrete，带碰撞，封闭方块），台面水平、比最高地面高 2 cm，四边接到最低地面以下 35 cm；桌子台基离地超过 28 cm 的一边加一级踏步。
选址：机动车道、行人线、赛道、停车点、停放车、街具、护栏、墙都让开；台基越矮越好，其次少挪。单位米。"""
import sys; from pathlib import Path; sys.path.insert(0,str(Path(__file__).parent))
import numpy as np, citybin as cb, settle_props as sp, seal_shape as sh
from settle_cars import ang
class Tiles:
    """按 260 m 分块收集台基，写成 W_plinth_*"""
    def __init__(s): s.d={}
    def add(s,mt,V,F): V=np.asarray(V,float); nm="W_plinth_%d_%d"%tuple(np.floor((V[:,:2].mean(0)+2100)/260).astype(int)); s.d.setdefault(nm,cb.Mesh(nm,1,0)).add(mt,V*100,F)
class Tiles:
    """按 260 m 分块收集台基，写成 W_plinth_*"""
    def __init__(s): s.d={}
    def add(s,mt,V,F): V=np.asarray(V,float); nm="W_plinth_%d_%d"%tuple(np.floor((V[:,:2].mean(0)+2100)/260).astype(int)); s.d.setdefault(nm,cb.Mesh(nm,1,0)).add(mt,V*100,F)
SIZE=dict(F_table=(1.02,1.02),F_bus=(2.72,.55)); HMAX=dict(F_table=.95,F_bus=1.3)
def rect(k,Y):
    """台基中心（局部）与半边长。站亭的立柱和长椅都在后半边，前面 0.7 m 就是行人线，台基只托到长椅前 0.4 m"""
    f=k[:7] if k.startswith("F_table") else "F_bus"; h=Y.sh[k]; return f,(np.array([h.bc[0],-.15]) if f=="F_bus" else np.zeros(2)),np.array(SIZE[f])
def site(Y,me,g):
    k,i=g[0]; f,c,e=rect(k,Y); P=Y.pos[k][i].copy(); line=[x[0] for x in Y.far(g,P[None])]; X=[]
    if f=="F_bus":
        for L,T,j in Y.lane(P):
            w=P[:2]-L[j,:2]; o=T[j,0]*w[1]-T[j,1]*w[0]; u=np.arctan2(T[j,1],T[j,0]); y=u+np.round(ang(P[3]-u)/np.pi)*np.pi; a,d=[x.ravel() for x in np.meshgrid(np.arange(len(L)),np.sign(o)*(abs(o)+np.arange(-.8,2.6,.2)),indexing="ij")]; X.append(np.c_[L[a,0]-T[a,1]*d,L[a,1]+T[a,0]*d,L[a,2],np.arctan2(T[a,1],T[a,0])+y-u]); 
        X.append(P[None,:4]); R=40
    else: q=np.arange(-18,18.1,.3); x,y,t=[v.ravel() for v in np.meshgrid(q,q,[0,.4,-.4,.8,-.8],indexing="ij")]; X=[np.c_[P[0]+x,P[1]+y,np.full(len(x),P[2]),P[3]+t]]; R=25
    X=np.vstack(X); X=X[np.hypot(*(X[:,:2]-P[:2]).T)<R]; u=np.array([(a,b) for a in np.linspace(-1,1,13 if f=="F_bus" else 9) for b in np.linspace(-1,1,7 if f=="F_bus" else 9)])*(e+.03)+c; w=X[:,None,:2]+sp.rot(X[:,3],u); o=Y.down(w[...,0],w[...,1],X[:,2:3]+2.2,X[:,2:3]-2.6)
    ok=(o[...,0]>0).all(1)&np.isin(o[...,3].astype(int),(0,2,3,4,5)).all(1); hi,lo=o[...,1].max(1),o[...,1].min(1); med=np.median(o[...,1],1); ok&=(hi-lo<HMAX[f])&(np.isin(o[...,3].astype(int),(2,3,5)).mean(1)>.6); X,hi,lo=X[ok],hi[ok],lo[ok]
    if not len(X): return None,"没有够小的高差"
    Q=np.c_[X[:,:2],hi+.02-Y.sh[k].z0,X[:,3],np.zeros(len(X))]; d=np.hypot(*(Q[:,:2]-P[:2]).T); s=np.argsort(np.round(d*.08+(hi-lo)*3,4),kind="stable"); Q,hi,lo=Q[s],hi[s],lo[s]; why="挤"
    flat=np.vstack([A[:,:3]*[.01,-.01,.01] for n,A in Y.I.items() if n.startswith(("F_drain","F_manhole","F_bulbs")) and len(A)])
    def gap(Q):                                                     # 台基边到其他物件、护栏、井盖、停放车
        r=np.full(len(Q),9.); O=np.vstack([Y.X[Y.own!=me],np.c_[flat[:,:2],np.full(len(flat),.35),flat[:,2]]])
        for n,q in enumerate(Q):
            v=O[(abs(O[:,:2]-q[:2]).max(1)<6)&(abs(O[:,3]-q[2])<2)]
            if len(v): b=abs(sp.rot(np.array([-q[3]]),v[:,:2]-q[:2])[0]-c)-e; r[n]=(np.hypot(*np.maximum(b,0).T)-v[:,2]).min()
        return r
    def lines(Q):
        m=np.array([(a,b) for a in np.linspace(-1,1,9) for b in(-1,0,1)])*e+c; R=Q[:,None,:2]+sp.rot(Q[:,3],m); C=Y.C; o=lambda A,x:np.c_[A[:,:3],x]; return C.near(C.CT,o(C.car,0*C.car[:,0]),R,Q[:,2],6),C.near(C.WT,o(C.walk,0*C.walk[:,0]),R,Q[:,2],4),C.near(C.RT,Y.A[:,:4],R,Q[:,2],16,True)
    def foot(Q):                                                    # 行人线到台基矩形的真实距离（线从台基中间穿过也算得出来）
        W=Y.C.walk; r=np.full(len(Q),9.)
        for n,q in enumerate(Q):
            v=W[(abs(W[:,:2]-q[:2]).max(1)<4)&(abs(W[:,2]-q[2])<2.5)]
            if len(v): r[n]=np.hypot(*np.maximum(abs(sp.rot(np.array([-q[3]]),v[:,:2]-q[:2])[0]-c)-e,0).T).min()
        return r
    F=(lambda Q:np.all([a>=b for a,b in zip(lines(Q),(1.7,.0,.3))],0)&(foot(Q)>=(.2 if f=="F_bus" else .3))&Y.spot(g,Q)&Y.stay(Q),lambda Q:(gap(Q)>=.0)&(Y.car(g,Q)>=.8),lambda Q:~Y.boxhit(g,Q)&~Y.boxhit(g,Q,True,True))
    for n in range(0,len(Q),600):
        q=Q[n:n+600]; l=lo[n:n+600]
        for t,fn in zip(("压行人线或车流","旁边挤满","插墙"),F):
            if len(q): m=fn(q); q,l=q[m],l[m]; why=t if len(q)==0 else why
        if len(q): return (q[0],l[0]),""
    return None,why
def block(S,o,a,e,z0,z1):
    """方块：中心、朝向、半边长、底、顶"""
    V=o+sp.rot(np.array([a]),np.array([(-1,-1),(1,-1),(1,1),(-1,1)])*e)[0]; V=np.vstack([np.c_[V,np.full(4,z)] for z in(z0,z1)])*[1,-1,1]; F=[[4,5,6],[4,6,7],[0,2,1],[0,3,2]]+[t for i in range(4) for j in[(i+1)%4] for t in([i,j,j+4],[i,j+4,i+4])]; F=np.array(F); n=cb.face(V,F); C=V.mean(0); r=((V[F].mean(1)-C)*n).sum(1)<0; F[r]=F[r][:,::-1]
    v=V[F].reshape(-1,3); S.add("Concrete",v,np.arange(len(v)).reshape(-1,3))                 # 面各用各的顶点，棱角不发糊
def main():
    D=Path(sys.argv[1]); Y=sp.Yard(D); M=cb.read_mesh(str(D/"city_mesh.bin")); S=Tiles(); S.d={k:m for k,m in M.items() if k.startswith("W_plinth_")}; n0={k:sum(len(s[5]) for s in m.S) for k,m in M.items()}; n=0
    for me,g in enumerate(Y.G):
        k,i=g[0]
        if not k.startswith(("F_table","F_bus")) or Y.good(g): continue
        r,why=site(Y,me,g); p=Y.pos[k][i].copy()
        if r is None: print("放不下",k,i,p[:3].round(1).tolist(),why,"食客",len(g)-1); continue
        q,lo=r; f,c,e=rect(k,Y); top=q[2]+Y.sh[k].z0; o=q[:2]+sp.rot(q[3:4],c[None])[0,0]; block(S,o,q[3],e,lo-.35,top); st=""
        if f!="F_bus":                                              # 踏步：最低的一边
            B=[]
            for t in range(4):
                a=q[3]+t*np.pi/2; w=o+(e[0]+.18)*np.array([np.cos(a),np.sin(a)]); v=w+sp.rot(np.array([a]),np.array([(x,y) for x in(-.17,.17) for y in(-.45,0,.45)]))[0]; z=Y.down(v[:,0],v[:,1],np.full(6,top+.5),np.full(6,top-1.5)); B.append((z[:,1].mean() if (z[:,0]>0).all() and np.isin(z[:,3].astype(int),(2,3,5)).all() and (z[:,1]<top).all() else 9,t,w,a,z[:,1].min(),z[:,1].max()))
            b=min(B); 
            if b[0]<top-.28 and (b[5]<top-.12): h=(b[0]+top)/2; block(S,b[2],b[3],np.array([.18,.45]),b[4]-.3,max(h,b[5]+.02)); st="带踏步"
        Y.move(g,q); n+=1; print("台基",k,i,p[:3].round(1).tolist(),"→",q[:3].round(2).tolist(),"挪 %.1f m 台高 %.2f~%.2f m"%(np.hypot(*(q-p)[:2]),.02,top-lo),st)
    print("台基",n,"座")
    if "-n" in sys.argv or not n: return
    M.update(S.d); sh.nanite(M,n0); ch=[k for k,m in S.d.items() if sum(len(s[5]) for s in m.S)!=n0.get(k,0)]; cb.write_mesh(str(D/"m.tmp"),M); (D/"m.tmp").replace(D/"city_mesh.bin"); Y.save(D)
    L=[l for l in (D/"city_static.txt").read_text().split("\n") if l]; h={l.split()[0] for l in L}; (D/"city_static.txt.tmp").write_text("\n".join(L+[f"{k} 1" for k in ch if k not in h])); (D/"city_static.txt.tmp").replace(D/"city_static.txt"); print("要重烘的网格",len(ch),*ch,"新增三角形",sum(sum(len(s[5]) for s in M[k].S)-n0.get(k,0) for k in ch))
if __name__=="__main__": main()
