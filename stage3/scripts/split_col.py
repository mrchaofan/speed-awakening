"""碰撞和画面分开（用户决定 112）：split_col.py 数据目录。数据链里排在 cut_roads、fix_corner5 之后；可重复执行，没变的网格逐字节不变。
每个带碰撞的画面网格 X 另有一份看不见的 C_X（C_W_*、C_S_*、C_L_*），只有 C_ 网格参与碰撞。画面网格的碰撞标志写 2：烘焙成没有碰撞，其余烘焙规则照旧，外观不变。
C_X 的面与 X 同一位置、同一分段材质，只做两件事：
  地面一类的面里压平“竖直碎三角”（slivers.py），免得车底撞到看不见的墙；
  可撞断的护栏改成前后两片平整竖墙（与 C_wall 同一截面），不再有立柱、端面可勾，断开时由 SACityProps.cpp 与画面一起切换。
路面与撞不动的护栏已由 cut_roads.py 分出 C_drive_*、C_wall_*。"""
import sys,os,re,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, slivers
PRE=("C_W_","C_S_","C_L_")
def base(k): return k[2:] if k.startswith(PRE) else k
def ground_sliver(V,F):
    """竖直碎三角里，三个顶点周围的正经面都朝上（或朝下）的才算：墙上的细条本来就该竖直，不动"""
    b=slivers.bad(V[F])
    if not b.any(): return b
    X=V[F].astype(float); c=np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); a=np.linalg.norm(c,axis=1); _,h,_=slivers.shape(X); g=h>=1; _,id=np.unique(np.round(V,1),axis=0,return_inverse=True); id=id.ravel()[F]; n=id.max()+1; up=np.zeros(n); st=np.zeros(n); f=abs(c[:,2])>.7*a
    for i in range(3): np.add.at(up,id[g&f,i],a[g&f]); np.add.at(st,id[g&~f,i],a[g&~f])
    return b&((up>0)&(st<.05*up))[id].all(1)
def solid(m):
    o=cb.Mesh("C_"+m.name,1,0); s=np.zeros(4,int)
    for mt,V,N,U,C,F in m.S:
        if not len(F): continue
        q,i=np.unique(np.round(V.astype(float),2),axis=0,return_inverse=True); F=i.ravel()[F]; F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,0]!=F[:,2])]
        if not len(F): continue
        b=ground_sliver(q,F)
        if b.any():
            r=F[b]; W,R,st=slivers.fix(q,r,neigh=F[~b]); q=W; F=np.vstack([F[~b],R]); s+=st
        n=np.zeros((len(q),3),"<f4"); n[:,2]=1; o.S.append([mt,q.astype("<f4"),n,np.zeros((len(q),2),"<f4"),np.full((len(q),4),255,"u1"),F.astype("<i4")])
    return o,s
def rail(m,L):
    X=[]
    for s in L:
        s=s.astype(float); at=lambda x,z:np.c_[s[:,0]+s[:,2]*x,s[:,1]+s[:,3]*x,s[:,4]+z]
        for u in(0,35):
            a,c=at(u,-120 if u else -15),at(u,107); no=np.repeat(((s[:-1,2:4]+s[1:,2:4])/2)[None],2,0).reshape(-1,2)*(1 if u else -1); q=np.concatenate([np.stack([a[:-1],c[:-1],c[1:]],1),np.stack([a[:-1],c[1:],a[1:]],1)]); nv=-np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0])[:,:2]; b=(nv*no).sum(1)<0; q[b]=q[b][:,::-1]; X.append(q)
    X=np.concatenate(X).reshape(-1,3); q,i=np.unique(np.round(X,2),axis=0,return_inverse=True); F=i.reshape(-1,3); F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,0]!=F[:,2])]; n=np.zeros((len(q),3),"<f4"); n[:,2]=1
    return cb.Mesh("C_"+m.name,1,0,[["Concrete",q.astype("<f4"),n,np.zeros((len(q),2),"<f4"),np.full((len(q),4),255,"u1"),F.astype("<i4")]])
def face(D):
    """车够得着的楼底：外墙构件（窗、阳台、空调位……）本身没有碰撞，原来只有退进 0.3 m 的墙芯挡车，车头会插进墙里。沿外墙面补一层竖直面，阳台补到栏板外沿"""
    from pathlib import Path; from scipy.spatial import cKDTree; import reach_audit as ra
    w=ra.World(Path(D)); w.flood(ra.seeds(Path(D))); f=np.flatnonzero(w.fw>0); t=cKDTree(np.c_[w.xy(f),w.z[f]*.5]); X=[]; n=0
    for k,A in w.I.items():
        if not k.startswith("B_") or k=="B_shop" or not len(A): continue
        y1=-120. if "balc" in k else 0.; a=np.radians(A[:,3].astype(float)); u=np.c_[np.cos(a),np.sin(a)]; v=np.c_[-np.sin(a),np.cos(a)]; P=A[:,:3].astype(float); ok=np.zeros(len(A),bool)
        for e in(-1,0,1):                                                # 构件外墙前 0.6 m、上下 2.4 m 内有车能到的地方
            for h in(0,150,300): q=P[:,:2]+u*(e*150*A[:,5:6])+v*(y1-60); ok|=t.query(np.c_[q/100,(P[:,2]+h*A[:,7])/100*.5],distance_upper_bound=1.2)[0]<1.2
        for p,b,c,s,z in zip(P[ok],u[ok],v[ok],A[ok,5].astype(float)*165,A[ok,7].astype(float)*300):
            L=[(p[:2]-b*s+c*y1,p[:2]+b*s+c*y1)]
            if y1: L+=[(p[:2]-b*s,L[0][0]),(L[0][1],p[:2]+b*s)]
            for g,h in L:
                q=np.array([[*g,p[2]],[*h,p[2]],[*h,p[2]+z],[*g,p[2]+z]]); m=(g+h)/2-(p[:2]+c*(y1/2+30)); T=np.array([[0,1,2],[0,2,3]]); nv=-np.cross(q[1]-q[0],q[2]-q[0])[:2]; T=T if nv@m>0 else T[:,::-1]; X.append(q[T].reshape(-1,3))
            n+=1
    if not X: return None,0
    q,i=np.unique(np.round(np.concatenate(X),2),axis=0,return_inverse=True); N=np.zeros((len(q),3),"<f4"); N[:,2]=1; return cb.Mesh("C_face",1,0,[["Concrete",q.astype("<f4"),N,np.zeros((len(q),2),"<f4"),np.full((len(q),4),255,"u1"),i.reshape(-1,3).astype("<i4")]]),n
def main(D):
    t=time.time(); D=D.rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); st=dict(l.split() for l in open(D+"city_static.txt").read().split("\n") if l); G=dict(cb.read_guards(D+"guards.bin")); had={base(k) for k in M if k.startswith(PRE)}; M={k:m for k,m in M.items() if not k.startswith(PRE) and k!="C_face"}; O={}; n=ng=0; s=np.zeros(4,int)
    for k,m in M.items():
        if k[:2] not in("W_","S_","L_") or k in("S_h","S_v") or not(st.get(k)=="1" or k in had): continue
        if k=="W_water": continue
        if "guard" in k:
            if not G.get(k): continue
            c=rail(m,G[k]); ng+=1
        else: c,r=solid(m); s+=r
        if not c.S: continue
        m.col=2; O[c.name]=c; n+=1
    for k,m in M.items():                                                # 路面、撞不动的护栏：碰撞早已在 C_drive / C_wall，画面里也不再烘焙碰撞
        if k[:2] in("W_","S_","L_") and k not in("S_h","S_v","W_water") and m.col==1: m.col=2
    M.update(O); cb.write_mesh(D+"city_mesh.tmp",M); os.replace(D+"city_mesh.tmp",D+"city_mesh.bin"); cb.write_static(D,M)
    c,nf=face(D)                                                         # 用刚写好的碰撞求可达范围
    if c: M["C_face"]=c; cb.write_mesh(D+"city_mesh.tmp",M); os.replace(D+"city_mesh.tmp",D+"city_mesh.bin"); cb.write_static(D,M)
    print("楼底外墙补碰撞",nf,"开间"); print("独立碰撞网格",n,"（其中可断护栏",ng,"）三角",sum(len(q[5]) for c in O.values() for q in c.S),"；竖直碎三角 原有 %d 换成窄带 %d 剩 %d 动过顶点 %d"%tuple(s),"用时 %.0fs"%(time.time()-t))
if __name__=="__main__": main(sys.argv[1])
