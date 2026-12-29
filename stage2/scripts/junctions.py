# 路口：沿原路网把被裁掉的支路端头延伸到主路，做圆角铺面；铺面范围内主路护栏断开。由 gen_city.py 在同一命名空间 exec。
import shapely; from shapely.ops import unary_union
from shapely.geometry import Polygon,Point,LineString,MultiPoint
def edges(r):
    d=RD[r]
    if r==0: return EL,ER,ZL,ZR
    P_,Z_,W_1=d["P"],d["Z"],d["W"]; T_=np.gradient(P_,axis=0); T_/=np.maximum(np.hypot(*T_.T),1e-9)[:,None]; n_=np.c_[-T_[:,1],T_[:,0]]; return P_+n_*(W_1/2)[:,None],P_-n_*(W_1/2)[:,None],Z_,Z_
EDG=[edges(r) for r in range(len(RD))]
def quads(c,zref,rad,dz):
    """c 附近、标高接近的所有路面四边形"""
    out=[]
    for i in trA.query_ball_point(c,rad):
        r,j=RI[i],RJ[i]; n_=len(RD[r]["P"]); k=(j+1)%n_
        if (k==0 and not RD[r]["closed"]) or abs(RZ[i]-zref)>dz: continue
        l,rr,zl,zr=EDG[r]; q=Polygon([l[j],l[k],rr[k],rr[j]]); out.append((r,j,k,q if q.is_valid else q.convex_hull))
    return out
JN=[]; DEAD=[]
def mk(ln,zc,w,r):
    rad=ln.length+w+16; cen=ln.interpolate(.5,True); qs=quads((cen.x,cen.y),zc,rad,3.6)
    road=unary_union([q.buffer(.02) for *_,q in qs]+[J["pg"].buffer(.02) for J in JN if abs(J["z"]-zc)<3.6 and J["pg"].distance(cen)<rad]); near=road.intersection(ln.buffer(w/2+13)); U=unary_union([near,ln.buffer(w/2,cap_style="flat")]); U=U.buffer(4.5).buffer(-4.5)
    pt=U.difference(road).intersection(ln.buffer(w/2+9)); pt=pt.buffer(-.12).buffer(.12); L=[g_ for g_ in getattr(pt,"geoms",[pt]) if g_.area>1.5 and g_.distance(ln)<w/2]
    if not L: return
    pts=[]                                                            # 标高取自周边路缘，按距离加权
    for r_,j,k,q in qs:
        l,rr,zl,zr=EDG[r_]
        for A_,B_,za,zb in((l[j],l[k],zl[j],zl[k]),(rr[j],rr[k],zr[j],zr[k]),(l[j],rr[j],zl[j],zr[j])): t=np.linspace(0,1,7)[:,None]; pts.append(np.c_[A_*(1-t)+B_*t,za*(1-t)+zb*t])
    pts=np.vstack(pts); JN.append(dict(pg=unary_union(L),road=road,z=zc,pts=pts,tree=cKDTree(pts[:,:2]),r=r))
for r,d in enumerate(RD):
    if r==0: continue
    for e in(0,1):
        X=d["ext"][e]; c=d["P"][0 if e==0 else -1]; zc=float(d["Z"][0 if e==0 else -1]); w=float(d["W"][0 if e==0 else -1])
        if len(X)<2:
            ids=np.array(trA.query_ball_point(c,24)); ids=ids[(RI[ids]!=r)&(abs(RZ[ids]-zc)<4)]
            if not len(ids) or (np.hypot(*(RP[ids]-c).T)-RW[ids]/2).min()>w/2+6: DEAD.append((r,e))
            continue
        mk(LineString(X),zc,w,r)
for q_,z_,w_ in UTURN: mk(LineString(q_),float(z_),float(w_),-1)            # 完全落在两路夹角里的回头弯：只补铺面
def jz(J,p):
    p=np.atleast_2d(p); dd,ii=J["tree"].query(p,k=min(60,len(J["pts"]))); w=1/(dd+.03)**2.6; return (w*J["pts"][ii,2]).sum(1)/w.sum(1)
JT=shapely.STRtree([J["pg"] for J in JN])
def jhit(p,z,m=.6,dz=2.6):
    """点是否落在某个同标高路口铺面内"""
    q=Point(p); return any(JN[k]["pg"].distance(q)<m and abs(jz(JN[k],p)[0]-z)<dz for k in JT.query(q.buffer(m)))
def seg_open(E_,Ze,closed):
    n_=len(E_); o=np.zeros(n_,bool)
    for i in range(n_):
        j=(i+1)%n_
        if j or closed: o[i]=jhit((E_[i]+E_[j])/2,(Ze[i]+Ze[j])/2)
    return o
OPN=[(seg_open(l,zl,RD[r]["closed"]),seg_open(rr,zr,RD[r]["closed"])) for r,(l,rr,zl,zr) in enumerate(EDG)]
def runs(o,closed):
    """未开口区段的下标序列"""
    n_=len(o); keep=~o
    if not closed: keep=keep.copy(); keep[-1]=False
    if keep.all(): yield np.arange(n_+1)%n_; return
    s0=int(np.nonzero(~keep)[0][0]); cur=[]
    for t in range(1,n_+1):
        i=(s0+t)%n_
        if not closed and i==0 and cur: yield np.array(cur+[n_-1] if cur[-1]!=n_-1 else cur); cur=[]
        if keep[i]: cur.append(i)
        elif cur: yield np.array(cur+[i]); cur=[]
    if cur: yield np.array(cur+[(cur[-1]+1)%n_])
def guard(g,E_,D,Ze,flip,posts=True):
    """一段护栏：混凝土底座 + 双钢管；E_ 路缘线，D 朝外单位向量"""
    n_=len(E_); pr=[(0,-.1),(0,.5),(.06,.58),(.29,.58),(.35,.5),(.35,-1.2)]; A=[np.c_[E_+D*a,Ze+b] for a,b in pr]
    for a,b in zip(A,A[1:]): g.strip("Concrete",a,b,flip=flip,smooth=True)
    for k in(0,-1):
        q=[A[m][k] for m in range(6)]; [g.quad("Concrete",*t) for t in((q[0],q[1],q[4],q[5]),(q[5],q[4],q[1],q[0]),(q[1],q[2],q[3],q[4]),(q[4],q[3],q[2],q[1]))]
    for h_ in(.80,1.02):
        c=np.c_[E_+D*.17,Ze+h_]; ring=[c+np.c_[D*np.cos(t)*.05,np.full(n_,np.sin(t)*.05)] for t in np.arange(6)*np.pi/3]
        for k in range(6): g.strip("Metal",ring[k],ring[(k+1)%6],(.55,.58,.60,.42),flip=not flip,smooth=True)
def build_junctions():
    g=G(); gd_=G(); tv=M["W_terrain"][0].d["Ground"][0][0]; tk=cKDTree(tv[:,:2]); ge=G()
    for J in JN:
        for pg in getattr(J["pg"],"geoms",[J["pg"]]):
            pe=pg.buffer(.22,join_style="mitre"); b=pe.segmentize(1.5); x0,y0,x1,y1=pe.bounds; gr=np.stack(np.meshgrid(np.arange(x0,x1,1.7),np.arange(y0,y1,1.7)),-1).reshape(-1,2); gr=gr[distance(points(gr),pe.exterior)>.8] if len(gr) else gr; gr=gr[shapely.contains_xy(pe,gr[:,0],gr[:,1])] if len(gr) else gr
            bp=np.vstack([np.array(q.coords)[:-1] for q in [b.exterior,*b.interiors]]); V=np.vstack([bp,gr]); zv=jz(J,V)-.012; F=[]
            from scipy.spatial import Delaunay
            for t in Delaunay(V).simplices:
                m=V[t].mean(0)
                if not pe.buffer(.04).contains(Point(m)): continue
                a,b_,c_=V[t]; ar=(b_[0]-a[0])*(c_[1]-a[1])-(b_[1]-a[1])*(c_[0]-a[0])
                if abs(ar)>1e-4: F.append(t if ar>0 else t[::-1])
            if not F: continue
            F=np.array(F); V3=np.c_[V,zv]; n=np.cross(V3[F[:,1]]-V3[F[:,0]],V3[F[:,2]]-V3[F[:,0]]); N_=np.zeros_like(V3); [np.add.at(N_,F[:,k],n) for k in range(3)]; N_/=np.maximum(np.linalg.norm(N_,axis=1),1e-9)[:,None]
            g.add("Asphalt",V3,F,None,(1,1,1,.55),N=N_); gd_.add("Concrete",V3-[0,0,1.2],F[:,::-1],None,(1,1,1,1))
            nb_=unary_union([K["pg"].buffer(.35) for K in JN if K is not J and abs(K["z"]-J["z"])<3.6 and K["pg"].distance(pg)<2]); bd=pg.exterior.segmentize(1.5).difference(J["road"].buffer(.35)).difference(nb_)     # 铺面外缘：护栏 + 侧墙
            for s_ in getattr(bd,"geoms",[bd]):
                if s_.is_empty or s_.length<.8: continue
                E_=np.array(s_.coords); t=np.gradient(E_,axis=0); t/=np.maximum(np.hypot(*t.T),1e-9)[:,None]; D=np.c_[-t[:,1],t[:,0]]
                mid=E_[len(E_)//2]+D[len(E_)//2]*.3
                if pg.contains(Point(mid)): D=-D
                left=(t[0,0]*D[0,1]-t[0,1]*D[0,0])>0; ze=jz(J,E_); bl_=in_lane(np.c_[E_,ze]); [guard(ge,E_[a_],D[a_],ze[a_],flip=not left) for a_ in np.split(np.arange(len(E_)),np.nonzero(np.diff(bl_.astype(int)))[0]+1) if not bl_[a_[0]] and len(a_)>1]; hh=hat(E_+D*1.5); bt=np.where(ze-hh<7,np.minimum(hh-1.5,ze-1.2),ze-1.2); gd_.strip("Concrete",np.c_[E_+D*.35,ze-1.1],np.c_[E_+D*.35,bt],flip=not left)
                for q,dd,zz in list(zip(E_,D,ze))[1::2]:
                    if not in_lane([(*q,zz)])[0]: put("F_post",*(q+dd*.17),zz+.5,math.atan2(dd[1],dd[0])-math.pi/2)
            ids=np.array(tk.query_ball_point(pg.centroid.coords[0],math.sqrt(pg.area)*2+12),int)
            if len(ids): ids=ids[distance(points(tv[ids,:2]),pg)<4.6]
            if len(ids): tv[ids,2]=np.where(tv[ids,2]<J["z"]+9,np.minimum(tv[ids,2],jz(J,tv[ids,:2])-.5),tv[ids,2])
    for r,e in DEAD:                                                       # 地图边界断头：水马 + 导向牌封路
        l,rr,zl,zr=EDG[r]; k=0 if e==0 else -1; k2=2 if e==0 else -3; a,b=l[k],rr[k]; c=(a+b)/2; o=c-(l[k2]+rr[k2])/2; ya=math.atan2(*(b-a)[::-1]); L_=np.hypot(*(b-a)); n=int(L_//1.6)
        for i in range(n): q=a+(b-a)*(i+.5)/n; ge.box("Paint",(*q,zl[k]+.45),(1.5,.45,.9),(.62,.05,.02,.5) if i%2 else (.8,.8,.78,.5),ya)
        for i in range(0,n,2): q=a+(b-a)*(i+.5)/n; put("F_chevron",*q,zl[k]+.6,math.atan2(*(-o)[::-1])-math.pi/2)
    M["W_junction"]=(g,1,0); M["W_jdeck"]=(gd_,0,1); M["W_jguard"]=(ge,1,0)
    # 旗舰碰撞护栏在开口处去掉三角形
    mids=[]; op=[]
    for s_ in(0,1): E_=(EL,ER)[s_]; mids.append((E_+np.roll(E_,-1,0))/2); op.append(OPN[0][s_])
    kt=cKDTree(np.vstack(mids)); op=np.concatenate(op); L=M["C_rail"][0].d["Concrete"]; cut=0
    for i,(V,N_,uv,co,F) in enumerate(L): ok=~op[kt.query(V[F][:,:,:2].mean(1))[1]]; cut+=int((~ok).sum()); L[i]=(V,N_,uv,co,F[ok])
    print("路口铺面",len(JN),"处 面积 %.0f m²"%sum(J["pg"].area for J in JN),"旗舰护栏开口 %.0f m"%(op.sum()*ds),"断头",len(DEAD),"碰撞护栏去除三角形",cut)
