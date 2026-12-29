"""特征曲线：把板缝、棱线、饰条、裙边从参考浮雕里提成“样条曲线 + 截面函数”，之后几何只由这些函数生成，不再用逐像素高度。
一条特征 = 中心线 B 样条 C(t) ＋ 截面 h(d)=A(t)·G(d/w)+B(t)·(d/w)·G(d/w)，G 为高斯；A 控制凸/凹，B 控制台阶，截面沿线恒定（冲压棱线的真实特征），两端渐隐。"""
import numpy as np, scipy.ndimage as nd
from scipy.interpolate import splprep,splev
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import minimum_spanning_tree,breadth_first_order,connected_components
from scipy.spatial import cKDTree
P=580.; VIEWS=((0,2760,0,1000),(0,2760,1000,2048),(2760,4096,0,1000),(2760,4096,1000,2048)); WS=(2.,3.5,6.)
def ridges(h,s):
    """尺度 s 上的脊/谷中心像素与强度（正=凸，负=凹）"""
    g=lambda o:nd.gaussian_filter(h,s,order=o)*s*s; a,b,c=g((0,2)),g((1,1)),g((2,0)); m=(a+c)/2; r=np.sqrt(((a-c)/2)**2+b*b); l1,l2=m+r,m-r; big=np.abs(l1)>np.abs(l2); l=np.where(big,l1,l2); th=.5*np.arctan2(2*b,a-c)+np.where(big,0,np.pi/2); nx,ny=np.cos(th),np.sin(th); st=np.abs(l); yy,xx=np.mgrid[:h.shape[0],:h.shape[1]]; f=lambda k:nd.map_coordinates(st,[yy+k*ny,xx+k*nx],order=1,mode="nearest"); return (st>=f(1.))&(st>f(-1.)),-l
def paths(m,minlen):
    """细线像素 → 按最长路径拆成折线"""
    q=np.argwhere(m); o=[]
    if len(q)<minlen: return o
    pr=cKDTree(q).query_pairs(2.9,output_type="ndarray")
    if not len(pr): return o
    w=np.linalg.norm(q[pr[:,0]]-q[pr[:,1]],axis=1); T=minimum_spanning_tree(coo_matrix((w,(pr[:,0],pr[:,1])),(len(q),)*2).tocsr()); T=(T+T.T).tocsr(); n,l=connected_components(T,False); z=np.bincount(l)
    for i in np.where(z>=minlen*.6)[0]:
        ix=np.where(l==i)[0]; A=T[ix][:,ix]
        for _ in range(6):
            def far(s): od,pd=breadth_first_order(A,s,False); return od[-1],pd
            deg=np.asarray((A>0).sum(1)).ravel(); live=np.where(deg>0)[0]
            if len(live)<minlen*.6: break
            a,_p=far(live[0]); b,pd=far(a); L=[b]
            while L[-1]!=a and pd[L[-1]]>=0: L.append(pd[L[-1]])
            if len(L)<minlen*.6: break
            o.append(q[ix[L]].astype(float)); k=np.ones(len(ix)); k[L]=0; D=coo_matrix((k,(np.arange(len(k)),)*2)).tocsr(); A=(D@A@D).tocsr(); A.eliminate_zeros(); n2,l2=connected_components(A,False); z2=np.bincount(l2); j=z2.argmax()
            if z2[j]<minlen*.6: break
            k=(l2==j).astype(float); D=coo_matrix((k,(np.arange(len(k)),)*2)).tocsr(); A=(D@A@D).tocsr(); A.eliminate_zeros()
    return o
def shape(d,w): g=np.exp(-(d/w)**2); return g,(d/w)*g
def one(h,mask,edge,lb0,holes=(),minlen=130,passes=2,amin=.0006,rim=0):
    """一个视图：返回 (特征列表, 由特征函数重建的高度)"""
    F=[]; CC=[]; PC=[]; R=np.zeros_like(h); H=h*mask; inn=nd.distance_transform_edt(mask)
    for ps in range(passes):
        for s in((2.2,4.5) if ps==0 else (3.,)):
            c,l=ridges(H-R,s); st=np.abs(l); c&=(inn>5)
            for sg in(1,-1):
                k=c&(l*sg>.00022); lb,n=nd.label(nd.binary_dilation(k),np.ones((3,3))); mx=nd.maximum(st*k,lb,np.arange(n+1)) if n else [0]; k&=np.asarray(mx)[lb]>.0005
                for q in paths(k,minlen):
                    if len(q)<12: continue
                    q=nd.gaussian_filter1d(q,3,axis=0,mode="nearest"); L_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
                    if L_[-1]<minlen: continue
                    g=np.r_[True,np.diff(L_)>1e-6]
                    try: tck=splprep(q[g].T,u=L_[g],s=g.sum()*1.6,k=3)[0]
                    except Exception: continue
                    t=np.arange(0,L_[-1],1.); C=np.stack(splev(t,tck),1); T=np.stack(splev(t,tck,1),1); T/=np.maximum(np.linalg.norm(T,axis=1),1e-9)[:,None]
                    if len(t)>140:                                          # 剪掉线尾急转的小钩
                        a0=next((i for i in range(0,50,2) if (T[i]*T[i+45]).sum()>.80),0); a1=next((i for i in range(0,50,2) if (T[-1-i]*T[-46-i]).sum()>.80),0); C,T=C[a0:len(C)-a1],T[a0:len(T)-a1]; t=np.arange(len(C),dtype=float)
                    Nn=np.c_[-T[:,1],T[:,0]]; d=np.arange(-16,17.); X=C[:,None]+d[None,:,None]*Nn[:,None]; V=nd.map_coordinates(H-R,[X[...,0],X[...,1]],order=1); V=V-(V[:,:3].mean(1)+V[:,-3:].mean(1))[:,None]/2; best=None
                    for w in WS:
                        G=np.stack(shape(d,w),1); co=V@G@np.linalg.inv(G.T@G); md=np.median(co,0); co=np.tile(md,(len(t),1)); e=((V-co@G.T)**2).sum()
                        if best is None or e<best[0]: best=(e,w,co)
                    e,w,co=best; am=np.median(np.abs(co).max(1))
                    ci=np.clip(C.round().astype(int),0,np.array(h.shape)-1)
                    if am<amin or e>.80*(V**2).sum() or (edge[ci[:,0],ci[:,1]]<10).mean()>.35: continue
                    if rim and (inn[ci[:,0],ci[:,1]]<rim).mean()>.4: continue      # 贴着轮廓/开口边的是滤波边缘，外形由基准曲面负责
                    if CC and (cKDTree(np.vstack(CC)).query(C)[0]<9).mean()>.4: continue
                    if best[1]>=3 and md[0]<0 and abs(md[0])>.5*abs(md[1]): continue      # 宽谷紧贴强棱线＝高通滤波的振铃，不是造型
                    CC.append(C); PC.append(C) if sg>0 else None
                    eh=lambda q,d:any(a-30<q[1]<b+30 and c_-22<q[0]<d_+22 for a,b,c_,d_ in holes)
                    def ln_(q,d):
                        if not eh(q,d): return 22
                        for n_ in range(12,260):
                            if edge[tuple(np.clip((q+d*n_).round().astype(int),0,np.array(h.shape)-1))]<3: return n_+14
                        return 22
                    eg=lambda q:edge[tuple(np.clip(q.round().astype(int),0,np.array(h.shape)-1))]<17 or mask[tuple(np.clip(q.round().astype(int),0,np.array(h.shape)-1))]==0
                    lbl=lambda q:lb0[tuple(np.clip(q.round().astype(int),0,np.array(h.shape)-1))]; l0,l1,m0,m1=lbl(C[0]+T[0]*6),lbl(C[-1]-T[-1]*6),0,0
                    e0,e1=[max(eg(q),eg(q+r_)) or eh(q,0) for q,r_ in((C[0],-T[0]*10),(C[-1],T[-1]*10))]                 # 端点靠近板缝：沿切向延长穿过板缝，不在缝前淡出
                    if e0: m_=m0=ln_(C[0],-T[0]); xe=np.arange(1,m_+1.)[:,None]; C=np.vstack([C[0]-T[0]*xe[::-1],C]); T=np.vstack([np.tile(T[0],(m_,1)),T]); Nn=np.vstack([np.tile(Nn[0],(m_,1)),Nn])
                    if e1: m_=m1=ln_(C[-1],T[-1]); xe=np.arange(1,m_+1.)[:,None]; C=np.vstack([C,C[-1]+T[-1]*xe]); T=np.vstack([T,np.tile(T[-1],(m_,1))]); Nn=np.vstack([Nn,np.tile(Nn[-1],(m_,1))])
                    t=np.arange(len(C),dtype=float); co=np.tile(md,(len(t),1)); fade=np.clip(np.minimum(t+99*e0,t[-1]-t+99*e1)/40,0,1); fade=fade**3*(fade*(fade*6-15)+10); closed=np.linalg.norm(C[0]-C[-1])<9; fade=np.ones(len(t)) if closed else fade; co=co*fade[:,None]; lo=np.maximum(np.floor(C.min(0)-3*w-1),0).astype(int); hi=np.minimum(np.ceil(C.max(0)+3*w+2),h.shape).astype(int)
                    yy,xx=np.mgrid[lo[0]:hi[0],lo[1]:hi[1]]; pt=np.c_[yy.ravel(),xx.ravel()]; ds,j=cKDTree(C).query(pt,distance_upper_bound=3*w); ok=np.isfinite(ds); j,pt=j[ok],pt[ok]; dd=((pt-C[j])*Nn[j]).sum(1); a,b=shape(dd,w); al=((pt-C[j])*T[j]).sum(1); end=np.exp(-np.clip(np.abs(al)-1,0,None)**2/4); val=(co[j,0]*a+co[j,1]*b)*end; lc=lb0[tuple(np.clip(C.round().astype(int),0,np.array(h.shape)-1).T)]; o0=np.where(lc[:m0]!=l0)[0]; o1=np.where(lc[len(C)-m1:]!=l1)[0]; ta=np.ones(len(C))
                    if len(o0): q_=o0.max(); ta[:q_+1]=np.clip(1-(q_-np.arange(q_+1))/12.,0,1)
                    if len(o1): q_=len(C)-m1+o1.min(); ta[q_:]=np.clip(1-np.arange(len(C)-q_)/12.,0,1)
                    val=val*(ta**3*(ta*(ta*6-15)+10))[j]      # 延长段越过板缝后 2 cm 内平滑收尾，不与邻件的线叠加
                    A_=np.zeros(h.shape,np.float32); A_[pt[:,0],pt[:,1]]=val; R=R+A_; F.append(dict(knots=tck[0],ctrl=tck[1],width=w/P,A=co[::12,0],B=co[::12,1],closed=bool(closed),amp=float(am)))
    return F,R*mask
def vectorize(h,mask,lab,holes=()):
    h=h.copy(); mask=mask.copy(); edge=np.zeros(h.shape,np.float32)
    for x0,x1,y0,y1 in VIEWS:
        l=lab[y0:y1,x0:x1]; b=np.zeros(l.shape,bool); b[:,1:]|=l[:,1:]!=l[:,:-1]; b[1:]|=l[1:]!=l[:-1]; edge[y0:y1,x0:x1]=nd.distance_transform_edt(~b)
    for y0,y1 in((0,1000),(1000,2048)):                                      # 前/后视左右对称：中线 x=3428
        S=slice(3428-660,3428+661); a,m=h[y0:y1,S],mask[y0:y1,S]; a2,m2=a[:,::-1],m[:,::-1]; w=m.astype(float)+m2; h[y0:y1,S]=np.where(w>0,(a*m+a2*m2)/np.maximum(w,1),0)*m
    S=slice(1000,2048); q=np.minimum(np.arange(1048),2*920-1-np.arange(1048)); h[S,:2760]=h[1000:2048,:2760][q]; mask[S,:2760]=mask[1000:2048,:2760][q]; edge[S,:2760]=edge[1000:2048,:2760][q]      # 俯视：过中线后镜像，中线不是边界
    out=np.zeros_like(h,dtype=np.float32); FF={}
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(4) as ex: Z=list(ex.map(lambda v:one(h[v[2]:v[3],v[0]:v[1]].astype(float),mask[v[2]:v[3],v[0]:v[1]],edge[v[2]:v[3],v[0]:v[1]],lab[v[2]:v[3],v[0]:v[1]],holes if v[0]==0 and v[2]==0 else (),240 if v[0]==0 else 150,rim=15 if v[0]==0 and v[2]==0 else 45 if v[0]==0 else 12),VIEWS))
    for v,n,(F,R) in zip(VIEWS,("side","top","front","rear"),Z): out[v[2]:v[3],v[0]:v[1]]=nd.gaussian_filter(R,.8); FF[n]=[dict(width_mm=round(f["width"]*1000,1),closed=f["closed"],amp_mm=round(f["amp"]*1000,2),knots=np.round(f["knots"],1).tolist(),control=np.round(np.stack(f["ctrl"],1),1).tolist(),A_mm=round(float(np.median(f["A"])*1000),2),B_mm=round(float(np.median(f["B"])*1000),2)) for f in F]
    return out,FF
