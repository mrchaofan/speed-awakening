"""从同一未分件设计面构造整车物理零件。只在完成裁剪和收边之后赋予材质。
输出 stage3/build/{id}.pkl，独立零件由 modelize.py 导出。"""
import sys,os,pickle,json; sys.path.insert(0,"stage3/scripts"); from atlas import *
VW4=["side","top","front","rear"]; NL=len(NM); PLATE,HOLE,BLK,PIL,LR,LA,LC,LB,LR2,LA2,LC2,REC_,POPL,SAIL,DOR=range(NL,NL+15); assert NL+15<=64; LN=NM+["plate","hole","blk","pillar","lensR","lensA","lensC","bezel","lensR2","lensA2","lensC2","recess","poplid","sail","door2"]; LENS={LR:"R",LA:"A",LC:"W",LR2:"R",LA2:"A",LC2:"W"}; ZL=dict(R=LR,A=LA,W=LC,B=LB,R2=LR2,A2=LA2,W2=LC2)
import lampdef; from PIL import ImageDraw
_gf=nd.gaussian_filter
TOL,LAM=.00035,.012  # 基础简化容差 0.35 mm，1 弧度法线误差折 12 mm
def _fast(a,sigma,*r,**k):
    """大半径高斯先四合一降采样，速度快一个量级"""
    q=np.atleast_1d(sigma)
    if r or k or q[0]<9 or min(a.shape[:2])<64: return _gf(a,sigma,*r,**k)
    h,w=a.shape[:2]; h4,w4=h//4*4,w//4*4; b=a[:h4,:w4].astype(np.float32); b=b.reshape(h4//4,4,w4//4,4,*a.shape[2:]).mean((1,3)); b=_gf(b,np.r_[q[:2]/4.,q[2:]] if len(q)>1 else q[0]/4.); y=np.clip((np.arange(h)-1.5)/4,0,h4//4-1.001); x=np.clip((np.arange(w)-1.5)/4,0,w4//4-1.001); yi,xi=y.astype(int),x.astype(int); fy=(y-yi).astype(np.float32).reshape(-1,*[1]*(b.ndim-1)); fx=(x-xi).astype(np.float32).reshape(1,-1,*[1]*(b.ndim-2)); t=b[yi]*(1-fy)+b[yi+1]*fy; return t[:,xi]*(1-fx)+t[:,xi+1]*fx
nd.gaussian_filter=_fast
class Atlas:
    def __init__(s,c):
        # 冻结的技术参考只保留端面进气和车牌开口。所有钣金、玻璃、灯组另有三维边界。
        s.c=c
        path=f'stage3/ref/ports/{c.k}'
        with open(path+'.json') as stream:spec=json.load(stream)
        s.zmap=spec['zmap']
        s.ref=np.array(spec['ref'])
        s.newlamp=c.k in lampdef.R
        s.lab=np.zeros((AH,AW),np.uint8)
        with Image.open(path+'.png') as img:s.lab[:,2760:]=np.asarray(img)
        if not np.all(np.isin(s.lab[:,2760:],[0,ID['grille'],PLATE])):
            raise ValueError('端面开口参考不得指定钣金边界')
    def lamps(s):
        """把 lampdef 的轮廓变成 (u,z) 平面上的平滑有向距离场；圆灯直接在前/后视平面里判圆"""
        c=s.c; from lamps import surfx; s.LP=[]; S=1000.
        def uz(x,y): return .15+x/700,1.0643-y/700
        def yz(x,y,fr):
            u,z=uz(x,y); Y=np.linspace(.02,c.W/2-.004,240); X=surfx(c.f,Y,np.full(240,z),c.L,fr); U=Y+((c.L-X) if fr else X); q=np.maximum.accumulate(U); return float(np.interp(u,q+np.arange(240)*1e-7,Y)),z
        def sdf(P):
            P=np.array([uz(*q) for q in P]); lo=P.min(0)-.03; w,h=[int(v) for v in((P.max(0)+.03-lo)*S)]; I=Image.new("L",(w*4,h*4)); ImageDraw.Draw(I).polygon([tuple((q-lo)*S*4) for q in P],fill=255); m=np.asarray(I.resize((w,h),Image.BOX))>127
            d=nd.gaussian_filter(nd.distance_transform_edt(~m)-nd.distance_transform_edt(m),9.0 if min(w,h)>150 else 5.0)/S-.0012; return ("p",lo,d)
        s.pop=("t",*sdf([((a_-.15)*700,(1.0643-b_)*700) for a_,b_ in lampdef.POP[c.k]["p"]])[1:]) if c.k in lampdef.POP else None
        for T,fr in((lampdef.F,True),(lampdef.R,False)):
            for q in T.get(c.k,[]):
                if "yz" in q:                                                  # 前视平面 (|y|,z) 里的多边形
                    P=lambda t:[((a_-.15)*700,(1.0643-b_)*700) for a_,b_ in t]; f_=lambda t:("y",*sdf(P(t))[1:]); s.LP.append((fr,f_(q["yz"]),ZL[q["base"]],[(ZL[a],f_(t)) for a,t in q.get("z",[])],q["b"],0)); continue
                if "xy" in q:                                                  # 俯视平面 (离车头距离,|y|) 里的多边形（平躺在车头上的灯）
                    P=lambda t:[((a_-.15)*700,(1.0643-b_)*700) for a_,b_ in t]; s.LP.append((fr,("t",*sdf(P(q["xy"]))[1:]),ZL[q["base"]],[],[(d_,y_,r_,"#"+t_) for d_,y_,r_,t_ in q["b"]],0)); continue
                g=("c",*yz(*q["c"][:2],fr),q["c"][2]) if "c" in q else sdf(q["o"]); zz=[(ZL[a[0]],sdf(a[1]) if len(a)==2 else ("c",*yz(a[1],a[2],fr),a[3])) for a in q.get("z",[])]
                s.LP.append((fr,g,ZL[q["base"]],zz,[(*yz(x,y,fr),r,t) for x,y,r,t in q.get("b",[])],0))
    @staticmethod
    def ev(g,u,ya,z,xd=0):
        if g[0]=="c": return np.hypot(ya-g[1],z-g[2])-g[3]
        _,lo,d=g; u=ya if g[0]=='y' else u; u,z=(xd,ya) if g[0]=='t' else (u,z); i=(z-lo[1])*1000; j=(u-lo[0])*1000; return np.where((i<0)|(j<0)|(i>d.shape[0]-1)|(j>d.shape[1]-1),.05,nd.map_coordinates(d,[i,j],order=1,mode="nearest"))
    def lampkey(s,p,L,n):
        L=L.copy(); ya=np.abs(p[:,1]); z=p[:,2]
        for fr,g,base,zz,_,gk in s.LP:
            u=ya+((s.c.L-p[:,0]) if fr else p[:,0]); near=u<1.75; d=s.ev(g,u,ya,z,s.c.L-p[:,0]); m2=(d<0)&near
            # 顶面开口须同时满足外法线与上覆盖面约束。车底同一俯视坐标不属于灯罩。
            if g[0]=='t':m2&=(n[:,2]>.15)&(z>.33)
            if s.c.k=='nsx' and not fr:
                # 贯穿灯拐角向上收于尾翼基脚外侧，不能投射到行李厢盖的顶面。
                m2&=(p[:,0]<.214+.043*sst(.66,.75,ya))&(n[:,0]<-.28)
            L[m2]=base
            for l,zg in zz: L[m2&(s.ev(zg,u,ya,z)<0)]=l
        if s.pop is not None: L[(n[:,2]>.35)&(p[:,0]>s.c.L-.8)&(s.ev(s.pop,0,ya,z,s.c.L-p[:,0])<0)]=POPL
        return L
    def px(s,v,p):
        x,y,z=p.T; y=s.c.unw(x,y) if hasattr(s.c,"unw") else y; ox=np.array([region(None)[t][0] for t in VW4])[v]; oy=np.array([region(None)[t][1] for t in VW4])[v]; a=np.array([1,1,-1,1])[v]
        u=np.where(v<2,x,np.where(v==2,y,-y)); w=np.where(v==1,np.abs(y),z); w=w+np.where(v==2,np.interp(z,*s.zmap["front"]),0)+np.where(v==3,np.interp(z,*s.zmap["rear"]),0); return ox+a*u*P,oy-w*P
def clip(V,F,key):
    """沿标签边界精确切三角网。key(V)->int"""
    def nrm(V): g=grad(clip.f,V)[1]; return g/np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]
    N=nrm(V); K=key(V,N)
    def edges(F): E=np.sort(np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1); u,inv=np.unique(E,axis=0,return_inverse=True); return u,inv.reshape(3,-1).T
    for it in range(3):                                                       # 先在边界附近加密，灯口再多加两级
        E,I=edges(F); mx=K[E[:,0]]!=K[E[:,1]]; il=(K%64>=clip.hi)&(K%64!=DOR); mx&=(it==0)|il[E[:,0]]|il[E[:,1]]; hit=mx[I].any(1); need=np.zeros(len(E),bool); need[I[hit].ravel()]=True
        M=(V[E[need,0]]+V[E[need,1]])/2; f0,G=grad(clip.f,M); M=M-(f0/np.maximum((G**2).sum(1),.15))[:,None].clip(-.01,.01)*G; idx=-np.ones(len(E),int); idx[need]=len(V)+np.arange(need.sum()); V=np.vstack([V,M]); n=nrm(M); N=np.vstack([N,n]); K=np.r_[K,key(M,n)]
        m=idx[I]; c=(m>=0).sum(1); out=[F[c==0]]; q=c==3; a,b,d=F[q].T; x,y,z=m[q].T; out+=[np.stack(t,1) for t in((a,x,z),(x,b,y),(z,y,d),(x,y,z))]
        for r in range(3):
            q=(c==1)&(m[:,r]>=0); a,b,d=[F[q,(r+i)%3] for i in range(3)]; x=m[q,r]; out+=[np.stack(t,1) for t in((a,x,d),(x,b,d))]
            q=(c==2)&(m[:,r]<0); a,b,d=[F[q,(r+i)%3] for i in range(3)]; y,z=m[q,(r+1)%3],m[q,(r+2)%3]; out+=[np.stack(t,1) for t in((a,b,y),(a,y,z),(z,y,d))]
        F=np.vstack(out)
    E,I=edges(F); mx=K[E[:,0]]!=K[E[:,1]]; A,B=V[E[mx,0]],V[E[mx,1]]; NA,NB=N[E[mx,0]],N[E[mx,1]]; KA=K[E[mx,0]]; lo=np.zeros(len(A)); hi=np.ones(len(A))
    for _ in range(9): t=(lo+hi)/2; same=key(A+(B-A)*t[:,None],NA+(NB-NA)*t[:,None])==KA; lo=np.where(same,t,lo); hi=np.where(same,hi,t)
    t=np.clip((lo+hi)/2,.03,.97)[:,None]; idx=-np.ones(len(E),int); idx[mx]=len(V)+np.arange(mx.sum()); V=np.vstack([V,A+(B-A)*t]); n=NA+(NB-NA)*t; N=np.vstack([N,n/np.linalg.norm(n,axis=1)[:,None]]); m=idx[I]; c=(m>=0).sum(1); T=[F[c==0]]; Q=[K[F[c==0,0]]]
    for r in range(3):
        q=(c==2)&(m[:,(r+1)%3]<0); o,a,b=[F[q,(r+i)%3] for i in range(3)]; p,s=m[q,r],m[q,(r+2)%3]; ka,ko=K[a],K[o]
        for z,k in(((o,p,s),ko),((p,a,b),ka),((p,b,s),ka)): T.append(np.stack(z,1)); Q.append(k)
    q=c==3; a,b,d=F[q].T; x,y,z=m[q].T; o=len(V)+np.arange(q.sum()); V=np.vstack([V,(V[x]+V[y]+V[z])/3]); n=N[x]+N[y]+N[z]; N=np.vstack([N,n/np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]])
    for z3,k in(((a,x,o),a),((a,o,z),a),((b,y,o),b),((b,o,x),b),((d,z,o),d),((d,o,y),d)): T.append(np.stack(z3,1)); Q.append(K[k])
    return V,N,np.vstack(T),np.concatenate(Q)
clip.hi=LR; PAINTC=None; GR=(.538,.170,.435)                                            # 993 发动机盖格栅：中心 x、半长、半宽
from lamps import *; from interior import interior
def master(k,source=None):
    from body_design import set_master
    import surf
    c=Car(k)
    if source:
        spec=json.load(open(source))
        if spec['id']!=k: raise ValueError('曲面定义与车型不符')
        set_master(c,spec['coachwork_mm'])
        surf.load(c,source)
    else:
        set_master(c)
    return c

def split_shell(c,A):
    """母面、开口和板件在灰模阶段生成。视图索引不传给裁剪器。"""
    import relief,decim,panel_mesh
    from panel_layout import Layout, FUEL
    k=c.k
    A.lamps()
    layout=Layout(c,A)
    clip.f=c.f;clip.hi=LR
    V,Q=nets(c.f,(-.06,-c.W/2-.06,.02),(c.L+.06,c.W/2+.06,c.H+.06),.016)
    F=np.vstack([Q[:,[0,1,2]],Q[:,[0,2,3]]])
    V,N,F,lab=clip(V,F,layout.classify)
    lab=panel_mesh.heal_cells(V,F,lab)
    fixed=list(LENS)+[LB,POPL,HOLE,FUEL]
    V1=relief.fairedge(V,N,F,lab,fixed,tol=.00062,cap=.0025)
    V=relief.settle(V,V1-V,N,F,lab,c.f,rounds=3)
    V,N=relief.onto(V,N,c.f,0)
    V,N,F,idx=relief.unfold(V,N,F,lab);lab=lab[idx]
    owners=panel_mesh.owners(c,V,F,lab)
    valid=owners!='_'
    name,F,lab=owners[valid],F[valid],lab[valid]
    return (layout,*tessellate(c,V,N,F,lab,name))

def tessellate(c,V,N,F,lab,name):
    """所有车型共用的一遍自适应加密、拓扑清理和误差驱动离散。"""
    import decim,relief,panel_mesh
    k=c.k
    # 曲率高的轮眉/冲压线补一轮采样，不在投影视图边缘人为加密。
    def normal_turn():
        return np.minimum.reduce([(N[F[:,i]]*N[F[:,(i+1)%3]]).sum(1) for i in range(3)])
    for scale in (.013,.007):
        edges=np.maximum.reduce([np.linalg.norm(V[F[:,i]]-V[F[:,(i+1)%3]],axis=1) for i in range(3)])
        refine=(normal_turn()<np.cos(np.radians(9.)))&(edges>scale)
        if not refine.any():break
        nn=len(V)
        V,N,F,lab,name=relief.split(V,N,F,refine,lab,name)
        V,N=relief.onto(V,N,c.f,nn)
    V,N,F,idx=relief.unfold(V,N,F,lab)
    lab,name=lab[idx],name[idx]
    G=np.unique(name,return_inverse=True)[1].ravel()*100+lab
    # 曲率平缓的长外板在斑马纹中仍对法线插值误差敏感，压低长边影响。
    bend=np.zeros(len(V))
    for i in range(3):
        a,b=F[:,i],F[:,(i+1)%3]
        rate=np.linalg.norm(N[a]-N[b],axis=1)/np.maximum(.003,np.linalg.norm(V[a]-V[b],axis=1))
        np.maximum.at(bend,a,rate)
    tol=np.full(len(V),TOL)
    ix=F[np.isin(name,['Hood','Trunk','Body','FenderL','FenderR','BumperR','BumperF','DoorL','DoorR','DoorRL','DoorRR','PopUp'])].ravel()
    tol[ix]=.000179+.000149*sst(.7,6.2,bend[ix])
    tol[F[np.isin(name,['LampF','LampR','PopUp','FuelDoor'])]]=.00015
    F2,idx=decim.run(V,N,F,G,tol,LAM,ang=18.,maxlen=.135)
    # 灯口及三缝交汇处极短边会令毫米级折边翻转。在母面上按拓扑约束合并。
    for length in (.82,2.0,2.0):
        F2,keep=panel_mesh.short_edges(V,N,F2,G[idx],mm=length)
        idx=idx[keep]
    u,inv=np.unique(F2,return_inverse=True)
    f=inv.reshape(-1,3); v,n=V[u],N[u]
    print('共边离散',len(F),'→',len(f))
    if os.environ.get('CHK'):
        root=os.environ.get('SA_CHECK_DIR','stage3/build/check')
        os.makedirs(root,exist_ok=True)
        np.savez(f'{root}/dm_{k}.npz',V=v,N=n,F=f,g=name[idx],lab=lab[idx],
                 V0=V.astype(np.float32),N0=N.astype(np.float32),F0=F,g0=name)
    return v,n,f,lab[idx],name[idx]

def build(k,source=None):
    import panel_mesh,decim,trim_design
    from panel_layout import COWL,HOODVENT,DECKVENT,FUEL,DECKPLATE,FRAME,APRON
    c=master(k,source); A=Atlas(c)
    layout,V,N,F,lab,name=split_shell(c,A)
    L,W,H=c.L,c.W,c.H
    ce=V[F].mean(1);mid=sum(c.wx)/2;four=layout.four;bp=float(layout.split(np.array([.78]))[0])
    parts={}
    # 三维分件到这里已经完成。纹理坐标只供材质使用，不能影响几何。
    fn=N[F].mean(1); vax=np.argmax(np.abs(fn),axis=1)
    view=np.where(vax==1,0,np.where(vax==2,1,np.where(fn[:,0]>0,2,3)))
    contacts=panel_mesh.stationary_contacts(c,V,F,name)
    insets=panel_mesh.inset_shell(V,N,F,name,c.design['detail'],k)
    PT_=[ID[t] for t in ('hood','door','fender','roof','trunk','quarter','bumper','skirt')]+[DOR,FUEL]
    REC={FRAME:.003,APRON:.054,REC_:.021,ID['grille']:.027,ID['glass']:.004,COWL:.005,HOODVENT:.024,DECKVENT:.024,PLATE:.004,DECKPLATE:.004}
    vents={trim_design.SIDETAGS[kind]:depth*.001 for kind,shape,r,depth,b,count in c.design['trims']['intakes']}
    REC.update(vents)
    def emit(part,mat,V,N,UV,F,col=(1,1,1,1)):
        if not len(F): return
        parts.setdefault(part,[]).append((mat,np.asarray(V,np.float32),np.asarray(N,np.float32),np.asarray(UV,np.float32),np.asarray(F,np.int32),np.broadcast_to(np.asarray(col,np.float32),(len(V),4)).copy()))
    emit.dark=k in ("golf2","ae86","santana")
    HBk,TBk,RBk,FBk=[],[],[],[]; FLAT=[]
    if A.newlamp:
        for fr_,g_,b_,z_,B_,gk_ in A.LP:
            for y,z,r,t in B_:
                if t[0]=="#": FLAT.append((y,z,r,t[1:])); continue
                (HBk if t in"hp" else FBk if fr_ else RBk).append((y,z,r,t))

    else: HBk=list(HB.get(k,[]))
    roofuv=(.5,.5)
    def incirc(q,B,lim):
        if k=="p993" and B is HBk: return lim&(q[:,2]>.53)
        return np.any([(np.hypot(np.abs(q[:,1])-b[0],q[:,2]-b[1])<b[2]*1.0) for b in B],0)&lim if B else np.zeros(len(q),bool)
    VR=V
    for part in sorted(set(name)-{"_"}):
        V=VR
        if part=='Glass':
            from glazing import glazing
            glazing(c,emit,V,N,F[name==part])
            continue
        if part in insets:
            pids,compressed,*_=insets[part]
            V=VR.copy();V[pids]=compressed
        for L0 in sorted(set(lab[name==part])):
            if L0 in LENS or L0==LB:
                f=F[(name==part)&(lab==L0)]; u,inv=np.unique(f,return_inverse=True); f=inv.reshape(-1,3); v_,n_=V[u],N[u]; front=part=="LampF"
                if L0==LB: emit(part,"CarPart",panel_mesh.safe_shift(v_,n_,f,-n_*.003),n_,np.zeros((len(u),2)),f,(.018,.018,.02,.42)); continue
                cl_=LENS[L0]; B=RBk if not front else []; gl_=np.zeros(len(u))
                if cl_=="R" and part!='Reflector': gl_=np.clip(.22+sum(np.exp(-((np.abs(v_[:,1])-y)**2+(v_[:,2]-z)**2)/(1.5*r)**2) for y,z,r,cc in B if cc=="R"),0,1) if B else gl_+.4
                uv_,co_=lens(v_,n_,cl_,FPAT.get(k,0) if front else RPAT.get(k,2),gl_,front); parts.setdefault(part,[]).append(("CarLens",*[np.asarray(q,np.float32) for q in(v_+n_*.0005,n_,uv_)],f.astype(np.int32),co_.astype(np.float32)))
                q=v_[f].mean(1); fb=f; bz=FBEZ.get(k,(.40,.41,.42,.28,.9)) if front else (.62,.63,.64,.24,1.); dp=.064 if front else .040
                emit(part,"CarPart",panel_mesh.safe_shift(v_,n_,f,-n_*dp),n_,np.tile([bz[4],0],(len(u),1)),fb,(*bz[:3],bz[3])); continue
            sel=(name==part)&(lab==L0); f=F[sel]
            u,inv=np.unique(f,return_inverse=True); f=inv.reshape(-1,3)
            d=REC.get(L0,0.0)
            m='CarBody'
            col=(1.,1.,1.,1.)
            if L0==ID['glass']: m='CarGlass'
            if L0 in (HOODVENT,DECKVENT,REC_,ID['grille'],BLK) or L0 in vents:m='CarBlack'
            if L0 in (PLATE,DECKPLATE,COWL,SAIL,PIL,FRAME,APRON):
                m='CarPart';col=(.021,.024,.029,.48)
            if L0==APRON:col=(.012,.012,.015,.67)
            if L0==FRAME:col=(.051,.055,.059,.34)
            if k in ('golf2','santana','ae86') and part in ('BumperF','BumperR','SkirtL','SkirtR'):
                if L0 in PT_:m='CarPart';col=(.022,.024,.026,.45)
            uv=np.zeros((len(u),2))
            if m=='CarBody':
                # 中性材质。仍保留原有四视图 UV，避免日后涂装或贴花破坏分件。
                for vi in np.unique(view[sel]):
                    tri=F[sel&(view==vi)]
                    ui,ri=np.unique(tri,return_inverse=True)
                    X,Y=A.px(np.full(len(ui),vi),V[ui])
                    emit(part,m,V[ui],N[ui],np.c_[X/AW,Y/AH],ri.reshape(-1,3))
            else:
                inside=panel_mesh.safe_shift(V[u],N[u],f,-N[u]*d) if d else V[u]
                emit(part,m,inside,N[u],uv,f,col)
                if d>0 and L0!=ID['glass']:
                    if L0 in vents or L0 in (HOODVENT,DECKVENT,ID['grille']):
                        trim_design.intake_edges(emit,part,L0,V,N,F[sel],d)
                    ev=np.unique(panel_mesh.boundary(F[sel],len(V)))
                    panel_mesh.recess_walls(emit,part,V,N,F[sel],d,inside[np.searchsorted(u,ev)])
        # 内板与钣金外板共用真实开口。按局部曲率限制背板深度，翻边端点取同一内板坐标。
        backwall=None
        if part in insets and part!='Body':
            # GT-R 上下口之间的注塑横梁与前杠共一层内皮。按同一开口返回，
            # 不能让不在涂装面的黑色外框另用 22 mm 的通用回边穿过导风壁。
            inside_skin=PT_+([FRAME] if k=='r35' and part=='BumperF' else [])
            f=F[np.isin(lab,inside_skin)&(name==part)]
            if len(f):
                from scipy.spatial import cKDTree
                u,inv=np.unique(f,return_inverse=True);inner_f=inv.reshape(-1,3)
                bnd=np.unique(panel_mesh.boundary(f,len(V)))
                db=cKDTree(V[bnd]).query(V[u])[0]
                # 冲压盖板的折边只回卷几毫米，内层加强板在开口以内逐渐增厚。
                inset=.022-.009*(sst(.045,.085,db)-sst(.12,.165,db))
                if not part.startswith('FuelDoor'):
                    inset*=.15+.85*sst(.016,.075,db)
                if part=='Hood' and k=='f40':
                    # 复合材料前罩跨越两侧轮罩，弧顶处只保留薄夹层。
                    inset=np.minimum(inset,.010+.012*sst(.24,.48,np.abs(V[u,0]-c.wx[1])))
                if part=='Hood' and k=='e30m3':
                    inset*=1.-.38*sst(c.L-.41,c.L-.225,V[u,0])
                if part.startswith('Skirt'):inset*=.55
                if k=='r35' and part=='BumperF':
                    frame=np.unique(F[(lab==FRAME)&(name==part)])
                    inset+=.003*np.isin(u,frame)
                p=panel_mesh.safe_shift(V[u],N[u],inner_f,-N[u]*inset[:,None])
                backwall=V-N*.022
                backwall[u]=p
                emit(part,"CarPart",p,-N[u],np.zeros((len(u),2)),inner_f[:,::-1],(.16,.165,.175,.42))
        panel_mesh.flange(emit,part,V,N,F[name==part],insets.get(part),backwall,contacts)
    def fitted_skin(part):
        v=VR.copy()
        if part in insets:
            ids,skin,*_=insets[part]
            v[ids]=skin
        return v
    V=VR
    for part in("LampF","LampR","TailgateLamp","Reflector","PopUp"):                                     # 灯口橡胶压条：沿边界一圈，向内宽 4.5 mm、高出灯罩 1.2 mm
        f=F[name==part]
        if not len(f): continue
        V=fitted_skin(part)
        e=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]); code=e[:,0].astype(np.int64)*len(V)+e[:,1]; rev=e[:,1].astype(np.int64)*len(V)+e[:,0]; b=e[~np.isin(code,rev)]
        t=V[b[:,1]]-V[b[:,0]]; ln=np.linalg.norm(t,axis=1)+1e-9; inn=np.cross(N[b].mean(1),t); S_=np.zeros_like(V); [np.add.at(S_,b[:,j],inn) for j in(0,1)]; S_/=np.maximum(np.linalg.norm(S_,axis=1),1e-12)[:,None]
        a_,c_=b[:,0],b[:,1]; pr=[(.0002,-.003),(.00036,.0010),(.0022,.0018),(.0045,.0010),(.0050,-.004)] if part!='PopUp' else [(.00015,-.003),(.0003,.0004),(.0011,.0005),(.0022,.0004),(.0026,-.004)]; R_=[panel_mesh.move_ring(V,b,S_*w+N*h) for w,h in pr]
        for j in range(4): q=len(b); fn=N if j in(1,2) else (-S_ if j==0 else S_); i=np.arange(q); emit(part,"CarPart",np.vstack([R_[j][a_],R_[j][c_],R_[j+1][c_],R_[j+1][a_]]),np.vstack([fn[a_],fn[c_],fn[c_],fn[a_]]),np.zeros((4*q,2)),np.vstack([np.c_[i,i+q,i+2*q],np.c_[i,i+2*q,i+3*q]]),(.012,.012,.013,.45))
    # 灯腔隔板：不同罩色分区之间立一道壁，罩边有黑色压条
    for part in("LampF","LampR","TailgateLamp","Reflector"):
        V=fitted_skin(part)
        for L0 in LENS:
            f=F[(name==part)&(lab==L0)]
            if not len(f): continue
            e=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]); code=e[:,0].astype(np.int64)*len(V)+e[:,1]; rev=e[:,1].astype(np.int64)*len(V)+e[:,0]; b=e[~np.isin(code,rev)]; g=F[(name==part)&(lab!=L0)]; w=np.isin(b,np.unique(g)).all(1); b=b[w]
            if len(b):
                n=N[b].reshape(-1,3); p=V[b].reshape(-1,3); q=p-n*(.063 if part=="LampF" else .039); t=V[b[:,1]]-V[b[:,0]]; fn=-np.cross(t,N[b].mean(1)); fn/=np.maximum(np.linalg.norm(fn,axis=1),1e-9)[:,None]; i=np.arange(len(b)); emit(part,"CarPart",np.vstack([p,q]),np.repeat(np.vstack([fn,fn]),2,0),np.tile([.9,0],(len(p)*2,1)),np.vstack([np.c_[2*i+1,2*i,2*len(b)+2*i],np.c_[2*i+1,2*len(b)+2*i,2*len(b)+2*i+1]])[:,::-1],(.45,.46,.47,.3))
    V=VR
    # 内衬（只给玩家车）
    m=(lab!=ID["glass"])&(name=="Body")&(ce[:,0]>c.bl[0]-.05)&(ce[:,0]<c.ws[1]+.1)
    f=F[m]; u,inv=np.unique(f,return_inverse=True)
    lining=np.full(len(u),.026)
    for ax,r in enumerate(c.R):
        clearance=__import__('arches').distance(c,ax,V[u,0],V[u,2])
        lining=np.minimum(lining,.006+.020*sst(.025,.092,clearance))
    emit("Interior","CarBlack",panel_mesh.safe_shift(V[u],N[u],inv.reshape(-1,3),-N[u]*lining[:,None]),-N[u],np.zeros((len(u),2)),inv.reshape(-1,3)[:,::-1])
    # 头枕上方的可用高度取自实际座舱曲面，保留 36 mm 余量。
    from interior import seat_location
    seat=seat_location(k,c.ws,c.bl,c.wspan)
    z0=np.arange(.54,c.H+.08,.003)
    rest=c.f(0*z0+seat-.47,0*z0+np.polyval(c.pyl,mid)*.48+.12,z0)<0
    for x in interior(k,dict(max_rest=float(z0[rest][-1]) if rest.any() else c.H,ws=c.ws,bl=c.bl,zbelt=c.zbelt,yl=float(np.polyval(c.pyl,mid)),zTm=float(np.interp(mid,c.x,c.zT)),sill=float(np.interp(mid,c.x,c.zB)),wspan=c.wspan)): emit("Interior",*x)
    # 圆灯共用三维开口和安装基准，主车灯不在投影图集上重复裁剪。
    from round_lamp import install as round_optics
    lamps_mm=round_optics(c,layout,emit)
    t8=np.arange(12)*np.pi/6
    for y,z,rr,kd in HBk:
        # 先做透镜本体，再以实际碗沿和凸透镜求沿车长方向的安装深度。
        # 在斜置灯罩下取所有点的最小余量，避免仅用灯心平面造成边缘穿罩。
        rim=surfx(c.f,y+rr*np.cos(t8),z+rr*np.sin(t8),L)
        T=tilt(rim,y+rr*np.cos(t8),z+rr*np.sin(t8),1.0 if k in ('p993','e30m3','golf2') else .85)
        optics=bowl(np.zeros(3),rr,kd)
        body=np.vstack([piece[1] for piece in optics])
        centres=np.array([rim.mean(),y,z])
        pts=np.einsum('ij,kj->ik',body,T[0])+centres
        back,front=.12,0.
        need=.0028 if k in ('supra','p993') else .0016
        for _ in range(12):
            d=(front+back)*.5
            if c.f(pts[:,0]-d,pts[:,1],pts[:,2]).max()>-need:front=d
            else:back=d
        centres[0]-=back
        for s_ in(1,-1):
            for m_,v,n,u,f,cc in optics:emit('LampF',m_,*place(T[0],centres,s_,v,n,f,u),cc)
    for B_,pn,sg_ in((FBk,"LampF",1),(RBk,"LampR",-1)):
        for y,z,rr,cc_ in B_:
            yy_,zz_=y+rr*np.cos(t8),z+rr*np.sin(t8); rim=surfx(c.f,yy_,zz_,L,sg_>0); T=tilt(rim,yy_,zz_,.9,sg_); xc=(np.min(rim) if sg_>0 else np.max(rim))-sg_*.005
            head=pn
            if sg_<0 and k in ('e46gtr','p406') and y<layout.boot_edge(.13,z):head='TailgateLamp'
            if sg_<0 and k=='f40' and z<.46:
                # 下保险杠反光片不自发光，没有灯泡。
                continue
            for s_ in(1,-1):
                for m_,v,n,u,f,q_ in cup(rr,sg_,cc_):emit(head,m_,*place(T[0],np.array([xc,y,z]),s_,v,n,f,u),q_)
    for y,z,rr,ca,cb in TBk:
        rim=surfx(c.f,y+rr*np.cos(t8),z+rr*np.sin(t8),L,False); T=tilt(rim,y+rr*np.cos(t8),z+rr*np.sin(t8),1.0,-1)
        for s_ in(1,-1): [emit("LampR",m_,*place(T[0],np.array([rim.mean()+.001,y,z]),s_,v,n,f,u),cc) for m_,v,n,u,f,cc in roundtail(np.zeros(3),rr,ca,cb)]
    if k=="p993":                                                            # 发动机盖格栅：11 根真实叶片，贴着后背曲面
        from partlib import _loft
        Z=np.linspace(1.25,.45,1601); top=lambda x,y:Z[(c.f(np.full(1601,x),np.full(1601,y),Z)<0).argmax()]
        for x in np.linspace(GR[0]-GR[1]+.016,GR[0]+GR[1]-.016,11):
            e=max(.045-(GR[1]-abs(x-GR[0])),0); w=GR[2]-.045+np.sqrt(max(.045**2-e*e,0))+.003; S=[]
            for y in np.linspace(-w,w,21): za,zb=top(x-.008,y),top(x+.006,y); S.append([(x-.008,y,za-.017),(x-.0085,y,za-.014),(x+.003,y,zb-.0015),(x+.0055,y,zb-.003),(x+.0055,y,zb-.007)])
            m_,v,n,u,f,cc=_loft(S,"CarPart",(.016,.019,.022,.39),.18); emit("Trunk",m_,v,n,u,f,cc)
    for d_,y_,r_,t_ in FLAT:                                                  # 平躺在车头里的灯：灯碗朝前，埋在透明罩下
        Z=np.linspace(1.2,.2,1001); zt=float(Z[(c.f(np.full(1001,L-d_),np.full(1001,y_),Z)<0).argmax()])
        for s_ in(1,-1): [emit("LampF",m_,*place(np.eye(3),np.array([L-d_,y_,zt-r_-.008]),s_,v,n,f,u),q_) for m_,v,n,u,f,q_ in(bowl(np.zeros(3),r_,"h") if t_=="h" else cup(r_,1,t_))]
    popinfo=None
    if k in lampdef.POP:
        from popups import attach
        popinfo=attach(c,emit,fitted_skin('PopUp'),N,F[lab==POPL])
    from structure import fit
    fit(c,emit)
    from wing import stock
    for m_,v,n,u,f,cc in stock(c):
        emit('Spoiler',m_,v,n,np.tile(roofuv,(len(v),1)) if m_=='CarBody' else u,f,cc)
    from door_trim import MIRRORS,mirror_pair,door_cards
    mirror_pair(c,emit,c.design['trims'].setdefault('mirror',MIRRORS[k]))
    door_cards(c,emit,V,F,name)
    from partlib import handles
    panel_mesh.dress(c,emit,layout)
    trim_design.decorate(c,emit,layout)
    from fascia_detail import kit as bumper_details
    bumper_details(c,emit)
    
    for x_,m_,v,n,u,f,cc in handles(c,k): emit(("DoorR" if four and x_<bp else "Door")+("L" if v[0,1]>0 else "R"),m_,v,n,np.tile(roofuv,(len(v),1)) if m_=="CarBody" else u,f,cc)
    from partlib import rivets
    for v,n,f in rivets(c,k): emit("Body" if v[0,0]<mid else "Fender"+("L" if v[0,1]>0 else "R"),"CarPart",v,n,np.tile([.9,0],(len(v),1)),f,(.45,.46,.47,.35))
    import grille as gr
    for port in layout.mouths:port.make(c,emit)
    from plate_mount import install as plate
    plate_host=plate(c,emit)
    for fr_,vw_ in ((False,"rear"),):
        y0_,y1_=(0,1000) if fr_ else (1000,2048); m0=np.zeros((2048,4096),bool); m0[y0_:y1_,2760:]=A.lab[y0_:y1_,2760:]==ID["grille"]; mp=np.zeros((2048,4096),bool); mp[y0_:y1_,2760:]=A.lab[y0_:y1_,2760:]==PLATE; zo=float(np.interp(.5,*A.zmap[vw_])); pn="BumperF" if fr_ else "BumperR"
        # 格栅开口与牌照凹位在母面上已有归属。每个总成整体投到该开口，
        # 不能按材质或投影视角把同一块格栅的条带切给不同零件。
        from scipy.spatial import cKDTree
        apertures=np.flatnonzero(np.isin(lab,[ID['grille'],PLATE,DECKPLATE])&((ce[:,0]>mid)==fr_))
        host=cKDTree(ce[apertures]) if len(apertures) else None
        def fitted(items,default=pn):
            for item in items:
                target=default
                if host is not None:
                    q=item[1][::max(1,len(item[1])//100)]
                    dist,ix=host.query(q)
                    if np.median(dist)<.055:
                        labels,count=np.unique(name[apertures[ix]],return_counts=True)
                        target=str(labels[count.argmax()])
                emit(target,*item)
        if k=='f40' and not fr_:
            # 车牌与整片后散热网重叠，参考图中为独立的平板。
            mp[round(1900-(.721+zo)*P):round(1900-(.58+zo)*P),3276:3580]=True
            m0[mp]=False
        if not fr_ or not layout.mouths:
            fitted(gr.bars(c,m0,zo,fr_,k,[(y,z,r+.014) for y,z,r,_ in HBk] if fr_ else [],layout=layout))
        fitted(gr.plate(c,mp,zo,fr_))
    from partlib import variants
    from tailpipe import install
    install(c,parts,emit)
    for pn,L_ in variants(c,k,parts).items():
        for m_,v,n,u,f,cc in L_: emit(pn,m_,v,n,np.tile(roofuv,(len(v),1)) if m_=="CarBody" else u,f,cc)
    info=dict(id=k,pop=popinfo,wx=c.wx,R=c.R,L=L,W=W,H=H,zbelt=c.zbelt,ws=c.ws,bl=c.bl,wspan=c.wspan,yW=[float(np.interp(w,c.x,c.yW)) for w in c.wx],ref=(A.ref/255).tolist(),yl=float(np.polyval(c.pyl,mid)),zTm=float(np.interp(mid,c.x,c.zT)),sill=float(np.interp(mid,c.x,c.zB)),lampz=[float(np.mean([q[0] for q in HBk])) if HBk else .55,float(np.mean([q[1] for q in HBk])) if HBk else .60])
    if lamps_mm:info['lampz']=[.001*float(v) for v in lamps_mm[-1][:2]]
    info['intake_parents']={port.name+suffix:port.spec['mount'] for port in layout.mouths for suffix in (('L','R') if port.pair else ('',))}
    info['intake_parents'].update(plate_host)
    n2_=sum(len(x[4]) for L_ in parts.values() for x in L_)                    # 其余件（内板、内衬、内饰、后视镜、尾翼、格栅）同法离散
    for p_,L_ in parts.items():
        for j,(m_,v,n,u,f,cc) in enumerate(L_):
            # 黑色注塑保险杠、门槛和折边也是母面切出的原件，不能因材料不同再减一遍。
            if emit.dark and p_.startswith(('Bumper','Skirt')) and m_=='CarPart' and np.allclose(cc,[.022,.024,.026,.45]):continue
            if m_ in("CarLens","CarLampH","CarLampT") or len(f)<300 or (m_=="CarBody" and p_ not in("Spoiler","MirrorL","MirrorR") and p_[:7]!="Spoiler"): continue
            w_,a_,b_=np.unique(np.round(np.c_[v*2e4,n*50,u*500,cc*200]).astype(np.int64),axis=0,return_index=True,return_inverse=True); v,n,u,cc=v[a_],n[a_],u[a_],cc[a_]; f=b_.ravel()[f]; f=f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,2]!=f[:,0])]; g_=np.unique(np.round(cc[f].mean(1)*100),axis=0,return_inverse=True)[1].ravel(); hid=p_=="Interior" or (m_=="CarPart" and p_[:6] in("DoorL","DoorR","DoorRL","DoorRR","Hood","Trunk","Bumper","Fender","SkirtL","SkirtR"))
            f,_=decim.run(v,n,f,g_,.0012 if hid else .0004,.02 if hid else LAM,ang=35. if hid else 25.); q_,b_=np.unique(f,return_inverse=True); L_[j]=(m_,v[q_],n[q_],u[q_],b_.reshape(-1,3).astype(np.int32),cc[q_])
    from paint_breaks import finish as assign_coatings
    assign_coatings(c,layout,parts)
    print("附件离散",n2_,"→",sum(len(x[4]) for L_ in parts.values() for x in L_))
    import surf
    path=f"Models/Cars/{k}/surface.json"
    surf.save(c,path)
    os.makedirs("stage3/tex",exist_ok=True)
    for suffix,color in (("D",(212,212,212)),("N",(128,128,255)),("M",(255,0,0,0))):
        Image.new("RGB" if len(color)==3 else "RGBA",(64,64),color).save(f"stage3/tex/T_{k}_{suffix}.png")
    os.makedirs("stage3/build",exist_ok=True); pickle.dump((info,parts),open(f"stage3/build/{k}.pkl","wb")); print(k,{p:sum(len(x[4]) for x in v) for p,v in parts.items()}); return info,parts
if __name__=="__main__":
    for k in sys.argv[1:]: build(k,os.environ.get("SURFACE_JSON"))
