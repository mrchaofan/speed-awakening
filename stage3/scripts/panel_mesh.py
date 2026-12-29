"""母面裁剪后的共边、分件、收边与真实翻边。长度均为米。
构造顺序：整车共边网格 -> 从零件关系得到三维缝宽 -> 板边圆角、侧壁、止口 -> 材质。
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from shell import ID
from panel_layout import COWL,HOODVENT,DECKVENT,FUEL,DECKPLATE,SLOT,FRAME,APRON

def norm(a):
    return a/np.maximum(1e-14,np.linalg.norm(a,axis=-1,keepdims=True))

def safe_shift(p,n,f,delta):
    """局部最小弯曲半径小于翻边厚度时，逐点减小法向深度并向两侧渐变。
    只在同一拓扑片上放松。不反转面序，也不删除穿插的板面。"""
    if not len(f):return p.copy()
    t=p[f]
    a0=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    ref=norm(a0)
    scale=np.ones(len(p))
    nn=norm(n[f].mean(1))
    threshold=np.minimum(.44,.70*(ref*nn).sum(1))
    edges=None
    for it in range(64):
        q=p+delta*scale[:,None]; t=q[f]
        a=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
        bad=((a*ref).sum(1)<.11*np.linalg.norm(a0,axis=1))|((norm(a)*nn).sum(1)<threshold)
        if not bad.any():return q
        j=f[bad]; low=scale[j].min(1)*.72
        if it>=9:
            # 长窄片上一个点的放松可能连续传到下一面，整圈按同一因子渐退。
            from scipy.spatial import cKDTree
            radius=.025+it*.001
            dist=cKDTree(p[np.unique(j)]).query(p,distance_upper_bound=radius)[0]
            scale*=1.-.25*np.maximum(1.-dist/radius,0)
            continue
        for u in j.T:np.minimum.at(scale,u,low)
        if edges is None:
            edges=np.r_[f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]
            i,j=edges.T
            damp=np.linalg.norm(p[i]-p[j],axis=1)/np.maximum(.012,np.maximum(np.linalg.norm(delta[i],axis=1),np.linalg.norm(delta[j],axis=1))*1.6)
        for _ in range(3):
            i,j=edges.T
            np.minimum.at(scale,i,scale[j]+damp)
            np.minimum.at(scale,j,scale[i]+damp)
    raise ValueError(f"偏移在 {bad.sum()} 个面上超出了局部曲率限制")

def move_ring(p,edge,d):
    """截面偏移不可使倒角的内边跨越前一截面，短弧局部缩小。"""
    i,j=edge.T
    axis=p[j]-p[i];val=(axis*axis).sum(1)
    fac=np.ones(len(p))
    for it in range(20):
        q=p+fac[:,None]*d
        bad=((q[j]-q[i])*axis).sum(1)<.22*val
        if not bad.any():break
        ab=edge[bad]; lo=fac[ab].min(1)*.75
        for u in ab.T:np.minimum.at(fac,u,lo)
    return q

def boundary(F,nv):
    f=F.astype(np.int64,copy=False)
    e=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]])
    forward=e[:,0]*nv+e[:,1]
    return e[~np.isin(e[:,1]*nv+e[:,0],forward)]

def pairs(V,F):
    e=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]])
    q=np.sort(e,axis=1); u=q[:,0].astype(np.int64)*len(V)+q[:,1]
    o=np.argsort(u,kind='stable')
    i=np.where(u[o][:-1]==u[o][1:])[0]
    a,b=o[i]%len(F),o[i+1]%len(F)
    return a,b,e[o[i]]

def short_edges(V,N,F,G,mm=.82):
    """保留各交汇点与网格连通关系，在母面上移除相对折边半径过短的边。
    只合并实际共边。禁用空间近邻焊接，避免玻璃、灯座或两条焊缝间的串接。
    """
    f=F.copy()
    active=np.ones(len(f),bool)
    adj={}
    e=np.r_[F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]
    d=np.linalg.norm(V[e[:,0]]-V[e[:,1]],axis=1)
    want=e[np.argsort(d)[:int((d<mm*.001).sum())]]
    if not len(want):return f,np.arange(len(f))
    nodes=np.zeros(len(V),bool);nodes[want]=True
    for i in np.flatnonzero(nodes[f].any(1)):
        for v in f[i]:adj.setdefault(v,set()).add(i)
    def stars(v):
        j=list(adj[v]);a=f[j]
        nb,ct=np.unique(a,return_counts=True)
        tags=set(G[j])
        if np.any(ct==1):tags.add(-1)
        return set(nb)-{v},tags
    def valid(u,v,discard):
        j=list(adj[u]-discard)
        if not j:return False
        orig=f[j].copy()
        t=orig.copy(); t[t==u]=v
        p=V[t]
        cr=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
        quality=(N[t].mean(1)*norm(cr)).sum(1)
        if np.all(quality>.55):return True
        # 已有坏面允许逐次消除，但不能制造新坏面。
        p=V[orig];old=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
        return bool(np.all(quality>=np.minimum(.55,(N[orig].mean(1)*norm(old)).sum(1)-1e-6)))
    for a,b in want:
        discard=adj[a]&adj[b]
        if not discard or len(discard)>2:continue
        sa,ga=stars(a);sb,gb=stars(b)
        if len(sa&sb)!=len(discard):continue
        for u,v,gu,gv in [(a,b,ga,gb),(b,a,gb,ga)]:
            if len(gu)>2 or not gu.issubset(gv):continue
            if len(gu)==2 and not (set(G[list(discard)])|({-1} if len(discard)==1 else set()))==gu:continue
            if not valid(u,v,discard):continue
            for i in discard:
                active[i]=False
                for x in f[i]:adj[x].discard(i)
            for i in adj[u]:
                f[i,f[i]==u]=v
                adj[v].add(i)
                for x in f[i]:adj.setdefault(x,set()).add(i)
            adj[u].clear()
            break
    return f[active],np.flatnonzero(active)

def heal_cells(V,F,L):
    """只处理裁剪交汇点附近的孤立小面，不能把一个错误视图切出的平面当作真实零件。"""
    from build_car import DOR,HOLE,BLK,PIL,REC_,SAIL
    a,b,e=pairs(V,F); ll=L.copy(); n=len(F)
    area=.5*np.linalg.norm(np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]),axis=1)
    size=np.linalg.norm(V[e[:,1]]-V[e[:,0]],axis=1)
    skin=[ID[t] for t in ('door','hood','quarter','fender','skirt','trunk','bumper')]
    panel=skin+[DOR]
    allowed=panel+[PIL,BLK,COWL,ID['glass'],ID['grille'],16,DECKPLATE]
    for iteration in range(4):
        same=ll[a]==ll[b]
        count,comp=connected_components(coo_matrix((np.ones(same.sum()),(a[same],b[same])),(n,n)),directed=False)
        ar=np.bincount(comp,area)
        limit=np.where(np.isin(ll,panel),.006,np.where(ll==ID['glass'],.004,.00023))
        tiny=(ar[comp]<limit)&np.isin(ll,allowed)
        if not tiny.any():break
        i=np.r_[a,b];j=np.r_[b,a]
        good=tiny[i]&~tiny[j]&np.isin(ll[j],panel+[BLK,PIL,COWL])
        # 灯组内侧被多种光学材质包围的极小像素孔属于灯座。
        from build_car import LB,LENS
        inside_lamp=tiny[i]&(ar[comp[i]]<.00006)&np.isin(ll[j],[LB,*LENS])
        good|=inside_lamp
        if not np.any(good):break
        targets=np.where(inside_lamp,LB,ll[j])
        w=coo_matrix((np.r_[size,size][good],(comp[i[good]],targets[good])),shape=(count,64)).tocsr()
        tgt=np.asarray(w.argmax(axis=1)).ravel()[comp]
        change=tiny&(tgt!=0)
        ll[change]=tgt[change]
        if not change.any():break
    # 白色倒车灯与红色灯罩相交处，极小的光学分色孤片并至同一灯座上相邻的主罩。
    # 只接受确实共享边的同色主分区，不能越过灯座修改钣金。
    from build_car import LR,LA,LC,LR2,LA2,LC2
    for tag,target in [(LR2,LR),(LC2,LC),(LA2,LA)]:
        q=ll==tag
        if not q.any():continue
        same=q[a]&q[b]
        _,comp=connected_components(coo_matrix((np.ones(same.sum()),(a[same],b[same])),(n,n)),directed=False)
        ar=np.bincount(comp,area)
        tiny=q&(ar[comp]<.000025)
        if not tiny.any():continue
        i=np.r_[a,b];j=np.r_[b,a]
        for label in np.unique(comp[tiny]):
            edge_tags=ll[j[(comp[i]==label)&(comp[j]!=label)]]
            if target in edge_tags:ll[comp==label]=target
            elif LC in edge_tags and tag==LR2:ll[comp==label]=LC
    return ll

def owners(c,V,F,lab):
    from build_car import HOLE,DOR,BLK,SAIL,PIL,PLATE,REC_,LENS,LB,POPL
    from trim_design import SIDETAGS
    lab=lab.copy()
    for kind,tag in SIDETAGS.items():lab[lab==tag]=ID[kind]
    ce=V[F].mean(1); x=ce[:,0]; fr=x>sum(c.wx)*.5
    side=np.where(ce[:,1]>0,'L','R')
    name=np.full(len(F),'Body',dtype='<U14')
    for code,target in [(ID['door'],'Door'),(DOR,'DoorR'),(ID['fender'],'Fender'),(ID['skirt'],'Skirt')]:
        m=lab==code
        name[m]=np.char.add(target,side[m])
    for labels,target in (([ID['hood'],HOODVENT],'Hood'),([ID['trunk'],REC_,DECKVENT,DECKPLATE],'Trunk'),
            ([ID['glass']],'Glass'),([FUEL],'FuelDoor'),([BLK],'Floor'),([POPL],'PopUp'),([HOLE,SLOT],'_')):
        name[np.isin(lab,labels)]=target
    if c.k=='f40':
        name[lab==FUEL]=np.char.add('FuelDoor',side[lab==FUEL])
    lamp=np.isin(lab,[*LENS,LB,ID['headlight'],ID['taillight']])
    name[lamp]=np.where(fr[lamp],'LampF','LampR')
    # 一组尾灯跨两个运动件时，灯腔与灯罩整组随其安装件。
    if c.k in ('e46gtr','p406'):
        from build_car import LR2,LC2,LA2
        name[lamp&~fr&np.isin(lab,[LR2,LC2,LA2])]='TailgateLamp'
    if c.k=='f40':
        name[lamp&~fr&(ce[:,2]<.46)]='Reflector'
    bumper=np.isin(lab,[ID['bumper'],ID['grille'],PLATE,FRAME,APRON])
    name[bumper]=np.where(fr[bumper],'BumperF','BumperR')
    # 格栅、号牌和通风口是开口，不应沿视图边缘再剪出一块板。
    for tag in [ID['grille'],PLATE,DECKPLATE,HOODVENT,DECKVENT,REC_,COWL]:
        ii=np.flatnonzero(lab==tag)
        if not len(ii):continue
        if tag in (HOODVENT,DECKVENT,REC_,COWL,DECKPLATE):continue
        a,b,e=pairs(V,F)
        both=(lab[a]==tag)&(lab[b]==tag)
        _,l=connected_components(coo_matrix((np.ones(both.sum()),(a[both],b[both])),(len(F),len(F))),False)
        for co in np.unique(l[ii]):
            q=ii[l[ii]==co]; ed=np.r_[b[(l[a]==co)&(l[b]!=co)],a[(l[b]==co)&(l[a]!=co)]]
            targets=name[ed]
            ok=np.isin(targets,['Hood','Trunk','BumperF','BumperR','Body'])
            if not ok.any():continue
            vals,counts=np.unique(targets[ok],return_counts=True)
            name[q]=vals[counts.argmax()]
    return name

def settle_inset(v,n,f,b,delta,s):
    """收边后沿边界切线重新分布过短的边。板边的内收距离优先于采样位置。
    一个角点应保留角平分线上的斜接，邻点沿裁边滑行，避免把整段板缝一并挤窄。
    """
    i,j=b.T
    direction=norm(v[j]-v[i])
    turn=np.zeros_like(v)
    for a in (i,j):np.add.at(turn,a,direction)
    weight=np.minimum(np.linalg.norm(turn,axis=1)*.5,1.)**8
    rim=norm(np.cross(n,s))
    ablen=np.linalg.norm(v[j]-v[i],axis=1)
    for _ in range(15):
        miss=-.56*ablen-((delta[j]-delta[i])*direction).sum(1)
        use=miss>1.e-7
        if not use.any():break
        a=i[use];d=j[use];t=direction[use]
        x=(rim[a]*t).sum(1)
        y=(rim[d]*t).sum(1)
        move=miss[use]/np.maximum(weight[a]*x*x+weight[d]*y*y,.10)
        np.add.at(delta,a,-rim[a]*(move*x*weight[a])[:,None])
        np.add.at(delta,d,rim[d]*(move*y*weight[d])[:,None])
    # 约束局部雅可比，沿面滑动，优先由内点和弧长方向吸收压缩。
    ref=norm(np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]))
    face=norm(n[f].mean(1))
    ar=(np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])*ref).sum(1)
    margin=.24*ar
    def dot(a,b):return np.sum(a*b,axis=-1)
    boundary=np.zeros(len(v),bool)
    boundary[i]=True
    local=np.ones(len(f),bool)
    for _ in range(32):
        ix=np.flatnonzero(local)
        p=(v+delta)[f[ix]]
        cr=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
        land=dot(cr,ref[ix])
        bad=(land<.174*ar[ix])|(dot(norm(cr),face[ix])<.57*np.minimum(1.,dot(ref[ix],face[ix])))
        if not bad.any():break
        w=ix[bad]
        p=p[bad]
        h=f[w]
        normal=ref[w]
        target=margin[w]-land[bad]
        # 对法向误差很大的狭长面，一并约束投影面积。
        bad_angle=dot(norm(cr[bad]),face[w])<.57*np.minimum(1.,dot(ref[w],face[w]))
        if bad_angle.any():
            adjust=face[w]-.61*norm(cr[bad])
            normal[bad_angle]=adjust[bad_angle]
            target[bad_angle]=(.06*ar[w]-dot(adjust,cr[bad]))[bad_angle]
        grad=np.cross(np.roll(p,-1,axis=1)-np.roll(p,1,axis=1),normal[:,None])
        drift=grad-n[h]*dot(grad,n[h])[...,None]
        ratio=np.where(boundary[h],.015,1.)
        slip=(drift*ratio[...,None]+rim[h]*(dot(drift,rim[h])*weight[h])[:,:,None])
        scale=target/np.maximum(np.sum(grad*slip,axis=(1,2)),1.e-14)
        corr=slip*scale[:,None,None]
        unique,counts=np.unique(h,return_counts=True)
        wt=np.zeros(len(v))
        wt[unique]=1./np.maximum(1.,counts*.82)
        np.add.at(delta,h,corr*wt[h,None])
        local=np.any(wt[f]>0.,axis=1)
    # 极细的尖角不能无限侧移。保留局部减薄作为最后的保向保护。
    return delta*np.minimum(1.,.0065/np.maximum(np.linalg.norm(delta,axis=1),1.e-12))[:,None]

def inset_patch(vc,nc,f2,b2,dist):
    """在曲面的局部切平面上内收，玻璃和钣金开口采用同样的边界约束。"""
    from scipy.spatial import cKDTree
    m=len(vc)
    i,j=b2.T
    tangent=norm(vc[j]-vc[i]); inward=norm(np.cross(nc[i]+nc[j],tangent))
    # 两边单位向量的角平分线；尖角限制过长的斜接。
    s=np.zeros_like(vc); dv=np.zeros(m);wt=np.zeros(m)
    for h in (i,j):
        np.add.at(s,h,inward);np.add.at(dv,h,dist);np.add.at(wt,h,1)
    v=np.unique(i);s=norm(s-nc*(s*nc).sum(1)[:,None])
    dot=np.zeros(m)
    for h in (i,j):np.add.at(dot,h,(inward*s[h]).sum(1))
    delta=s*(dv/np.maximum(.72*wt+1e-12,dot))[:,None]
    # 近边 18 mm 内稀疏谐和延拓，远处的姿态和锚点不动。
    d=cKDTree(vc[v]).query(vc,distance_upper_bound=.018)[0]
    move=(wt==0)&np.isfinite(d)
    edges=np.r_[f2[:,[0,1]],f2[:,[1,2]],f2[:,[2,0]]]; edges=np.r_[edges,edges[:,::-1]]
    lengths=np.linalg.norm(vc[edges[:,0]]-vc[edges[:,1]],axis=1)
    weights=1/np.maximum(lengths,.0002)**1.5
    adj=coo_matrix((weights,tuple(edges.T)),(m,m)).tocsr()[move]
    tot=np.asarray(adj.sum(1)).ravel()[:,None]
    for _ in range(15):
        step=(adj@delta)/np.maximum(tot,1.)
        delta[move]=step-nc[move]*(step*nc[move]).sum(1)[:,None]
    delta=settle_inset(vc,nc,f2,b2,delta,s)
    skin=safe_shift(vc,nc,f2,delta)
    return skin,s

def inset_shell(V,N,F,name,detail,k=None):
    """用共边确定间隙方向，两边按同一物理尺度退让。
    近边邻域跟随移动以守住小三角的绕序。每件返回压边点、内向单位切向、边界和目标值。
    """
    from scipy.spatial import cKDTree
    a,b,e=pairs(V,F)
    across=name[a]!=name[b]
    a,b,e=a[across],b[across],e[across]
    sided=np.r_[e,e[:,::-1]]
    l=np.r_[name[a],name[b]]; r=np.r_[name[b],name[a]]
    gap=np.full(len(l),detail[-3]*.001)
    for part,value in [('Door',detail[-2]),('Bumper',detail[-1]),('Skirt',detail[-1]),('FuelDoor',2.8)]:
        gap[np.char.startswith(l,part)|np.char.startswith(r,part)]=value*.001
    optical=['LampF','LampR','TailgateLamp','Reflector']
    fixed=['Glass','Floor']
    sep=gap*.5
    sep[np.isin(r,fixed)]=.0015
    sep[r=='Glass']=.0022
    # 跨越尾门和固定翼板的组合灯仍有两个壳体。灯罩两侧都要退让，给包边留出余量。
    sep[np.isin(r,optical)]=.0019
    sep[np.isin(l,optical)]=.0015
    sep[np.isin(r,optical)&np.isin(l,optical)]=.0024
    sep[(l=='PopUp')|(r=='PopUp')]={'fd3s':.0029,'ae86':.0025}.get(k,.0021)
    if k=='p406':
        # 组合尾灯在行李厢下角斜接。为两侧密封条在三缝顶点多预留一段退距。
        meeting=np.isin(l,['LampR','TailgateLamp'])&np.isin(r,['LampR','TailgateLamp'])
        if meeting.any():
            u=np.unique(sided[meeting])
            d=cKDTree(V[u]).query(V[sided].mean(1))[0]
            sep+=np.isin(l,['LampR','TailgateLamp'])*.00090*np.clip(1.-d/.021,0.,1.)
    sep[np.isin(l,fixed)]=0
    code=sided[:,0].astype(np.int64)*len(V)+sided[:,1]
    sort=np.argsort(code)
    out={}
    for part in np.unique(name):
        f=F[name==part]; bnd=boundary(f,len(V))
        if part in fixed or not len(bnd):continue
        codes=bnd[:,0].astype(np.int64)*len(V)+bnd[:,1]
        idx=sort[np.minimum(np.searchsorted(code[sort],codes),len(sort)-1)]
        # 开放轮拱：保留原半径，只有折边，无第二块板件。
        dist=np.where(code[idx]==codes,sep[idx],0.)+(0. if part in optical else EDGE_RADIUS)
        ids,f2=np.unique(f,return_inverse=True); f2=f2.reshape(-1,3)
        skin,s=inset_patch(V[ids],N[ids],f2,np.searchsorted(ids,bnd),dist)
        out[part]=(ids,skin,s,bnd,dist,V[ids])
    return out

def strip(emit,part,mat,edge,p0,p1,n0,n1,col=(1,1,1,1),rev=False):
    a,b=edge.T
    q=len(p0)
    f=np.r_[np.c_[b,a,a+q],np.c_[b,a+q,b+q]]
    if rev:f=f[:,::-1]
    p=np.vstack((p0,p1)); nn=np.vstack((n0,n1))
    # 单个尖角的截面有可能退化，禁止向 glTF 写入零面积面。
    cross=np.cross(p[f[:,1]]-p[f[:,0]],p[f[:,2]]-p[f[:,0]])
    f=f[np.linalg.norm(cross,axis=1)>2e-11]
    emit(part,mat,p,nn,np.zeros((len(p),2)),f,col)

def edgebasis(V,N,e):
    """有向边的局部正交基。"""
    v,inv=np.unique(e,return_inverse=True)
    b=inv.reshape(-1,2)
    p,n=V[v],N[v]
    s=np.zeros_like(p)
    inward=norm(np.cross(n[b].mean(1),p[b[:,1]]-p[b[:,0]]))
    for q in b.T:np.add.at(s,q,inward)
    s=norm(s-n*(s*n).sum(1)[:,None])
    return b,p,n,s

def recess_walls(emit,part,V,N,f,depth,inner=None):
    e=boundary(f,len(V))
    if not len(e):return
    b,p,n,s=edgebasis(V,N,e)
    right=inner if inner is not None else p-n*depth
    strip(emit,part,'CarBlack',b,p,right,s,s,rev=True)

EDGE_RADIUS=.00078
def stationary_contacts(c,V,F,owners):
    """将止口限制在白车身固定接触处。随动的窗、灯和翻罩开口不能在空气中留下环。"""
    a,b,e=pairs(V,F)
    static=np.isin(owners,['Body','FenderL','FenderR','SkirtL','SkirtR','BumperF','BumperR','Floor'])
    sel=(static[a]^static[b])&(owners[a]!='PopUp')&(owners[b]!='PopUp')
    # 灯壳和灯口胶圈在盖板两端接替固定止口。按实际灯口共边收尾，
    # 给往两侧各展开 9 mm 的返边再留 5 mm 装配空间，保留机盖本体侧壁。
    if c.k in ('e46gtr','r34','r35','p406','evo9','supra','santana'):
        from scipy.spatial import cKDTree
        lamp=np.unique(F[owners=='LampF'])
        edges=np.flatnonzero(sel&((owners[a]=='Hood')|(owners[b]=='Hood')))
        if len(lamp) and len(edges):
            clear=cKDTree(V[lamp]).query(V[e[edges]])[0].min(1)
            sel[edges[clear<.014]]=False
    # 随盖灯壳与钣金交接的短段由灯座封闭，止口需避开灯座的回转位置。
    if c.k in ('e46gtr','p406','v60'):
        from scipy.spatial import cKDTree
        lamp=np.unique(F[owners=='TailgateLamp'])
        if len(lamp):
            clearance=cKDTree(V[lamp]).query(V[e].mean(1))[0]
            sel&=~((clearance<.035)&((owners[a]=='Trunk')|(owners[b]=='Trunk')))
    if c.k=='f40':
        # 翻罩前端沿保险杠上缘落座，跳灯及转向灯下方不能横穿一条固定止口。
        sel&=~((V[e,0].mean(1)>c.L-.440)&((owners[a]=='Hood')|(owners[b]=='Hood')))
    if c.k=='e46gtr':
        # 双肾格栅本身有深腔及安装边，止口只落在两翼。
        sel&=~((V[e,0].mean(1)>c.L-.420)&(np.abs(V[e,1].mean(1))<.37)&((owners[a]=='Hood')|(owners[b]=='Hood')))
    if c.k in ('ae86','golf2','santana'):
        span={'ae86':.335,'golf2':.71,'santana':.456}[c.k]
        sel&=~((V[e,0].mean(1)>c.L-.38)&(np.abs(V[e,1].mean(1))<span)&((owners[a]=='Hood')|(owners[b]=='Hood')))
    if c.k in ('evo9','p406'):
        # 上格栅固定于前围锁架，机盖前缘从其上方翻起，止口位于翼板一侧。
        sel&=~((V[e,0].mean(1)>c.L-.380)&(np.abs(V[e,1].mean(1))<.415)&((owners[a]=='Hood')|(owners[b]=='Hood')))
    if c.k=='e30m3':
        # 前翻机盖前端的旋转扫掠区由水箱上横梁承托，不能再横封一道固定返边。
        front=(V[e,0].mean(1)>c.L-.245)&((owners[a]=='Hood')|(owners[b]=='Hood'))
        sel&=~front
    i=e[sel]
    v=np.sort(i.astype(np.int64),1)
    return v[:,0]*len(V)+v[:,1]

def flange(emit,part,V,N,f,inset,depths=None,contacts=None,frameless=False):
    e=boundary(f,len(V))
    if not len(e):return
    b,p,n,s=edgebasis(V,N,e)
    if part=='Glass':
        # 玻璃体下沉 4 mm，外沿是包覆的橡胶压条，非色贴图。
        points=[(.0004,-.006),(.0005,-.0003),(.0024,.0008),(.005,.00025),(.007,-.0043),(.0065,-.008)]
        if frameless:
            points=[(.0004,-.0038),(.0005,-.00025),(.0018,.00048),(.0035,.00028),(.0044,-.0025),(.0043,-.0045)]
        rings=[move_ring(p,b,s*x+n*z) for x,z in points]
        for j,((x0,z0),(x1,z1)) in enumerate(zip(points,points[1:])):
            t=norm(s*(z0-z1)+n*(x1-x0))
            strip(emit,part,'CarPart',b,rings[j],rings[j+1],t,t,(.012,.015,.018,.38),rev=True)
        return
    lamp=part.startswith('Lamp') or part in ('TailgateLamp','Reflector')
    depth=.070 if part=='LampF' else .046 if lamp else .022 if part not in ('Floor','PopUp') else .007
    p0=p
    if inset is not None and not lamp:
        # 由平面法向转入板边内侧，物理间距在圆角最外圈量取。
        # 极短三缝交点的实际退距较小，卷边半径必须随之缩小，不能返回相邻零件内部。
        ids,skin,_,_,_,origin=inset
        idx=np.searchsorted(ids,np.unique(e))
        r=np.minimum(EDGE_RADIUS,.43*np.linalg.norm(skin[idx]-origin[idx],axis=1,keepdims=True))
        n0=n
        material='CarPart' if part.startswith(('Bumper','Skirt')) and emit.dark else 'CarBody'
        for t in (np.pi/4,np.pi/2):
            p1=move_ring(p,b,-r*(s*np.sin(t)+n*(1-np.cos(t))))
            n1=n*np.cos(t)-s*np.sin(t)
            strip(emit,part,material,b,p0,p1,n0,n1,(.022,.024,.026,.45) if material=='CarPart' else (1,1,1,1))
            p0,n0=p1,n1
    side=s if lamp else -s
    wall=move_ring(p,b,-n*depth) if depths is None else depths[np.unique(e)]
    strip(emit,part,'CarBlack',b,p0,wall,side,side,rev=lamp)
    if inset is not None and (part.startswith('Door') or part.startswith('FuelDoor') or part in ('Trunk','Hood')):
        # 固定在车身的止口。只围住开口，不横封车门或机舱。
        if contacts is not None:
            q=np.sort(e.astype(np.int64),1)
            b=b[np.isin(q[:,0]*len(V)+q[:,1],contacts)]
            if not len(b):return
        a=move_ring(p,b,-n*(depth+.004))
        far=move_ring(a,b,s*.009)
        strip(emit,'Body','CarPart',b,move_ring(a,b,-s*.009),far,n,n,(.023,.025,.028,.53),rev=True)
        strip(emit,'Body','CarBlack',b,far,move_ring(far,b,-n*.011),s,s,rev=True)

def dress(c,emit,layout):
    """盖上百叶以同一裁剪参数放样，背后有下沉的腔底。"""
    from partlib import _loft
    for xc,yc,wx,wy,rot,rad,num in layout.vent_list:
        th=np.radians(rot);ct=np.cos(th);st=np.sin(th)
        for sign in ([1,-1] if yc else [1]):
            u=np.linspace(-wx,wx,num+2)[1:-1]
            dy=np.linspace(-wy-1,wy+1,19)
            X,Y=np.meshgrid(u,dy,indexing='ij')
            if c.k in ('r35','f40'):
                Y*=.6-.40*(X/wx)
            x=(xc+X*ct-Y*st)*.001;y=(yc+X*st+Y*ct)*.001*sign
            from structure import level
            a=wx*.001/(num+1)
            dx,h=np.asarray([(-a*.80,-.014),(-a*.73,-.009),(a*.55,-.0018),(a*.76,-.002),(a*.73,-.005)]).T
            xp=x[:,:,None]+dx*ct
            yp=y[:,:,None]+sign*dx*st
            zp=level(c,xp,yp)+h
            for sections in np.stack([xp,yp,zp],axis=3):
                emit('Trunk' if xc<1500 else 'Hood',*_loft(sections,'CarPart',(.043,.046,.052,.34),.52))
