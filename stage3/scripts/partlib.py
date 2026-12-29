"""通用改装件：尾翼、前铲、侧裙、扩散器、排气等。车坐标系（x 车尾 0→车头，y 左，z 上）。"""
import numpy as np; from wheels import flat,lathe
CF=(.03,.03,.033,.28); AL=(.5,.51,.52,.3)
def _ext(P,y0,y1,mat,col,metal=0.):
    """xz 平面多边形（逆时针）沿 y 拉伸"""
    P=np.asarray(P,float); n=len(P); A=np.c_[P[:,0],np.full(n,y0),P[:,1]]; B=np.c_[P[:,0],np.full(n,y1),P[:,1]]; V=np.vstack([A,B]); i=np.arange(n); j=(i+1)%n; F=np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]); c=len(V); V=np.vstack([V,A.mean(0),B.mean(0)]); F=np.vstack([F,np.c_[np.full(n,c),j,i],np.c_[np.full(n,c+1),n+i,n+j]])
    v,nn,f=flat(V,F); vol=np.einsum("ij,ij->i",v[f[:,0]]-v.mean(0),np.cross(v[f[:,1]]-v.mean(0),v[f[:,2]]-v.mean(0))).sum()
    if vol<0: f=f[:,::-1]; nn=-nn
    return (mat,v,nn,np.tile([metal,0],(len(v),1)),f,np.tile(col,(len(v),1)))
def foil(ch,th=.12,camber=.09,n=18):
    t=(1-np.cos(np.linspace(0,np.pi,n)))/2; y=5*th*(.2969*np.sqrt(t)-.126*t-.3516*t**2+.2843*t**3-.1036*t**4); m=-camber*4*t*(1-t); return np.vstack([np.c_[t,m+y],np.c_[t[::-1][1:-1],(m-y)[::-1][1:-1]]])*ch
def gtwing(span=1.6,chord=.28,z=1.25,x=.2,deck=lambda x,y:.9,mat="CarBody",aoa=8,post=.42,flap=True):
    """x 为翼中心；前缘朝车头。带襟翼、端板、铝支架"""
    out=[]; a=np.radians(aoa); H=span/2; Y=np.linspace(-H,H,25)
    def wing(ch,dx,dz,a):
        Q=foil(ch); Q=np.c_[ch/2-Q[:,0],Q[:,1]]; Q=np.c_[Q[:,0]*np.cos(a)+Q[:,1]*np.sin(a),-Q[:,0]*np.sin(a)+Q[:,1]*np.cos(a)]; n=len(Q); S=np.array([np.c_[Q[:,0]+x+dx,np.full(n,y),Q[:,1]+z+dz+.02*(1-(2*y/span)**2)] for y in Y]); V=S.reshape(-1,3); F=[]
        for i in range(len(Y)-1):
            for j in range(n): p=i*n+j; q=i*n+(j+1)%n; F+=[(p,q,q+n),(p,q+n,p+n)]
        F=np.array(F); t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); N=np.zeros_like(V); [np.add.at(N,F[:,k],fn) for k in range(3)]; N/=np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]
        if (N[:,2]*(V[:,2]-np.repeat(S.mean(1)[:,2],n))).sum()<0: N=-N; F=F[:,::-1]
        out.append((mat,V,N,np.tile([.2,0],(len(V),1)),F,np.tile(CF,(len(V),1))))
    wing(chord,0,0,a)
    if flap: wing(chord*.32,-chord*.60,.035,a+np.radians(22))
    e=chord*.62; ep=[(x+e*.95,z-.09),(x+e*1.0,z-.02),(x+e*.80,z+.05),(x-e*1.15,z+.10),(x-e*1.35,z+.09),(x-e*1.35,z-.06),(x-e*.9,z-.10)][::-1]
    for s in(-1,1): out.append(_ext(ep,s*H-.004,s*H+.004,mat,CF,.2))
    if deck is None:return out
    for s in(-1,1):                                                         # 鹅颈下支架
        y=s*post; xb=x+.17; z0,z1=deck(xb+.07,y),deck(xb-.09,y); zz=lambda q:z1+(z0-z1)*(q+.09)/.16; out.append(_ext([(xb+.05,zz(.05)-.004),(xb-.07,zz(-.07)-.004),(x-.05,z-.02),(x+.03,z-.015)],y-.005,y+.005,"CarPart",AL,1.)); out.append(_ext([(xb+.07,z0-.012),(xb+.07,z0+.005),(xb-.09,z1+.005),(xb-.09,z1-.012)],y-.022,y+.022,"CarPart",AL,1.))
    return out
def tube(a,b,r,col,mat="CarPart",n=12,metal=.8):
    a,b=np.array(a,float),np.array(b,float); d=(b-a)/np.linalg.norm(b-a); u=np.cross(d,[0,0,1] if abs(d[2])<.9 else [1,0,0]); u/=np.linalg.norm(u); w=np.cross(d,u); t=np.linspace(0,2*np.pi,n+1); R=np.outer(np.cos(t),u)+np.outer(np.sin(t),w); V=np.vstack([a+R*r,b+R*r]); i=np.arange(n); F=np.vstack([np.c_[i,i+1,n+2+i],np.c_[i,n+2+i,n+1+i]]); N=np.vstack([R,R]); q=V[F]; fn=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0]); F=F[:,::-1] if (fn*N[F].mean(1)).sum()<0 else F
    return (mat,V,N,np.tile([metal,0],(len(V),1)),F,np.tile(col,(len(V),1)))
def _loft(S,mat,col,metal=0.,closed=True):
    """S: [截面数, 点数, 3] 放样，平滑法线"""
    S=np.asarray(S,float); m,n=S.shape[:2]; V=S.reshape(-1,3); F=[]
    for i in range(m-1):
        for j in range(n if closed else n-1): p=i*n+j; q=i*n+(j+1)%n; F+=[(p,q,q+n),(p,q+n,p+n)]
    v,nn,f=flat(V,np.array(F)); c=np.repeat(np.repeat(S.mean(1),n,0)[np.array(F)].mean(1),3,0) if closed else None
    if closed and ((v-c)*nn).sum()<0: f=f[:,::-1]; nn=-nn
    return (mat,v,nn,np.tile([metal,0],(len(v),1)),f,np.tile(col,(len(v),1)))
from powertrain import engine
def variants(c,k,parts):
    """各车位的可换件：{零件名: [(材质,V,N,UV,F,col)]}"""
    from wing import racing
    from structure import level
    o={}
    # 安装脚必须落在真正的舱盖上。993 两脚落在散热格栅下缘的金属区。
    if k not in ('golf2','v60'):
        rear,fore,post,x0={
            'p993':(.245,.344,.326,.174),'f40':(.196,.405,.508,.166),
            'evo9':(.209,.392,.454,.172),'ae86':(.186,.281,.414,.145),
            'fd3s':(.236,.403,.454,.206),'supra':(.233,.409,.463,.195),
            'nsx':(.248,.416,.430,.201),
        }.get(k,(.271,.460,.402,.219))
        zt=max(level(c,rear,post),level(c,fore,post))
        z=max(zt+.302,1.074)
        o['Spoiler_gt']=racing(c,x0,z,post,min(c.W-.16,1.62),rear,fore)
        from wing import duck
        o['Spoiler_duck']=list(duck(c,rear,fore,post))
    else:
        # 旅行车顶翼在升降门顶缘，Golf 的附加翼装在车顶末端。
        at=.653 if k=='golf2' else .475
        o['Spoiler_gt']=racing(c,at-.22,c.H+.192,.337,1.34,at-.058,at+.061)
    from aero_kit import kit
    o.update(kit(c,parts))
    o["Engine"]=engine(c,k)
    return o

def pad(c,x,z,w,h,out,e=5.,sink=.004,n=(28,14)):
    """贴着车身侧面的凸块：超椭圆轮廓，中间平、四周圆角落到表面以下。→ (V,N,F)，左侧"""
    a=np.linspace(0,2*np.pi,(33 if max(w,h)>.03 else 13))[:-1]; R=np.r_[0,.6,.80,.90,.96,1.]; pr=np.r_[1,1,1,.95,.72,0.]; ct,st=np.cos(a),np.sin(a); k=(np.abs(ct)**e+np.abs(st)**e)**(-1/e); U=(R[:,None]*k*ct*w/2).ravel(); W=(R[:,None]*k*st*h/2).ravel(); d=(pr[:,None]*(out+sink)-sink+0*k).ravel()
    X,Z=x+U,z+W; Y=np.linspace(c.W/2+.08,.45,260); v=np.array([c.f(X,np.full(len(X),y),Z) for y in Y]); i=np.maximum((v<0).argmax(0),1); r=np.arange(len(X)); f0,f1=v[i-1,r],v[i,r]; y=Y[i-1]+(Y[i]-Y[i-1])*f0/(f0-f1)
    V=np.c_[X,y+d,Z]; m=len(a); q=np.arange(m); o=(q+1)%m; F=np.vstack([np.vstack([np.c_[j*m+q,j*m+o,(j+1)*m+o],np.c_[j*m+q,(j+1)*m+o,(j+1)*m+q]]) for j in range(len(R)-1)]); fn=np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]]); F=F[:,::-1] if fn[:,1].sum()<0 else F; fn=fn*np.sign(fn[:,1].sum()); N=np.zeros_like(V); [np.add.at(N,F[:,j],fn) for j in range(3)]; N[:m]=[0,1,0]; N/=np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]; F=F[np.linalg.norm(fn,axis=1)>1e-11]; return V,N,F
def handles(c,k):
    """外拉手与锁芯：贴着车身曲面的参数化实体，两侧镜像"""
    import lampdef; from atlas import P,OX; H,K,st,cl=lampdef.HANDLE.get(k,([],[],"bar","k")); o=[]; BK=(.024,.024,.026,.42); PA=(1,1,1,1); MT=(.42,.43,.45,.3)
    def add(x,q,col,metal=0.,mt="CarPart"):
        V,N,F=q
        for s in(1,-1): o.append((x,mt,V*[1,s,1],N*[1,s,1],np.tile([metal,0.],(len(V),1)),F if s>0 else F[:,::-1],col))
    G=dict(k=(BK,0.,"CarPart"),b=(PA,0.,"CarBody"),m=(MT,1.,"CarPart"))[cl]
    for x0,x1,y0,y1 in H:
        x=((x0+x1)/2-OX)/P; z=(900-(y0+y1)/2)/P; w,h=(x1-x0)/P,(y1-y0)/P
        if st=="bar": add(x,pad(c,x,z,w*.46,h*1.75,.0016,3.),(.03,.03,.032,.5)); add(x,pad(c,x,z,w,h,.012,4.),*G); add(x,pad(c,x+w*.05,z,w*.80,h*.86,.027,5.),*G)      # 握槽底、座、横杆
        elif st=="flap": add(x,pad(c,x,z,w,h,.0025,2.6),*G); add(x,pad(c,x+w*.04,z-h*.10,w*.74,h*.56,.0032,3.),(.02,.02,.021,.6)); add(x,pad(c,x+w*.04,z+h*.13,w*.76,h*.40,.011,5.),*G)
        else: add(x,pad(c,x,z,w*1.05,h*1.12,.0015,6.),(.02,.02,.021,.5)); add(x,pad(c,x,z,w,h,.004,6.),*G)
    q=.0275 if st=="bar" and H else .004
    for u,y,r in K: x=(u-OX)/P; z=(900-y)/P; q=.0135 if H and st=="bar" else .004; add(x,pad(c,x,z,2*r/P,2*r/P,q,2.),(.55,.55,.56,.25),1.); add(x,pad(c,x,z,.0035,min(.013,1.4*r/P),q+.0012,4.),(.01,.01,.01,.6))
    return o
def fendervent(c,k):
    """E46 翼子板侧通风口：黑色底框＋五片横向叶片"""
    from atlas import P,OX; o=[]
    if k!="e46gtr": return o
    x0,x1,y0,y1=1828,1986,480,532; x=((x0+x1)/2-OX)/P; z=(900-(y0+y1)/2)/P; w,h=(x1-x0)/P,(y1-y0)/P; Q=[(pad(c,x,z,w,h,.0035,7.),(.03,.03,.032,.5)),(pad(c,x,z,w*.95,h*.86,.0042,7.),(.006,.006,.007,.8))]+[(pad(c,x+.004*(2-i),z+h*(i-2)*.165,w*.93,h*.085,.0085,8.),(.03,.03,.032,.45)) for i in range(5)]
    for (V,N,F),col in Q:
        for s in(1,-1): o.append((V*[1,s,1],N*[1,s,1],F if s>0 else F[:,::-1],col))
    return o
def rivets(c,k):
    """宽体轮眉的沉头紧固件。相对于轮口真实半径布置，不再沿旧投影图排钉。"""
    if k!='e46gtr':return
    import arches
    from trim_design import side
    from shell import grad
    from coach_shapes import can
    for ax,(wx,r) in enumerate(zip(c.wx,c.R)):
        radius=arches.radius(c,ax)+.033
        phi=np.linspace(.614,np.pi-.07,11) if ax else np.linspace(.06,np.pi-.816,11)
        x=wx+radius*np.cos(phi)
        z=r+radius*np.sin(phi)
        p=np.c_[x,side(c,x,z),z]
        normals=grad(c.f,p)[1]
        for centre,direction in zip(p,normals):
            _,v,n,_,f,_=can(centre,direction,[(-.002,.006),(.0011,.007),(.0025,.0049)],
                               n=10,cap=True)
            for sign in (1,-1):yield v*[1,sign,1],n*[1,sign,1],f if sign>0 else f[:,::-1]

def padtop(c,x,y,w,h,out,e=6.,sink=.004):
    """pad 的顶面版本：沿 z 贴着车身上表面"""
    class S: W=2*c.H
    S.f=staticmethod(lambda X,Y,Z:c.f(X,Z,Y)); V,N,F=pad(S,x,y,w,h,out,e,sink); V,N=V[:,[0,2,1]],N[:,[0,2,1]]; return V,N,F[:,::-1]
def nsxvent(c):
    """NSX 发动机盖两侧通风口：黑色底板＋横向叶片"""
    o=[]
    for y0,y1 in((.115,.495),(-.495,-.115)):
        y=(y0+y1)/2; x=.845; w=.185; V,N,F=padtop(c,x,y,w,y1-y0,.0015,10.); o.append(("CarPart",V,N,np.zeros((len(V),2)),F,(.012,.012,.013,.7)))
        for i in range(6): V,N,F=padtop(c,x-w/2+w*(i+.5)/6,y,.013,(y1-y0)*.95,.008,8.); o.append(("CarPart",V,N,np.zeros((len(V),2)),F,(.022,.022,.024,.5)))
        for q in(-.06,.06): V,N,F=padtop(c,x,y+q,w*.96,.010,.0085,8.); o.append(("CarBody",V,N,np.zeros((len(V),2)),F,(1,1,1,1)))
    return o
