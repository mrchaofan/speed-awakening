"""网格搭建与 SAM1 二进制输出。米制右手系 x东 y北 z上；构件局部系：x 沿墙、y 朝外、z 上。写出时转 UE 厘米左手系。
顶点色 rgb=颜色；a=1 时该面接受楼体染色（实例自定义数据），a<1 时为粗糙度提示。"""
import numpy as np, struct
MAT=["Asphalt","Concrete","Tile","Plaster","Ground","Paver","Paint","Metal","Glow","Window","Shop","Sign","Leaf1","Leaf2","Mural","Water","StationSign","Glass","Bark","Ped","CarPaint","Guide","Human","TrainGlass"]
def ears(P):
    """耳切法：简单多边形（可凹）→ 三角形，只用原顶点，恰好铺满轮廓"""
    P=np.asarray(P,float)[:,:2]; x=lambda a,b,c:(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]); s_=np.sum(P[:,0]*np.roll(P[:,1],-1)-P[:,1]*np.roll(P[:,0],-1)); I=list(range(len(P)))[::1 if s_>0 else -1]; R=[]
    while len(I)>3:
        best=None
        for k in range(len(I)):
            i,j,l=I[k-1],I[k],I[(k+1)%len(I)]; a,b,c=P[i],P[j],P[l]; h=x(a,b,c)
            if h<=1e-9 or any(x(a,b,P[q])>=0 and x(b,c,P[q])>=0 and x(c,a,P[q])>=0 for q in I if q not in(i,j,l)): continue
            w=h/max(np.dot(b-a,b-a),np.dot(c-b,c-b),np.dot(a-c,a-c))       # 先切最饱满的
            if best is None or w>best[0]: best=(w,k,(a,b,c))
        if best is None:                                                # 只剩共线点：去掉最平的一个
            k=min(range(len(I)),key=lambda k:abs(x(P[I[k-1]],P[I[k]],P[I[(k+1)%len(I)]]))); I.pop(k); continue
        R.append(best[2]); I.pop(best[1])
    return R+[tuple(P[I])]
class G:
    def __init__(s): s.d={}
    def add(s,mat,V,F,uv=None,col=(1,1,1,1),N=None):
        V=np.asarray(V,float).reshape(-1,3); F=np.asarray(F,int).reshape(-1,3)
        if N is None:                                               # 平面着色：拆顶点
            uv=np.zeros((len(V),2)) if uv is None else np.asarray(uv,float); col=np.broadcast_to(np.asarray(col,float),(len(V),4))
            i=F.ravel(); V,uv,col=V[i],uv[i],col[i]; t=V.reshape(-1,3,3); n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-12)[:,None]; N=np.repeat(n,3,0); F=np.arange(len(V)).reshape(-1,3)
        else: uv=np.zeros((len(V),2)) if uv is None else np.asarray(uv,float); col=np.broadcast_to(np.asarray(col,float),(len(V),4))
        s.d.setdefault(mat,[]).append((V,np.asarray(N,float),uv,np.array(col),F)); return s
    def quad(s,mat,a,b,c,d,col=(1,1,1,1),uv=((0,1),(1,1),(1,0),(0,0))): return s.add(mat,[a,b,c,d],[[0,1,2],[0,2,3]],uv,col)
    def box(s,mat,c,z,col=(1,1,1,1),yaw=0,skip=()):
        x,y,h=np.array(z)/2.; P=np.array([[i,j,k] for k in(-h,h) for i,j in((-x,-y),(x,-y),(x,y),(-x,y))]); ca,sa=np.cos(yaw),np.sin(yaw); P=np.c_[P[:,0]*ca-P[:,1]*sa,P[:,0]*sa+P[:,1]*ca,P[:,2]]+c
        Q={"b":(3,2,1,0),"t":(4,5,6,7),"-y":(0,1,5,4),"+x":(1,2,6,5),"+y":(2,3,7,6),"-x":(3,0,4,7)}
        for k,q in Q.items():
            if k not in skip: s.quad(mat,*P[list(q)],col=col)
        return s
    def signbox(s,mat,c,z,signs,col=(1,1,1,1),axis="y"):
        """带画面的盒子：画面就是盒面本身的一块，四周接同一平面的边框，不另贴薄片。signs 每项 (朝向±1, u0,u1, z0,z1, 材质, uv四角, 颜色)，u 沿墙的绝对坐标"""
        a,b=(0,1) if axis=="y" else (1,0); hu,hd,hz=z[a]/2,z[b]/2,z[2]/2; U0,U1,Z0,Z1=c[a]-hu,c[a]+hu,c[2]-hz,c[2]+hz; s.box(mat,c,z,col,skip=[("+" if q[0]>0 else "-")+axis for q in signs])
        for sg,u0,u1,z0,z1,m,uv,sc in signs:
            d=c[b]+sg*hd; r=(sg>0)==(axis=="y"); P=lambda u,h:(u,d,h) if axis=="y" else (d,u,h)
            for x0,x1,h0,h1,t in((u0,u1,z0,z1,0),(U0,U1,Z0,z0,1),(U0,U1,z1,Z1,1),(U0,u0,z0,z1,1),(u1,U1,z0,z1,1)):
                if x1-x0<1e-6 or h1-h0<1e-6: continue
                i,j=(x1,x0) if r else (x0,x1); s.quad(mat if t else m,P(i,h0),P(j,h0),P(j,h1),P(i,h1),col if t else sc,**({} if t or uv is None else dict(uv=uv)))
        return s
    def tube(s,mat,p,q,r0,r1=None,n=8,col=(1,1,1,1),cap=True):
        p,q=np.array(p,float),np.array(q,float); r1=r0 if r1 is None else r1; d=(q-p)/np.linalg.norm(q-p); a=np.cross(d,[0,0,1] if abs(d[2])<.9 else [1,0,0]); a/=np.linalg.norm(a); b=np.cross(d,a); t=np.arange(n)*2*np.pi/n; R=np.outer(np.cos(t),a)+np.outer(np.sin(t),b)
        V=np.vstack([p+R*r0,q+R*r1]); i=np.arange(n); j=(i+1)%n; F=np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]); s.add(mat,V,F,None,col,N=np.vstack([R,R]))
        if cap==2:                                                  # 省面封口：不加中心点
            k=np.arange(1,n-1); o=0*k; s.add(mat,q+R*r1,np.c_[o,k,k+1],None,col); return s.add(mat,p+R*r0,np.c_[o,k+1,k],None,col)
        if cap in(True,"q"): s.add(mat,np.vstack([q+R*r1,q]),np.c_[i,j,np.full(n,n)],None,col)
        if cap in(True,"p"): s.add(mat,np.vstack([p+R*r0,p]),np.c_[j,i,np.full(n,n)],None,col)
        return s
    def strip(s,mat,A,B,col=(1,1,1,1),closed=False,uvs=None,flip=False,smooth=False):
        """A、B 两条 Nx3 折线间的面；默认正面朝 cross(B-A 方向, 前进方向) 的反向，flip 翻面"""
        n=len(A); i=np.arange(n if closed else n-1); j=(i+1)%n; F=np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]); F=F[:,::-1] if flip else F; V=np.vstack([A,B])
        if not smooth: return s.add(mat,V,F,uvs,col)
        t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); N=np.zeros_like(V); [np.add.at(N,F[:,k],fn) for k in range(3)]; return s.add(mat,V,F,uvs,col,N=N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None])
    def poly(s,mat,P,z,col=(1,1,1,1),up=True):
        import shapely, shapely.geometry as sg
        T=shapely.constrained_delaunay_triangles(sg.Polygon(P)) if hasattr(shapely,"constrained_delaunay_triangles") else None
        if T is None:
            pg=sg.Polygon(P).buffer(0); T=[t for t in shapely.delaunay_triangles(pg).geoms if pg.contains(t.representative_point())]
            if abs(sum(t.area for t in T)-pg.area)>1e-6*pg.area: T=[sg.Polygon(t) for t in ears(P)]      # 凹多边形：普通三角剖分会跨过凹角
        else: T=T.geoms
        for t in T:
            q=np.array(t.exterior.coords)[:3]; ccw=np.cross(q[1]-q[0],q[2]-q[0])>0; q=q if ccw==up else q[::-1]; s.add(mat,np.c_[q,np.full(3,z)],[[0,1,2]],None,col)
        return s
    def tris(s): return sum(len(x[4]) for v in s.d.values() for x in v)
def write(path,M):
    """M: {名字:(G,碰撞0/1,Nanite0/1)}"""
    with open(path,"wb") as f:
        f.write(struct.pack("<4si",b"SAM1",len(M)))
        for k,(g,col,nan) in M.items():
            f.write(struct.pack("<48siii",k.encode(),col,nan,len(g.d)))
            for m,L in g.d.items():
                o=0; Fs=[]
                for x in L: Fs.append(x[4]+o); o+=len(x[0])
                V,N,U,C=[np.vstack([x[i] for x in L]) for i in range(4)]; F=np.vstack(Fs); f.write(struct.pack("<48sii",m.encode(),len(V),len(F)))
                f.write((V*[100,-100,100]).astype("<f4").tobytes()); f.write((N*[1,-1,1]).astype("<f4").tobytes()); f.write(U.astype("<f4").tobytes()); f.write((np.clip(C,0,1)*255).astype("u1").tobytes()); f.write(F.astype("<i4").tobytes())
def write_inst(path,I):
    """I: {名字: Nx11 [x,y,z(米),yaw,pitch(弧度),sx,sy,sz,r,g,b]}"""
    with open(path,"wb") as f:
        f.write(struct.pack("<4si",b"SAI1",len(I)))
        for k,A in I.items():
            A=np.asarray(A,float).reshape(-1,11).copy(); A[:,:3]*=[100,-100,100]; A[:,3]=-np.degrees(A[:,3]); A[:,4]=np.degrees(A[:,4]); f.write(struct.pack("<48si",k.encode(),len(A))); f.write(A.astype("<f4").tobytes())
