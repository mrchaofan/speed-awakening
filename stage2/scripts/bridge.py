"""斜拉桥单独建模（用户决定 105）：双塔双索面，H 形直塔，拉索从塔顶集中放射、锚在同侧桥面边缘。
build(线形, 规格) → (G, 拉索表, 有索区间)；只依赖线形数组，可脱离全城单独出图：.venv/bin/python stage2/scripts/bridge.py 线形.npz 输出.png
排布规则：同一索面内离塔越远的索在塔上锚得越高，因此互不交叉；塔柱竖直、梁上锚点与塔柱同一横向偏移，索面是竖直平面。单位米。"""
import sys,os,math; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from meshlib import G
# 塔位（站点号）、塔高（桥面以上）、每侧每面索数、首索离塔、索距、塔上锚点竖距
SPEC={52:dict(tw=(76,151),H=78.,n=4,first=24.,step=24.,dz=2.2),
      53:dict(tw=(52,92),H=44.,n=4,first=15.,step=12.5,dz=1.7)}
OFF=2.6
# 塔、梁用浅色抹灰贴图：Concrete 是长青苔的旧挡墙贴图，放到塔上像砌石；只有水里的承台用它
RED=(.80,.24,.16,.5); CON=(.80,.79,.76,1); STEEL=(.30,.31,.33,.5)
def loft(g,mat,R,col,caps=True):
    """凸截面环列放样（每环同点数），面一律朝外；平面着色"""
    R=np.asarray(R,float); m,n=R.shape[:2]
    for a,b in zip(R,R[1:]):
        c=(a.mean(0)+b.mean(0))/2
        for i in range(n):
            j=(i+1)%n; q=[a[i],a[j],b[j],b[i]]; nn=np.cross(q[2]-q[0],q[3]-q[1])
            g.quad(mat,*(q if nn@(np.mean(q,0)-c)>0 else q[::-1]),col=col)
    if caps:
        for r,d in((R[0],R[0].mean(0)-R[1].mean(0)),(R[-1],R[-1].mean(0)-R[-2].mean(0))):
            f=np.array([[0,i,i+1] for i in range(1,n-1)]); k=np.cross(r[1]-r[0],r[2]-r[0])@d>0; g.add(mat,r,f if k else f[:,::-1],None,col)
def build(rid,P,Z,W,T,Nl,ds,ground,wl):
    S=SPEC[rid]; g=G(); L=[]; N=len(P); at=lambda A,q:np.array([np.interp(q,np.arange(N),A[:,k]) for k in range(A.shape[1])]); zz=lambda q:float(np.interp(q,np.arange(N),Z)); lo,hi=N,0
    for k in S["tw"]:
        c,t,o,z,h=P[k],T[k],Nl[k],float(Z[k]),W[k]/2+OFF; yaw=math.atan2(t[1],t[0]); H=S["H"]; bz=min(float(ground[k]),wl)-3.
        def ring(cc,zc,a,b,e=.3): return np.array([[*(cc+t*x+o*y),zc] for x,y in((a-e,-b),(a,-b+e),(a,b-e),(a-e,b),(-a+e,b),(-a,b-e),(-a,-b+e),(-a+e,-b))])
        for s in(1,-1):
            cc=c+o*s*h                                               # 塔柱：八边形截面，下粗上细，塔顶收口
            loft(g,"Plaster",[ring(cc,bz,2.9,1.75),ring(cc,z-6,2.3,1.35),ring(cc,z+4,2.1,1.2),ring(cc,z+H-S["n"]*S["dz"]-4,1.7,1.1),ring(cc,z+H,1.7,1.1),ring(cc,z+H+1.2,1.2,.7)],CON)
            g.box("Glow",(*cc,z+H+1.5),(.7,.7,.6),(1,.22,.16,1),yaw=yaw)
        for zc,dh,w in((z-4.8,2.8,3.4),(z+H-S["n"]*S["dz"]-3.4,2.8,2.4)): g.box("Plaster",(*c,zc),(w,2*h-1.8,dh),CON,yaw=yaw)   # 下横梁托住主梁，上横梁在锚固区下沿
        top=max(wl+1.6,float(ground[k])+.6); g.box("Concrete",(*c,(bz+top)/2),(10.,2*h+6.,top-bz),CON,yaw=yaw,skip=("b",))       # 承台
        for e in(1,-1):
            for i in range(S["n"]):
                q=k+e*(S["first"]+i*S["step"])/ds; assert 0<q<N-1
                lo,hi=min(lo,q),max(hi,q); pc,tq,oq,zq=at(P,q),at(T,q),at(Nl,q),zz(q); oq/=np.hypot(*oq); yq=math.atan2(tq[1],tq[0]); hq=float(np.interp(q,np.arange(N),W))/2+OFF; za=z+H-1.6-(S["n"]-1-i)*S["dz"]
                for s in(1,-1):
                    a=np.array([*(c+o*s*h+t*e*1.5),za]); b=np.array([*(pc+oq*s*hq),zq-.25]); l=float(np.linalg.norm(b-a)); u=(b-a)/l; r=float(np.clip(.13+.05*(l-40)/80,.13,.18))     # φ26～36 cm（真实大跨斜拉索 PE 护套的上限）
                    g.tube("Metal",a,b,r,n=8,col=RED,cap=False); L.append((rid,k,e,s,i,a,b,r))
                    g.tube("Paint",b,b-u*2.4,r*1.7,n=8,col=STEEL); g.tube("Paint",a,a+u*1.6,r*1.7,n=8,col=STEEL)             # 梁端、塔端套筒
                    g.box("Plaster",(*(pc+oq*s*(hq-1.2)),zq-.75),(1.3,3.1,.8),CON,yaw=yq)                                  # 梁侧锚块（挑出护栏外）
    i0,i1=int(lo)-2,int(hi)+3; Q=np.arange(i0,i1+1,2); Q=Q if Q[-1]==i1 else np.r_[Q,i1]                                       # 有索段的箱梁：底板窄、腹板内收
    loft(g,"Plaster",[[[*(P[q]+Nl[q]*y),Z[q]+v] for y,v in((5.5,-1.15),(3.4,-3.3),(-3.4,-3.3),(-5.5,-1.15))] for q in Q],CON)
    return g,L,(i0,i1)
def check(P,Z,W,Nl,L):
    """同索面交叉数、索侵入行车净空（桥面以上 5.5 m 内、路缘以内）的点数、最短索根数"""
    cr=0; bad=0
    for x in range(len(L)):
        for y in range(x):
            A,B=L[x],L[y]
            if A[:4]!=B[:4]: continue
            f=lambda M:(np.hypot(*(M[6]-M[5])[:2]),M[5][2],M[6][2]); (d1,p1,q1),(d2,p2,q2)=f(A),f(B); u=np.linspace(0,min(d1,d2),200); h=(p1+(q1-p1)*u/d1)-(p2+(q2-p2)*u/d2); cr+=int((h.max()>1e-6) and (h.min()<-1e-6))
    for *_,a,b,r in L:
        X=a+(b-a)*np.linspace(0,1,400)[:,None]; d=np.hypot(*(X[:,None,:2]-P[None]).transpose(2,0,1)); j=d.argmin(1); lat=np.abs(((X[:,:2]-P[j])*Nl[j]).sum(1)); bad+=int(((X[:,2]-Z[j]<5.5)&(X[:,2]>Z[j]-.1)&(lat-r<W[j]/2+.35)).sum())
    return cr,bad
if __name__=="__main__":
    from PIL import Image,ImageDraw
    D=np.load(sys.argv[1]); LG=np.array([.35,-.5,.79]); ims=[]
    def draw(gs,cam,look,fov,wh=(1600,700)):
        cam,look=np.array(cam,float),np.array(look,float); f=look-cam; f/=np.linalg.norm(f); r=np.cross(f,[0,0,1]); r/=np.linalg.norm(r); up=np.cross(r,f); k=wh[0]/2/math.tan(math.radians(fov/2)); im=Image.new("RGB",(wh[0]*2,wh[1]*2),(176,200,220)); dr=ImageDraw.Draw(im); Tt=[]
        for g in gs:
            for m,Ls in g.d.items():
                for V,_,_,C,F in Ls:
                    X=V[F]; n=np.cross(X[:,1]-X[:,0],X[:,2]-X[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; v=((cam-X.mean(1))*n).sum(1)>0
                    for x,nn,c in zip(X[v],n[v],C[F[:,0]][v]): Tt.append((np.linalg.norm(x.mean(0)-cam),x,(c[:3]*(.55+.45*max(nn@LG,0))*255).astype(int)))
        for _,x,c in sorted(Tt,key=lambda t:-t[0]):
            q=x-cam; d=q@f
            if d.min()>1: dr.polygon([(wh[0]+2*k*a/b,wh[1]-2*k*e/b) for a,e,b in zip(q@r,q@up,d)],fill=tuple(c))
        return im.resize(wh,Image.LANCZOS)
    for rid in SPEC:
        P,Z,W,gr=[D[f"{n}{rid}"] for n in("P","Z","W","g")]; T=np.gradient(P,axis=0); T/=np.hypot(*T.T)[:,None]; Nl=np.c_[-T[:,1],T[:,0]]; g,L,R=build(rid,P,Z,W,T,Nl,3.,gr,float(D["wl"])); print(rid,"索",len(L),"长",min(np.linalg.norm(l[6]-l[5]) for l in L).round(1),max(np.linalg.norm(l[6]-l[5]) for l in L).round(1),"有索区间",R,"三角",g.tris(),"同面交叉/侵入净空",check(P,Z,W,Nl,L))
        road=G(); road.strip("Asphalt",np.c_[P+Nl*6,Z],np.c_[P-Nl*6,Z],(.3,.3,.3,1),flip=True)
        for s in(1,-1): A=np.c_[P+Nl*s*6.4,Z+.6]; road.strip("Plaster",A,A-[0,0,1.8],(.75,.72,.65,1),flip=s<0)
        k=sum(SPEC[rid]["tw"])//2; c=P[k]; s_=1 if rid==52 else -1; ims.append(draw([g,road],(*(c+Nl[k]*s_*330),Z[k]+25),(*c,Z[k]+20),70 if rid==52 else 48))
        if rid==52: ims.append(draw([g,road],(-95,-20,76.5),(-425,475,75),55,(1600,900)))
        ims.append(draw([g,road],(*P[SPEC[rid]["tw"][0]-30],Z[SPEC[rid]["tw"][0]-30]+3),(*P[SPEC[rid]["tw"][0]],Z[SPEC[rid]["tw"][0]]+16),75))
    o=Image.new("RGB",(1600,sum(i.size[1] for i in ims))); y=0
    for i in ims: o.paste(i,(0,y)); y+=i.size[1]
    o.save(sys.argv[2])
