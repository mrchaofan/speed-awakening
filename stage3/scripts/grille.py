"""格栅、进气网、牌照：全部几何。区域取自图集标签（前/后视），条或网线贴着车身曲面、比外表面低 4 mm。"""
import numpy as np, scipy.ndimage as nd
from lamps import surfx,rr,rloft
P=580.; CX=3428
DK=(.022,.022,.024,.42); CH=(.62,.63,.64,.14)
def pattern(k,front,cy,cz,w,h):
    """返回 [(类型, 间距, 条宽)]：h 横条 v 竖条 m 斜网"""
    if not front: return [("m",.024,.0032)] if k=="f40" else [("h",.026,.006)]
    if k=="e46gtr": return [("v",.0165,.005)] if cz>.55 else [("m",.021,.003)]
    if k=="e30m3": return [("h",.021,.007)] if cz>.5 else [("m",.022,.003)]
    if k=="ae86": return [("h",.027,.007),("v",.125,.006)]
    if k=="santana": return [("h",.030,.010)] if cz>.5 else [("h",.030,.008),("v",.10,.006)]
    if k=="golf2": return [("h",.029,.009),("v",.13,.004)]
    if k in("r34","fd3s","f40"): return [("m",.022,.003)]
    if k=="supra": return [("m",.022,.003)]
    if k=="nsx": return [("h",.021,.006)] if abs(cy)>.35 else [("m",.024,.003)]
    if k=="evo9": return [("h",.0135,.0065)] if w>.55 and h>.12 and cz<.45 else [("m",.022,.003)]
    if k=="r35": return [("h",.024,.007)] if abs(cy)>.3 and w<.25 else [("m",.034,.0045)]
    if k=="p993": return [("h",.030,.006)]
    if k=="p406": return [("h",.028,.008)]
    return [("h",.028,.007)]
def lines(ty,s,y0,y1,z0,z1):
    if ty=="h": return [((y0,z),(y1,z)) for z in np.arange((z0+z1)/2-np.floor((z1-z0)/2/s)*s,z1,s)]
    if ty=="v": return [((y,z0),(y,z1)) for y in np.arange((y0+y1)/2-np.floor((y1-y0)/2/s)*s,y1,s)]
    o=[]; H=z1-z0; g=.62                                                     # 菱形网：斜率 g
    for sg in(1,-1):
        for a in np.arange(y0-H/g,y1+H/g,s*1.55): o.append(((a,z0),(a+sg*H/g,z1)))
    return o
def bars(c,mask,zoff,front,k,lamps=(),layout=None):
    """mask：行=图集 y 列=图集 x；输出 [(材质,V,N,UV,F,col)]"""
    if k=="p993" and not front: return []                                  # 发动机盖叶片另建
    out=[]; ylim=np.interp(c.L-.25 if front else .25,c.x,c.yW)-.03; l,n=nd.label(nd.binary_opening(mask,np.ones((5,5)))); sg=1 if front else -1; ax=lambda X:-(X-CX)/P
    for q,sl in enumerate(nd.find_objects(l),1):
        m=l==q; m=m[sl]
        if m.sum()<900: continue
        r0,c0=sl[0].start,sl[1].start; ya,yb=sorted((ax(c0),ax(sl[1].stop))); base=900 if front else 1900; za,zb=(base-sl[0].stop)/P-zoff,(base-r0)/P-zoff; me=nd.binary_erosion(np.pad(m,1),iterations=2)[1:-1,1:-1]; cy,cz=(ya+yb)/2,(za+zb)/2
        if not front and k!="f40" and yb-ya<.62 and zb-za>.075 and abs(cy)<.15 and za>.17: out+=plate(c,l==q,zoff,front); continue
        if k=="ae86" and not front: continue      # 车尾中间的小矩形是牌照位
        if not front and k=='e46gtr':continue
        for ti,(ty,s,wd) in enumerate(pattern(k,front,cy,cz,yb-ya,zb-za)):
            Q=[];ID_=[]; e=0
            for (a,b) in lines(ty,s,ya,yb,za,zb):
                a,b=np.array(a),np.array(b); L=np.linalg.norm(b-a); n_=max(int(L/.007),2); t=np.linspace(0,1,n_+1)[:,None]; p=a+(b-a)*t; j=((CX-p[:,0]*P)-c0).astype(int); i=((base-(p[:,1]+zoff)*P)-r0).astype(int); ok=(i>=0)&(j>=0)&(i<m.shape[0])&(j<m.shape[1]); ok[ok]=me[i[ok],j[ok]]
                for ly,lz,lr in lamps: ok&=np.hypot(np.abs(p[:,0])-ly,p[:,1]-lz)>lr
                if k=="e30m3" and front: ok&=~((np.abs(p[:,0])<.152)&(p[:,1]>.50))
                d=np.diff(np.r_[0,ok.astype(int),0]); 
                for u,v in zip(np.where(d==1)[0],np.where(d==-1)[0]):
                    if v-u>=3: Q.append(p[u:v]); 
            if not Q: continue
            A=np.vstack(Q); X=np.concatenate([surfx(c.f,A[i:i+4000,0],A[i:i+4000,1],c.L,front) for i in range(0,len(A),4000)]); o=0; VV=[];NN=[];FF=[];vo=0
            hit=(np.abs(c.f(X,A[:,0],A[:,1]))<.006)&(np.abs(A[:,0])<ylim)&((X>c.L-.75) if front else (X<.75)); Q2=[]      # 没命中车身的点（车底、轮廓外）不出条
            if layout is not None:
                # 图集中也有俯视可见的风道和机盖百叶，沿 X 射线会误撞到盖板。
                # 实际装网和母面开口共用安装高度、前后范围及法线条件。
                hit&=layout.port_limit(front,A[:,0],A[:,1])
                hit&=(X>c.L-.58) if front else (X<.46)
                from shell import grad
                for block in np.array_split(np.flatnonzero(hit),1+int(hit.sum())//4000):
                    if not len(block):continue
                    G=grad(c.f,np.c_[X[block],A[block]])[1]
                    hit[block]&=sg*G[:,0]>.36*np.linalg.norm(G,axis=1)
            for p in Q:
                x=X[o:o+len(p)]; h=hit[o:o+len(p)].copy(); o+=len(p); h[1:]&=np.abs(np.diff(x))<.05; d=np.diff(np.r_[0,h.astype(int),0]); Q2+=[(p[u:v],x[u:v]) for u,v in zip(np.where(d==1)[0],np.where(d==-1)[0]) if v-u>=3]
            for p,x in Q2:
                x=nd.median_filter(x,5,mode="nearest"); T=np.gradient(p,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]; S=np.c_[-T[:,1],T[:,0]]*wd/2; xf=x-sg*(.004+.0012*ti); xb=xf-sg*.012; n_=len(p); i=np.arange(n_-1)
                f3=lambda x_,s_:np.c_[x_,p+S*s_]; A1,A2,B1,B2=f3(xf,1),f3(xf,-1),f3(xb,1),f3(xb,-1); nf=np.tile([sg,0,0],(n_,1)).astype(float); nu=np.c_[np.zeros(n_),S/(wd/2)]
                for (a,b,nn) in((A1,A2,nf),(A1,B1,nu),(A2,B2,-nu)):
                    f=np.r_[np.c_[i,i+1,i+1+n_],np.c_[i,i+1+n_,i+n_]]; v=np.vstack([a,b]); g=np.cross(v[f[0][1]]-v[f[0][0]],v[f[0][2]]-v[f[0][0]]); f=f if g@nn[0]>0 else f[:,::-1]; VV.append(v);NN.append(np.vstack([nn,nn]));FF.append(f+vo);vo+=2*n_
            if not VV: continue
            V=np.vstack(VV); out.append(("CarPart",V,np.vstack(NN),np.zeros((len(V),2)),np.vstack(FF),np.tile(DK,(len(V),1))))
    return out
def frame(c,cy,cz,w,h,rc,front,col,wd=.007,out=.007,metal=1.):
    """贴曲面的圆角框（双肾镀铬边）"""
    sg=1 if front else -1; R=[rr(w+a,h+a,rc+a/2,8)+[cy,cz] for a in(2*wd,2*wd,wd,0,0)]; X=surfx(c.f,R[2][:,0],R[2][:,1],c.L,front); D=[-.012,out*.5,out,out*.5,-.016]; n=len(X); V=np.vstack([np.c_[X+sg*d,r] for d,r in zip(D,R)]); i=np.arange(n); j=(i+1)%n; F=np.vstack([np.r_[np.c_[a*n+i,a*n+j,(a+1)*n+j],np.c_[a*n+i,(a+1)*n+j,(a+1)*n+i]] for a in range(4)])
    t=V[F]; g=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); 
    if g[:,0].sum()*sg<0: F=F[:,::-1]; g=-g
    N=np.zeros_like(V); [np.add.at(N,F[:,q],g) for q in range(3)]; N/=np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]; return("CarPart",V,N,np.tile([metal,0.],(len(V),1)),F,np.tile(col,(len(V),1)))
def plate(c,mask,zoff,front):
    """空白牌照：平板 + 卷边 + 四颗螺钉，按曲面平均倾角贴装"""
    l,n=nd.label(mask); 
    if not n: return []
    z=np.bincount(l.ravel()); z[0]=0; q=z.argmax()
    if z[q]<3000: return []
    sl=nd.find_objects(l)[q-1]; sg=1 if front else -1; ax=lambda X:-(X-CX)/P; ya,yb=sorted((ax(sl[1].start),ax(sl[1].stop))); base=900 if front else 1900; za,zb=(base-sl[0].stop)/P-zoff,(base-sl[0].start)/P-zoff; w,h=min(yb-ya-.004,.47),min(zb-za-.004,.165); cy=0. if abs(ya+yb)<.12 else (ya+yb)/2; cz=(za+zb)/2
    gy,gz=np.meshgrid(np.linspace(-w/2,w/2,7),np.linspace(-h/2,h/2,5)); X=surfx(c.f,cy+gy.ravel(),cz+gz.ravel(),c.L,front); k_=np.polyfit(gz.ravel(),X,1)[0]; k_=np.clip(k_,-.135,.135); x0=(sg*(X-k_*gz.ravel())).max()*sg; o=[]

    from lamps import _face
    parts=[rloft([(-.018,rr(w,h,.010)),(.0045,rr(w,h,.010)),(.006,rr(w-.004,h-.004,.009)),(.0055,rr(w-.010,h-.010,.007)),(.0035,rr(w-.013,h-.013,.006)),(.0036,rr(w*.3,h*.3,.004))],"CarPart",(.035,.036,.04,.34),0.,np.zeros(3),True)]
    for a in(-.36,.36):
        V,N,F=_face([(.0065,.003),(.0062,.0062),(.0045,.0068),(0,.0068)],np.array([0,a*w,h/2-.017])); parts.append(("CarPart",V,N,np.tile([1.,0],(len(V),1)),F,np.tile((.4,.4,.41,.3),(len(V),1))))
    for m,V,N,U,F,C in parts:
        V=V.copy(); N=N.copy()
        if not front: V[:,0]*=-1; N[:,0]*=-1; F=F[:,::-1]
        zz=V[:,2].copy(); V[:,0]+=x0+k_*zz+sg*.002; V[:,1]+=cy; V[:,2]+=cz; N[:,2]-=N[:,0]*k_; N/=np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]; o.append((m,V,N,U,F,C))
    return o
