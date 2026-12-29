"""车灯几何。材质：CarChrome 反光碗（夜间带余辉）、CarLampH 近光发光体、CarLampT 尾灯发光件(顶点色)、CarLens 透明灯罩。"""
import numpy as np; from wheels import lathe
# 前灯碗：(y,z,r,类型 p 投影透镜 / h 反射碗)；POP 跳灯 (y0,y1,高)；尾灯圆灯 (y,z,r,外色,芯色)
HB=dict(e46gtr=[(.617,.62,.050,"p"),(.468,.62,.050,"h")],e30m3=[(.598,.617,.068,"h"),(.418,.617,.068,"h")],santana=[(.575,.645,.070,"h")],golf2=[(.570,.650,.086,"h"),(.363,.655,.066,"h")],
 r34=[(.649,.655,.048,"p"),(.503,.637,.048,"h")],supra=[(.686,.61,.042,"h"),(.563,.61,.052,"p"),(.433,.61,.054,"h")],evo9=[(.695,.64,.050,"p"),(.570,.63,.054,"h")],p993=[(.643,.71,.098,"h")],
 v60=[(.769,.686,.019,"p"),(.655,.678,.019,"p")],r35=[(.749,.70,.040,"p"),(.658,.66,.038,"h")],p406=[(.643,.607,.052,"h"),(.467,.595,.038,"h")])
POP=dict(ae86=(.38,.67,.125,.70),fd3s=(.48,.73,.12,.66),nsx=(.46,.72,.115,.66),f40=(.55,.86,.12,.60))
RED=(.55,.012,.01); AMB=(.8,.25,.02); WHT=(.75,.75,.75)
TB=dict(r34=[(.707,.80,.098,RED,RED),(.497,.775,.074,RED,AMB)],r35=[(.728,.84,.096,RED,RED),(.508,.818,.074,RED,RED)],f40=[(.767,.615,.088,RED,RED),(.566,.615,.088,AMB,WHT)],supra=[(.686,.785,.058,AMB,AMB),(.540,.785,.058,RED,RED),(.358,.785,.058,WHT,WHT)],evo9=[(.792,.77,.048,RED,RED),(.668,.785,.056,RED,RED)])
def surfx(f,y,z,L,front=True):
    """沿 x 从外向内找车身表面"""
    y,z=np.atleast_1d(y).astype(float),np.atleast_1d(z).astype(float); X=np.linspace(L+.05,L-1.1,231) if front else np.linspace(-.05,1.0,211); v=np.array([f(np.full(len(y),x),y,z) for x in X]); i=(v<0).argmax(0); i=np.maximum(i,1); a,b=X[i-1],X[i]; va,vb=v[i-1,np.arange(len(y))],v[i,np.arange(len(y))]; return a+(b-a)*np.clip(va/np.where(va-vb==0,1,va-vb),0,1)
def _x(P,sg,c,n=40):
    """剖面 (r,深度) 绕 x 轴；sg=1 朝前"""
    V,N,F=lathe(P,n); 
    if N[:,1].mean()<0 and False: N=-N
    R=lambda A:np.stack([A[:,1]*sg,A[:,0],A[:,2]],1); V,N=R(V),R(N); t=V[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); F=F[:,::-1] if (fn*N[F].mean(1)).sum()<0 else F; return V+c,N,F
def bowl(c,r,kind,s=1,sq=None):
    """c 灯口中心；返回 [(材质,V,N,UV,F,col)]"""
    o=[]; add=lambda m,q,col,metal=0.:o.append((m,q[0],q[1],np.tile([metal,0],(len(q[0]),1)),q[2],np.tile(col,(len(q[0]),1))))
    add("CarPart",_x([(r,-.062),(r,.002),(r*.965,.004),(r*.93,.0)],1,c),(.6,.61,.62,.12),1.)
    if kind=="p":
        # 遮光罩（黑）+ 镀铬圈 + 球面透镜
        def inn(P): V,N,F=_x(P,1,c); return V,N,F
        add("CarPart",_face([(r*.93,.0),(r*.80,-.022),(r*.70,-.026)],c),(.03,.03,.032,.35),.3); add("CarPart",_face([(r*.70,-.026),(r*.68,-.016),(r*.60,-.017)],c),(.62,.63,.64,.1),1.)
        t=np.linspace(0,np.pi/2*.92,9); add("CarLampH",_face([(r*.62*np.sin(a),-.018+r*.34*np.cos(a)) for a in t][::-1],c),(1,1,1,.05))
    else:
        t=np.linspace(1,.20,12); add("CarChrome",_face([(r*.93*q,-.048*(1-q*q)) for q in t],c),(.75,.76,.77,.10),1.)
        a=np.linspace(np.pi/2,0,7); b=r*.17; add("CarLampH",_face([(r*.19,-.047)]+[(b*np.sin(q),-.030+b*np.cos(q)) for q in a],c),(1,1,1,.1))
        add("CarChrome",_face([(r*.155,-.012),(r*.14,-.006),(0,-.004)],c),(.75,.76,.77,.12),1.)      # 灯泡遮光帽
    return o
def _face(P,c,sg=1,n=40):
    """法线朝 +x*sg 的回转面"""
    V,N,F=_x(P,1,np.zeros(3),n)
    if N[:,0].mean()<0: N=-N; F=F[:,::-1]
    if sg<0: V=V*[-1,1,1]; N=N*[-1,1,1]; F=F[:,::-1]
    return V+c,N,F
def roundtail(c,r,ca,cb):
    """圆尾灯：外环阶梯、内芯凸透镜；朝 -x"""
    o=[]; add=lambda m,q,col:o.append((m,q[0],q[1],np.zeros((len(q[0]),2)),q[2],np.tile(col,(len(q[0]),1))))
    add("CarPart",_face([(r*1.03,-.012),(r*1.03,.003),(r*.98,.005),(r*.95,.001)],c,-1),(.02,.02,.022,.3))
    add("CarLampT",_face([(r*.95,.0),(r*.93,.004),(r*.60,.007),(r*.57,.002)],c,-1),(*ca,.12)); add("CarPart",_face([(r*.57,.002),(r*.55,.006),(r*.50,.005)],c,-1),(.5,.5,.5,.15))
    t=np.linspace(np.pi/2,0,6); add("CarLampT",_face([(r*.50*np.sin(a),.004+r*.10*np.cos(a)) for a in t],c,-1),(*cb,.1)); return o
def popup(f,L,q,roofuv):
    """升起的跳灯：漆面灯盖 + 黑色灯框 + 方形灯碗"""
    from partlib import _ext
    from wheels import flat
    y0,y1,h,zf=q; o=[]; ym=(y0+y1)/2; xs=float(surfx(f,ym,zf,L)[0]); xf=xs-.03; xb=xf-.26
    zs=lambda x:float(np.interp(x,*_top(f,ym,L))); a=zs(xf)-.03; b=zs(xb)-.02; zt=zs(xf)+h*.86
    P=[(xf,a),(xf-.012,zt),(xb,zs(xb)+.012),(xb,b)]
    bk=xf-.062; Q=[(bk,a),(bk,zt),(xb,zs(xb)+.012),(xb,b)]; o.append(_ext(Q,y0+.012,y1-.012,"CarPart",(.02,.02,.022,.5)))                       # 灯框正面后退，给反光碗让出深度
    for ya,yb in((y0+.012,y0+.020),(y1-.020,y1-.012)): o.append(_ext([(xf,a),(xf-.012,zt),(bk,zt),(bk,a)],ya,yb,"CarPart",(.02,.02,.022,.5)))
    o.append(_ext([(xf,a),(xf-.001,a+.022),(bk,a+.022),(bk,a)],y0+.012,y1-.012,"CarPart",(.02,.02,.022,.5)))
    lid=[(xf+.012,zt-.006),(xf+.012,zt+.010),(xf-.01,zt+.016),(xb-.01,zs(xb)+.026),(xb-.01,zs(xb)+.010)]; m,V,N,U,F,c=_ext(lid,y0,y1,"CarBody",(1,1,1,1)); o.append((m,V,N,np.tile(roofuv,(len(V),1)),F,c))
    r=min(h*.40,(y1-y0)*.24); zc=(a+.03+zt)/2+.004
    for yy in((ym-r*1.02,ym+r*1.02) if (y1-y0)>.27 else (ym,)): o+=bowl(np.array([xf+.006,yy,zc]),r*.95,"h")
    return o
def _top(f,y,L):
    X=np.linspace(L-1.2,L-.02,60); Z=np.linspace(1.2,.3,181); v=np.array([f(X,np.full(60,y),np.full(60,z)) for z in Z]); return X,Z[(v<0).argmax(0)]
def tilt(rx,ry,rz,k,sg=1):
    """灯口圆周点拟合平面 x=a+b*y+c*z，返回 (旋转矩阵, 斜率)；k 为倾斜程度"""
    A=np.c_[np.ones(len(rx)),ry,rz]; w=np.linalg.lstsq(A,rx,rcond=None)[0]*[1,k,k]; n=np.array([1,-w[1],-w[2]]); n/=np.linalg.norm(n); u=np.cross([0,0,1],n); u/=np.linalg.norm(u); v=np.cross(n,u); return np.stack([n,u,v],1),(w[1],w[2])
def place(R,c,s,v,n,f,u):
    """旋转、平移并按 s 镜像；返回 V,N,UV,F"""
    V=np.einsum("ij,kj->ik",v,R)+c; N=np.einsum("ij,kj->ik",n,R); V=V*[1,s,1]; N=N*[1,s,1]; return V,N,u,(f if s>0 else f[:,::-1])

# ---------- 真建模灯具：有色带纹灯罩 + 反光腔 + 灯碗灯泡。坐标为四视图裁片像素（660 px/m），量自 stage3/atlas/*_hd ----------
TINT=dict(R=(.46,.005,.004),A=(.72,.20,.008),W=(.86,.89,.92))
FPAT=dict(e30m3=1,golf2=1,santana=1,p993=1,p406=1)                       # 前灯罩纹理：1 竖棱（配光玻璃） 0 近乎光滑（聚碳酸酯）
RPAT=dict(e46gtr=3,p993=3,p406=3)                                        # 尾灯罩纹理：2 方格棱镜 3 细菱形
FBEZ=dict(e46gtr=(.018,.018,.02,.35,.2),supra=(.03,.03,.032,.4,.2),evo9=(.10,.10,.105,.35,.7),r34=(.30,.31,.32,.28,.9),r35=(.42,.43,.44,.25,.9),e30m3=(.015,.015,.016,.5,.1),golf2=(.015,.015,.016,.5,.1))   # 灯腔底色 rgb,粗糙,金属
FRONTB=dict(e46gtr=[(152,245,22,"A")],r34=[(149,215,24,"A")],santana=[(140,225,22,"A")],evo9=[(128,205,20,"W"),(130,250,13,"A"),(323,245,18,"W")],r35=[(142,112,20,"A")],p406=[(128,225,24,"A")])
REARB=dict(e46gtr=[(212,115,28,"A"),(210,175,32,"R"),(262,180,22,"R"),(345,187,22,"R")],ae86=[(183,200,25,"A"),(263,200,30,"R"),(331,200,30,"R"),(403,208,24,"W")],e30m3=[(172,212,24,"A"),(310,218,28,"R"),(242,215,24,"R"),(377,212,20,"W")],
 santana=[(152,155,24,"A"),(255,153,26,"R"),(330,153,22,"R"),(332,203,20,"W"),(245,203,18,"R")],golf2=[(175,118,24,"A"),(245,118,24,"W"),(157,188,22,"R"),(218,188,22,"R"),(272,188,22,"R")],r34=[(191,122,62,"R"),(330,140,46,"A")],
 supra=[(186,130,38,"A"),(287,130,38,"R"),(406,130,38,"W")],fd3s=[(183,200,22,"A"),(258,200,26,"R"),(343,200,26,"R"),(433,185,14,"W")],nsx=[(162,210,24,"A"),(257,210,24,"R"),(357,210,22,"R"),(442,210,18,"W")],
 evo9=[(122,138,30,"R"),(200,130,38,"R"),(261,178,26,"W"),(150,196,13,"A")],p993=[(233,297,16,"R"),(296,295,12,"W"),(353,295,12,"A"),(450,295,16,"R"),(560,295,16,"R")],r35=[(177,97,60,"R"),(322,108,44,"R")],f40=[(152,243,56,"R"),(285,243,56,"A")],p406=[(165,170,26,"R"),(248,120,20,"R"),(300,172,26,"R")])
def tab(T,k): return [(.979-X/660,.983-Y/660,r/660,c) for X,Y,r,c in T.get(k,[])]
def cup(r,sg,col,depth=.026):
    """抛物面灯碗 + 台阶唇边 + 玻璃灯泡（含金属灯座）；开口在 x=0，朝 sg"""
    o=[]; add=lambda m,q,c,metal=0.:o.append((m,q[0],q[1],np.tile([metal,0],(len(q[0]),1)),q[2],np.tile(c,(len(q[0]),1)))); z0=np.zeros(3)
    q=np.linspace(1,.16,12); add("CarPart",_face([(r*1.06,-.004),(r*1.06,.001),(r,.001)]+[(r*t,-depth*(1-t*t)) for t in q],z0,sg),(.80,.81,.82,.10),1.)
    for a in (.72,.46): add("CarPart",_face([(r*(a+.03),-depth*(1-a*a)+.0010),(r*a,-depth*(1-a*a)+.0022),(r*(a-.03),-depth*(1-a*a)+.0010)],z0,sg),(.62,.63,.64,.16),1.)   # 反光碗台阶
    add("CarPart",_face([(r*.17,-depth*.98),(r*.17,-depth*.70),(r*.10,-depth*.68)],z0,sg),(.35,.33,.28,.35),1.)
    t=np.linspace(np.pi/2,0,8); b=max(r*.16,.0045); m,cc=("CarLampT",(.95,.06,.03,.08)) if col=="R" else ("CarPart",(.85,.33,.03,.06) if col=="A" else (.80,.82,.84,.05)); add(m,_face([(b*np.sin(a),-depth*.70+b*1.7*np.cos(a)) for a in t],z0,sg),cc); return o
def lens(V,N,col,pat,glow,front):
    """灯罩顶点：UV=(沿灯面展开长度+10*纹理号, 高度) 单位米；色=罩色，a=透光亮度"""
    u=np.abs(V[:,1])+(-V[:,0] if front else V[:,0])+3.; return np.c_[u+10*pat,V[:,2]],np.c_[np.tile(TINT[col],(len(V),1)),glow]

# ---- 跳灯：圆角矩形灯组 ----
def rr(w,h,rc,n=9):
    """圆角矩形轮廓 (y,z)，逆时针（从 +x 看）"""
    rc=min(rc,w/2-1e-4,h/2-1e-4); o=[]
    for cy,cz,a0 in((w/2-rc,h/2-rc,0),(-w/2+rc,h/2-rc,90),(-w/2+rc,-h/2+rc,180),(w/2-rc,-h/2+rc,270)):
        a=np.radians(np.linspace(a0,a0+90,n)); o.append(np.c_[cy+rc*np.cos(a),cz+rc*np.sin(a)])
    return np.vstack(o)
def rloft(R,mat,col,metal,c,cap=False):
    """同顶点数闭合环序列 [(x, 环(y,z))] → 朝 +x 的面，法线按面积平滑"""
    n=len(R[0][1]); V=np.vstack([np.c_[np.full(n,x),r] for x,r in R]); i=np.arange(n); j=(i+1)%n; F=np.vstack([np.r_[np.c_[a*n+i,a*n+j,(a+1)*n+j],np.c_[a*n+i,(a+1)*n+j,(a+1)*n+i]] for a in range(len(R)-1)])
    if cap: V=np.vstack([V,V[-n:].mean(0)]); b=(len(R)-1)*n; F=np.vstack([F,np.c_[b+i,b+j,np.full(n,len(V)-1)]])
    t=V[F]; g=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    if g[:,0].sum()<0: F=F[:,::-1]; g=-g
    N=np.zeros_like(V); [np.add.at(N,F[:,q],g) for q in range(3)]; N/=np.maximum(np.linalg.norm(N,axis=1),1e-12)[:,None]
    return mat,V+c,N,np.tile([metal,0.],(len(V),1)),F,np.tile(col,(len(V),1))
def rlamp(c,w,h,rc,cells,frame,pat,bulge=.006):
    """一只矩形跳灯灯组：外框、灯腔、每腔一只矩形抛物面反光碗 + 灯泡、微拱灯罩。
    cells=[(中心偏移/宽, 宽/总宽, 圆角, 类型 h 近光/远光 | d 未点亮的副腔)]，frame=框颜色"""
    o=[]; k=len(rr(w,h,rc)); D=.052
    o.append(rloft([(-.030,rr(w+.016,h+.016,rc+.008)),(.003,rr(w+.016,h+.016,rc+.008)),(.005,rr(w+.010,h+.010,rc+.005)),(.004,rr(w+.002,h+.002,rc+.001)),(-.004,rr(w,h,rc))],"CarPart",frame,0.,c))
    o.append(rloft([(-.004,rr(w,h,rc)),(-.068,rr(w,h,rc)),(-.069,rr(w*.6,h*.6,rc*.6))],"CarPart",(.10,.10,.105,.4),0.,c,True))
    for f,q,r_,ty in cells:
        cw,ch=w*q-.006,h-.012; cc=np.asarray(c,float)+[0,f*w,0]; R=[(-.0085,rr(cw,ch,r_))]; T=np.linspace(1,.13,14)
        for t in T: R.append((-.010-.0*t-D*(1-t*t),rr(cw*t,ch*t,max(r_*t,.001)+(min(cw,ch)*t/2-.0005-max(r_*t,.001))*(1-t)**.7)))
        o.append(rloft(R,"CarChrome" if ty=="h" else "CarPart",(.75,.76,.77,.10) if ty=="h" else (.72,.73,.74,.14),1.,cc)); b=min(cw,ch)*.10; a=np.linspace(np.pi/2,0,7); z=cc+[-.010-D*.70,0,0]
        o.append(("CarLampH" if ty=="h" else "CarPart",)+(lambda q_,cl:(q_[0],q_[1],np.zeros((len(q_[0]),2)),q_[2],np.tile(cl,(len(q_[0]),1))))(_face([(b*np.sin(t_),b*1.8*np.cos(t_)) for t_ in a],z),(1,1,1,.1) if ty=="h" else (.8,.82,.84,.06)))
        o.append(("CarPart",)+(lambda q_:(q_[0],q_[1],np.tile([1.,0],(len(q_[0]),1)),q_[2],np.tile((.55,.55,.56,.2),(len(q_[0]),1))))(_face([(b*1.7,-.020),(b*1.7,.004),(b*1.05,.006)],z)))
    m,V,N,U,F,C=rloft([(.0,rr(w,h,rc))]+[(bulge*(1-t**2.2),rr(w*t,h*t,max(rc*t,.0005))) for t in np.linspace(.96,.08,12)],"CarLens",(1,1,1,1),0.,c,True); uv,co=lens(V,N,"W",pat,np.zeros(len(V)),True); o.append((m,V,N,uv,F,co)); return o
