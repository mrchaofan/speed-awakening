"""内饰：座椅、仪表台、方向盘、中控、门内拉手；圆角盒 SDF → surface nets。返回 CarPart 列表。"""
import numpy as np; from wheels import lathe
RHD={"ae86","r34","supra","fd3s","nsx","evo9","r35"}
def rbox(c,h,r,ry=0,rx=0):
    c,h=np.array(c,float),np.array(h,float); C,S=np.cos(ry),np.sin(ry)
    def f(x,y,z):
        X,Y,Z=x-c[0],y-c[1],z-c[2]; X,Z=X*C+Z*S,-X*S+Z*C; q=[np.abs(X)-h[0]+r,np.abs(Y)-h[1]+r,np.abs(Z)-h[2]+r]; return np.sqrt(sum(np.maximum(t,0)**2 for t in q))+np.minimum(np.maximum(np.maximum(q[0],q[1]),q[2]),0)-r
    return f
def mesh(fs,lo,hi,h,col,k=.03,metal=0.):
    from shell import nets,grad,smin
    def f(x,y,z):
        r=fs[0](x,y,z)
        for g in fs[1:]: r=smin(r,g(x,y,z),k)
        return r
    V,Q=nets(f,lo,hi,h); g=grad(f,V,.004)[1]; N=g/np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]; return ("CarPart",V,N,np.tile([metal,0],(len(V),1)),np.vstack([Q[:,[0,1,2]],Q[:,[0,2,3]]]),np.tile(col,(len(V),1)))
def seat_location(k,ws,bl,span):
    # 以转向柱和踏板为前方硬点，不能把侧窗中点误认成座椅滑轨中心。
    return max(bl[0]+.55,ws[1]-.42-(.742 if k in ('e46gtr','p993','f40') else .705))

def interior(k,info):
    ws,bl,zb,yl,zt,sill=info["ws"],info["bl"],info["zbelt"],info["yl"],info["zTm"],info["sill"]; o=[]; xd=ws[1]-.42; xs=seat_location(k,ws,bl,info["wspan"]); zf=sill+.10; drv=-1 if k in RHD else 1; ys=yl*.48; dark=(.022,.022,.024,.7); seatc=(.035,.034,.036,.8) if k not in("f40","e46gtr") else ((.28,.02,.018,.8) if k=="f40" else (.05,.05,.055,.75)); buck=k in("e46gtr","f40","r34","evo9","e30m3")
    # 低车顶双门车的头枕必须处于后窗内侧。
    back=min(zb+.10,zt-.33,info.get('max_rest',zt)-.211)
    for s in(1,-1):
        y=s*ys; w=.24; f=[rbox((xs,y,zf+.13),(.25,w,.07),.05,.12),rbox((xs-.27,y,(zf+.12+back)/2),(.05,w-.01,(back-zf-.12)/2),.045,-.28),rbox((xs-.40 if back-zf>.55 else xs-.37,y,back+.10),(.04,.12,.075),.035,-.2)]
        for q in(1,-1): f+=[rbox((xs+.02,y+q*(w-.03),zf+.19),(.22,.035,.05),.03,.12),rbox((xs-.21,y+q*(w-.03),(zf+.2+back)/2),(.06,.035,(back-zf-.25)/2),.03,-.28)]
        o.append(mesh(f,(xs-.55,y-.30,zf),(xs+.32,y+.30,back+.22),.018,seatc))
    if xs-bl[0]>1.0 and k not in("e46gtr","p993","f40","nsx","fd3s"):
        # AE86 的掀背玻璃与 R34 的后风挡都从后排肩部向下收。
        short=k in ('ae86','r34')
        x=xs-(.800 if short else .88)
        crown=back-(.078 if short else 0.)
        o.append(mesh([rbox((x,0,zf+.17),(.2,yl*.742,.07),.05),
                       rbox((x-.22,0,(zf+crown)/2+.06),(.06,yl*.733,(crown-zf)/2-.03),.05,-.35)],
                      (x-.5,-yl,zf),(x+.25,yl,crown+.15),.023,seatc))
    # 主仪表台后缘与组合仪表罩分别控制，顶部给挡风玻璃下横梁和机盖内板留空。
    y0=yl*(.78 if k in ("f40","nsx","evo9","santana") else .92)
    o.append(mesh([rbox((xd+.094,0,zb-.171),(.154,y0,.097),.056,.080),
                   rbox((xd+.02,drv*ys,zb-.05),(.09,.19,.055),.05),
                   rbox((xd-.06,0,(zb-.2+zf)/2),(.12,.10,(zb-.2-zf)/2+.06),.05,-.3),
                   rbox((xs+.05,0,zf+.10),(.55,.075,.09),.04)],
                  (xs-.55,-y0-.04,zf-.03),(xd+.34,y0+.04,zb+.05),.019,dark))
    V,N,F=lathe([(.172+.013*np.cos(t),.013*np.sin(t)) for t in np.linspace(0,2*np.pi,13)][::-1],48); q=lambda A:np.stack([-A[:,1]*np.cos(.42)+A[:,2]*np.sin(.42),A[:,0],A[:,2]*np.cos(.42)+A[:,1]*np.sin(.42)],1); c=np.array([xd-.18,drv*ys,zb-.09]); t=q(V)[F]; fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); F=F[:,::-1] if (fn*q(N)[F].mean(1)).sum()<0 else F; o.append(("CarPart",q(V)+c,q(N),np.zeros((len(V),2)),F,np.tile((.015,.015,.016,.5),(len(V),1))))
    for a in(0,np.pi,-np.pi/2): d=np.array([0,np.cos(a),np.sin(a)]); p=c+np.array([d[2]*np.sin(.42),d[1],d[2]*np.cos(.42)])*.09; o.append(mesh([rbox(p,(.008,.085 if abs(d[1])>.5 else .018,.018 if abs(d[1])>.5 else .085),.007,-.42)],p-.12,p+.12,.012,(.12,.12,.125,.35),metal=.6))
    # 仪表发光面
    g=c+[.13,0,.055]; o.append(("CarLampH",*[np.array(v,float) for v in([[g[0],g[1]+.13,g[2]-.03],[g[0],g[1]-.13,g[2]-.03],[g[0]+.02,g[1]-.13,g[2]+.03],[g[0]+.02,g[1]+.13,g[2]+.03]],[[-1,0,0]]*4,[[0,.02]]*4)],np.array([[0,2,1],[0,3,2]]),np.tile((1,.5,.2,.3),(4,1)))) if False else None
    if k=="e46gtr":                                                         # 防滚架
        from partlib import tube; H=zt-.14; A=(.42,.43,.44,.35); xb=xs-.42; xf=ws[0]-.014
        for s in(1,-1): 
            for a,b in(((xb,s*yl*.86,zf),(xb,s*yl*.70,H)),((xb,s*yl*.70,H),(xf,s*yl*.68,H-.02)),((xf,s*yl*.68,H-.02),(ws[1]-.22,s*yl*.86,zb-.02)),((xb,s*yl*.655,H-.035),(bl[0]+.12,s*yl*.60,zb-.08)),((xb,s*yl*.8,zf+.05),(xb,-s*yl*.655,H-.035))): o.append(tube(a,b,.019,A))
    return o
