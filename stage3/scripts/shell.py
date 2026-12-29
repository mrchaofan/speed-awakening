"""四视图分割图 → 平滑车身外壳（隐式体 + surface nets）。
坐标：x 车尾 0 → 车头 L，y 左正，z 上，米。所有轮廓都从分割图测得，再归一到真车 L/W/H。"""
import sys; sys.path.insert(0,"stage3/scripts")
import numpy as np; from PIL import Image; from scipy import ndimage as nd
from car_defs import *; from seg_prompt import PAL
NM=["bg"]+list(PAL); ID={n:i for i,n in enumerate(NM)}; RGB=np.array([(214,214,214)]+[PAL[n][1] for n in PAL],float)
smooth=lambda a,s:nd.gaussian_filter1d(a,s,mode="nearest")
def sst(a,b,x): t=np.clip((x-a)/(b-a),0,1); return t*t*t*(t*(t*6-15)+10)      # 五次过渡：两端一、二阶导均为 0（C2）
def smax(a,b,k):
    """C2 平滑并集（三次核）；k 放大 1.5 倍使中点抬高量与原二次核 k/4 相同"""
    k=1.5*k; h=np.clip(1-np.abs(a-b)/k,0,None); return np.maximum(a,b)+h*h*h*k/6
def smin(a,b,k): return -smax(-a,-b,k)
def fillnan(x,a):
    g=np.isfinite(a); return np.interp(x,x[g],a[g])
class Car:
    def __init__(s,k):
        s.k=k; s.c=c=C[k]; L,W,H=c["L"],c["W"],c["H"]; s.L,s.W,s.H=L,W,H
        im=np.asarray(Image.open(f"stage3/ref/seg_{k}.png").convert("RGB"),float); s.ih,s.iw=im.shape[:2]; q=s.iw/VW; s.ppm=SC*q
        lab=np.zeros((s.ih,s.iw),np.uint8); best=np.full(lab.shape,1e9)
        for i,p in enumerate(RGB): d=((im-p)**2).sum(2); m=d<best; lab[m]=i; best[m]=d[m]
        # 去掉抗锯齿细边：小连通域并入邻域众数
        big=np.zeros_like(lab,bool)
        for i in range(len(NM)):
            l,n=nd.label(lab==i); 
            if n: sz=np.bincount(l.ravel()); ok=sz>=30; ok[0]=False; big|=ok[l]&(nd.binary_opening(lab==i,np.ones((3,3)))|nd.binary_dilation(nd.binary_opening(lab==i,np.ones((2,2)))))
        ix=nd.distance_transform_edt(~big,return_distances=False,return_indices=True); s.lab=lab=lab[ix[0],ix[1]]
        Y=layout(c); m=.17*s.ppm; s.V={}
        def main(a):
            """只留主体连通域，去掉相邻视图裁进来的边角"""
            l,n=nd.label(a>0,np.ones((3,3))); z=np.bincount(l.ravel()); z[0]=0; keep=z>=z.max()*.5; o=a.copy(); o[~keep[l]&(np.arange(a.shape[1])[None]>a.shape[1]*.9)]=0; return o
        def crop(n,x0,x1,y0,y1): x0,x1,y0,y1=[int(v) for v in(max(0,x0),min(s.iw,x1),max(0,y0),min(s.ih,y1))]; return lab[y0:y1,x0:x1].copy(),x0,y0
        P=s.ppm; B=lambda a,*n:np.isin(a,[ID[t] for t in n])
        # 侧视
        gx,gy=Y["side"][0]*q,Y["side"][1]*q; a,x0,y0=crop("side",gx-m,gx+L*P+m,gy-H*P-m*1.4,gy+m); s.V["side"]=[a,x0,y0]; a[:]=main(a)
        body=nd.binary_opening(~B(a,"bg","wing","mirror"),np.ones((4,4))); xs=np.where(body.any(0))[0]; X0,X1=xs[0],xs[-1]+1; wh=B(a,"wheel")
        ys=np.where((wh.sum(1)>10))[0]; G=ys[-1]+1; roof=np.where(body.sum(1)>P*.25)[0][0]
        s.mside=((x0+X0,(X1-X0)/L),(y0+G,-(G-roof)/H)); s.iside=(a,(X0,(X1-X0)/L),(G,-(G-roof)/H))
        # 俯视
        gx,gy=Y["top"][0]*q,Y["top"][1]*q; a,x0,y0=crop("top",gx-m,gx+L*P+m,gy-W/2*P-m,gy+W/2*P+m); a[:]=main(a); body=nd.binary_opening(~B(a,"bg","wing","mirror"),np.ones((4,4)))
        al=~B(a,"bg","mirror") if k in("e46gtr","f40") else body
        xs=np.where(al.sum(0)>3)[0]; ys=np.where(body.sum(1)>P*.15)[0]; X0,X1=xs[0],xs[-1]+1; Y0,Y1=ys[0],ys[-1]+1; cy=(Y0+Y1)/2; s.mtop=((x0+X0,(X1-X0)/L),(y0+cy,-(Y1-Y0)/W)); s.itop=(a,(X0,(X1-X0)/L),(cy,-(Y1-Y0)/W))
        for n in("front","rear"):
            gx,gy=Y[n][0]*q,Y[n][1]*q; a,x0,y0=crop(n,gx-W/2*P-m,gx+W/2*P+m,gy-H*P-m*1.4,gy+m); body=nd.binary_opening(~B(a,"bg","wing","mirror"),np.ones((4,4)))
            ys=np.where(body.sum(1)>P*.25)[0]; low=np.where(B(a,"wheel").sum(1)>10)[0]; G=max(low[-1],ys[-1])+1; xs=np.where(body.sum(0)>P*.12)[0]; X0,X1=xs[0],xs[-1]+1; cx=(X0+X1)/2; sg=-1 if n=="front" else 1     # 前视：图右=车左
            sx=(X1-X0)/W*(-sg); sz=-(G-ys[0])/H
            setattr(s,"m"+n,((x0+cx,sx),(y0+G,sz))); setattr(s,"i"+n,(a,(cx,sx),(G,sz)))
        s.curves()
    def L_at(s,v,u,w):
        """标签查询：u,w 为该视图两轴的米坐标"""
        if v in("side","top") and hasattr(s,"wmap"): u=np.interp(u,*s.wmap)
        a,(ou,su),(ow,sw)=getattr(s,"i"+v); i=np.clip((ou+u*su).astype(int),0,a.shape[1]-1); j=np.clip((ow+w*sw).astype(int),0,a.shape[0]-1); return a[j,i]
    def uv(s,v,u,w):
        if v in("side","top"): u=np.interp(u,*s.wmap)
        (ou,su),(ow,sw)=getattr(s,"m"+v); return (ou+u*su)/s.iw,(ow+w*sw)/s.ih
    def curves(s):
        L,W,H=s.L,s.W,s.H; n=int(L/.01)+1; s.x=x=np.linspace(0,L,n); z=s.z=np.arange(0,H+.25,.005); isin=lambda a,*t:np.isin(a,[ID[q] for q in t])
        def readS(): return s.L_at("side",*np.meshgrid(np.clip(x,.004,L-.004),z,indexing="ij"))
        S=readS(); wh=isin(S,"wheel")
        # 轮心：前后半幅各取最大的深灰圆的包围盒
        s.wx=[]; s.R=[]
        for lo,hi,r in((0,.5,s.c["RR"]),(.5,1,s.c["RF"])):
            m=wh.copy(); m[:int(lo*n)]=0; m[int(hi*n):]=0; row=m[:,np.abs(z-r*.5).argmin():np.abs(z-r*.6).argmin()].any(1); l,k=nd.label(row); 
            cols=m[:, (z>.02)&(z<.07)].any(1); i=np.where(cols)[0]; l,k=nd.label(cols); j=np.bincount(l)[1:].argmax()+1; i=np.where(l==j)[0]; s.wx.append((x[i[0]]+x[i[-1]])/2); s.R.append(r)
        s.wraw=list(s.wx); m=sum(s.wx)/2; WB=s.c["WB"]; s.wx=[m-WB/2,m+WB/2]; s.wmap=([0,*s.wx,L],[0,*s.wraw,L]); s.S=S=readS()
        body=nd.binary_opening(~isin(S,"bg","wing","mirror"),np.ones((3,5))); out=np.ones_like(body)
        for w,r in zip(s.wx,s.R): out&=((x[:,None]-w)**2+(z[None]-r)**2)>(r+.06)**2
        # 顶线、底线
        zt=np.full(n,np.nan); zb=np.full(n,np.nan)
        for i in range(n):
            j=np.where(body[i])[0]
            if len(j): zt[i]=z[j[-1]]+.0025
            j=np.where(body[i]&out[i])[0]
            if len(j) and all(abs(x[i]-w)>r+.05 for w,r in zip(s.wx,s.R)): zb[i]=z[j[0]]
        q=nd.median_filter(fillnan(x,zt),9); s.zT=smooth(smooth(q,3),3); s.zB=smooth(nd.median_filter(fillnan(x,zb),9),3)
        s.Xf=np.zeros(len(z)); s.Xr=np.zeros(len(z))
        for j in range(len(z)):
            i=np.where(body[:,j]&(out[:,j]))[0]; s.Xf[j],s.Xr[j]=(x[i[-1]],x[i[0]]) if len(i) else (np.nan,np.nan)
        for A,e,sg in((s.Xf,L,-1),(s.Xr,0,1)):
            far=np.abs(A-e)>.45; A[far]=np.nan; g=np.where(np.isfinite(A))[0]; A[:g[0]]=A[g[0]]; A[g[-1]:]=A[g[-1]]; A[:]=fillnan(z,A)
        s.Xf=smooth(nd.median_filter(s.Xf,9),5); s.Xr=smooth(nd.median_filter(s.Xr,9),5)
        # 俯视半宽
        yy=np.arange(-W/2-.1,W/2+.1,.004); T=s.L_at("top",*np.meshgrid(np.clip(x,.004,L-.004),yy,indexing="ij")); s.T,s.yy=T,yy
        b=nd.binary_opening(~isin(T,"bg","wing","mirror"),np.ones((5,3))); yw=np.full(n,np.nan)
        for i in range(n):
            j=np.where(b[i])[0]
            if len(j)>4: yw[i]=(yy[j[-1]]-yy[j[0]])/2+.002
        wing=isin(T,"wing").sum(1)*.004; cov=(wing>.5)&(x<.7)                       # 被尾翼盖住的车尾：按圆角补
        if cov.any():
            i=np.where(cov)[0][-1]+3; e=yw[i]; new=e-.30*(1-np.sqrt(np.clip(1-(1-x[:i]/x[i])**2.6,0,1)))-.03*(1-x[:i]/x[i]); yw[:i]=np.where(np.isfinite(yw[:i])&(yw[:i]>new),yw[:i],new)
        mi=nd.binary_dilation(isin(T,"mirror").sum(1)>3,iterations=5); yw[mi]=np.nan; yw=nd.median_filter(fillnan(x,yw),5); e=np.minimum(x,L-x); s.yW=np.where(e<.12,smooth(yw,1.2),smooth(yw,5)); q=sst(.08,.3,e); s.yW=smooth(yw,1.2)*(1-q)+smooth(yw,6)*q
        # 轮拱外扩与基础宽度分离
        base=s.yW.copy()
        for w,r in zip(s.wx,s.R): a,bb=w-1.7*r,w+1.55*r; i=(x>a)&(x<bb); base[i]=np.interp(x[i],[a,bb],[np.interp(a,x,s.yW) if a>.35 else 9,np.interp(bb,x,s.yW) if bb<L-.35 else 9])
        a=np.minimum(base,s.yW); s.yB=smooth(np.minimum(a,s.yW),12)*sst(.1,.5,np.minimum(x,L-x))+np.minimum(a,s.yW)*(1-sst(.1,.5,np.minimum(x,L-x))); s.yB=np.minimum(s.yB,s.yW)
        # 侧窗：侧视与俯视
        g=isin(S,"glass"); l,k=nd.label(g); side=np.zeros_like(g); scr=[]
        for q in range(1,k+1):
            m=l==q
            if m.sum()*5e-5<.004: continue
            c=np.where(m.any(1))[0]; top=np.array([z[np.where(m[i])[0][-1]] for i in c]); 
            if (s.zT[c]-top<.03).mean()>.5: scr.append((x[c[0]],x[c[-1]]))
            else: side|=m
        zl=np.full(n,np.nan); zu=np.full(n,np.nan)
        for i in np.where(side.any(1))[0]: j=np.where(side[i])[0]; zl[i]=z[j[0]]; zu[i]=z[j[-1]]
        s.sidewin=side; cc=np.where(np.isfinite(zl))[0]; s.wspan=(x[cc[0]],x[cc[-1]])
        g=isin(T,"glass"); mid=g[:,np.abs(yy).argmin()]; sp,_=nd.label(mid); runs=[(x[i[0]],x[i[-1]]) for i in(np.where(sp==q)[0] for q in range(1,sp.max()+1)) if len(i)>15]
        s.ws=max((r for r in runs if r[1]>s.wspan[1]-.4),key=lambda r:r[1]-r[0]); rr=[r for r in runs if r[1]<s.ws[0]]; s.bl=(min(r[0] for r in rr),max(r[1] for r in rr)) if rr else(s.wspan[0]-.3,s.wspan[0]+.2)
        yo=np.full(n,np.nan); yi=np.full(n,np.nan); l,k=nd.label(g); keep=np.zeros_like(g)
        for q in range(1,k+1):
            m=l==q
            if m.sum()*4e-5>.004 and np.abs(yy[np.where(m.any(0))[0]]).min()>.25: keep|=m
        for i in range(n):
            j=np.where(keep[i])[0]
            if len(j): a=np.abs(yy[j]); yo[i]=a.max(); yi[i]=a.min()
        f=np.isfinite(yo)&(x>s.wspan[0]+.1)&(x<s.wspan[1]-.25); f2=f if f.sum()>20 else np.isfinite(yo); s.pyl=np.polyfit(x[f2],yo[f2],2)
        if s.pyl[0]>-.01: s.pyl=np.r_[-.01,np.polyfit(x[f2],yo[f2]+.01*x[f2]**2,1)]      # 限定微弧后必须重新拟合，否则座舱前段会整体变窄
        s.zl=np.interp(x,x[cc],smooth(zl[cc],6)); s.zbelt=float(np.nanmedian(zl)); s.yo,s.yi,s.zu=yo,yi,zu
        # 前后视宽度包络（去掉轮胎）
        F=np.zeros(len(z)); 
        for v in("front","rear"):
            A=s.L_at(v,*np.meshgrid(yy,z,indexing="ij")); b=nd.binary_opening(~isin(A,"bg","wing","mirror","wheel"),np.ones((3,3)))
            f=np.array([(yy[np.where(b[:,j])[0][-1]]-yy[np.where(b[:,j])[0][0]])/2 if b[:,j].sum()>5 else 0 for j in range(len(z))]); F=np.maximum(F,f)
            if v=="front": s.Ztop=np.array([z[np.where(b[i])[0][-1]] if b[i].any() else 0 for i in range(len(yy))])
        s.F=smooth(nd.median_filter(F,7),2)
        self_b=lambda q:np.interp(q,z,s.F); s.bmax=float(s.yB[(x>s.wx[0]+.5)&(x<s.wx[1]-.5)].max())
        i=np.where((z>.25)&(z<s.zbelt-.02))[0]; p=np.minimum(1,s.F/s.bmax); p[:i[0]]=p[i[0]:i[0]+10].max(); sl=(p[i[-1]]-p[i[-1]-14])/.07; sl=np.clip(sl,-.5,0); p[i[-1]:]=p[i[-1]]+sl*(z[i[-1]:]-z[i[-1]]); s.p=smooth(p,2)
        # 收腰：上部相对腰线的内收 g(z)；顶端 10 cm 外推
        hi=H-.11; f0=float(np.polyval(s.pyl,x[f2]).max()); g=np.clip(f0-s.F,0,None); j=np.abs(z-hi).argmin(); sl=(g[j]-g[j-16])/.08; g[j:]=g[j]+sl*(z[j:]-z[j]); m=(z>s.zbelt+.04)&(z<H-.17); u=(z-s.zbelt); A=np.stack([u[m],u[m]**2],1); w=np.linalg.lstsq(A,g[m],rcond=None)[0]
        if w[1]<0: w=np.array([(g[m]*u[m]).sum()/(u[m]**2).sum(),0])
        w[1]=min(w[1],.55); w[0]=((g[m]-w[1]*u[m]**2)*u[m]).sum()/(u[m]**2).sum(); w[0]=max(w[0],.05); up=np.clip(u,0,None); s.g=smooth(w[0]*up+w[1]*up**2,3); s.gfit=(w,float(np.abs(A@w-g[m]).max()))
        cr=[H-s.Ztop[np.abs(np.abs(yy)-q).argmin()] for q in(.2,.35,.5)]; s.rc=float(np.clip(np.median([cr[0]/.04,cr[1]/.1225,cr[2]/.25]),.02,.16))
        # 引擎盖边线与拱度
        hood=isin(T,"hood"); yf=np.array([np.abs(yy[hood[i]]).max() if hood[i].any() else np.nan for i in range(n)]); fr=x>s.ws[1]; q=np.isfinite(yf)&(x>s.ws[1]+.06)&(x<L-.12); s.yf=smooth(np.interp(x,x[q],yf[q]),8) if q.sum()>9 else np.full(n,.65)      # 座舱段沿用根部宽度，不跳变
        hs=isin(S,"hood"); th=np.array([hs[i].sum()*.005 for i in range(n)]); s.cr=smooth(np.where(fr&(x<L-.35),np.clip(th,.0,.10),.03),12); dip=fr&(th<.004)&(x<L-.3); s.dip=smooth(np.where(dip,.04,0),25)
        # 腰线面（座舱段）
        xr,xc=s.bl[0],s.ws[1]; za=s.zT.copy(); i=(x>xr)&(x<xc); w0,w1=s.wspan; kx=[xr,w0+.05,(w0+w1)/2,w1-.3,xc]; kz=[np.interp(xr,x,s.zT)-.01]+[np.interp(q,x,s.zl) for q in kx[1:4]]+[np.interp(xc,x,s.zT)-.012]; kz[1]=min(kz[1],kz[0]+.02) if kz[0]<kz[1] else kz[1]
        from scipy.interpolate import PchipInterpolator as PI
        za[i]=PI(kx,kz)(x[i]) if np.all(np.diff(kx)>0) else np.interp(x[i],sorted(kx),kz); s.zA=smooth(za+.022*sst(xr-.05,xr+.25,x)*(1-sst(xc-.3,xc,x)),6); s.kx,s.kz=kx,kz
        tb=np.abs(yy)<.03; e=np.abs(np.abs(yy)-min(.55,np.nanmedian(yo)-.12)).argmin(); q=g=isin(T,"glass")
        def edge(col,r,last): 
            i=np.where(g[:,col]&(x>r[0]-.35)&(x<r[1]+.35))[0]; return x[i[-1 if last else 0]] if len(i) else (r[1] if last else r[0])
        ye=abs(yy[e]); s.bf=np.clip((s.ws[1]-edge(e,s.ws,1))/ye**2,0,.8); s.br=np.clip((edge(e,s.bl,0)-s.bl[0])/ye**2,-.1,.8)
    def I(s,q,xs,ys):
        """控制线取值：五次 B 样条，控制点数取满足公差的最少值；按 0.5 mm 查表加速"""
        C=s.__dict__.setdefault("_sp",{}); k=(id(xs),id(ys))
        if k not in C:
            from scipy.interpolate import UnivariateSpline as US
            nm=next((n for n,v in s.__dict__.items() if v is ys),None); ov=getattr(s,"ctrl",{}).get(nm)
            if ov is None:
                e=np.minimum(xs-xs[0],xs[-1]-xs)
                tol=.0010+.0014*sst(.10,.45,e)
                # 重画过的保险杠纵剖面有独立站位。保留缓弧的导数变化，避免跨过唇边过拟合。
                if nm=='Xr' and s.k=='e46gtr' and 'rear_profile' in getattr(s,'design',{}):
                    tol=np.full_like(xs,.0005)
                sp=US(xs,ys,w=1/tol,s=len(xs)*1.,k=5)._eval_args
                ov=(sp[0],sp[1][:len(sp[0])-6])
            from scipy.interpolate import BSpline
            B=BSpline(np.asarray(ov[0]),np.asarray(ov[1]),5); t=np.linspace(xs[0],xs[-1],int((xs[-1]-xs[0])/.0005)+1); C[k]=(t,B(t),xs,ys); s.__dict__.setdefault("ctl_used",{})[nm]=(np.asarray(ov[0]),np.asarray(ov[1]))
        return np.interp(q,C[k][0],C[k][1])
    def f(s,x,y,z):
        """近似有符号距离，<0 为车内"""
        if s.k=='e46gtr' and hasattr(s,'design'):
            # 机盖鼻梁的直立段和上弧。侧视确定退距，向前翼子板渐消。
            reach,lo,hi,top,end=s.design.setdefault('nose_draw',[34,482,668,695,805])
            x=x-reach*.001*sst(lo*.001,hi*.001,z)*(1.-sst(top*.001,end*.001,z))*sst(s.L-.648,s.L-.304,x)*(1.-sst(.265,.855,np.abs(y)))
        c=s.c; k=c.get("k",.09); I=s.I; a=np.abs(y); L=s.L; E=.7
        k,kr,join=np.asarray(s.design['rounding'])*.001 if hasattr(s,'design') else (k,c.get('kr',.075),.045)
        xf,xr=I(z,s.z,s.Xf),I(z,s.z,s.Xr)
        if getattr(s,'tail_sweep',None) is not None and s.tail_sweep[0]>0.:
            retreat,span=s.tail_sweep
            xr=xr+retreat*smin((a/span)**2,1.18,.19)
        if getattr(s,'recess',None) is not None:
            from body_design import plate_draw
            xr=xr+plate_draw(s.recess,*np.broadcast_arrays(x,a,z))
        xe=x+(L-xf)*sst(L-E,L-.02,x+(L-xf))-xr*(1-sst(.02,E,x-xr))
        # 轮眉基线、腰线和顶面都在同一连续场求值，投影视角不参与。
        fl=np.zeros_like(xe)
        for w,r in zip(s.wx,s.R):
            rho=np.hypot(xe-w,(z-r)*.95)
            fl=smax(fl,1-sst(r+.055,r+.32,rho),.018)
        b=I(xe,s.x,s.yB)
        ya=b*I(z,s.z,s.p)+(I(xe,s.x,s.yW)-b)*fl
        h=.01
        xc=np.clip(xe,.01,L-.01)
        gx=(I(xc+h,s.x,s.yW)-I(xc-h,s.x,s.yW))/(2*h)
        t=a/I(x,s.x,s.yf)
        cab=sst(s.bl[0]-.1,s.bl[0]+.2,x)*(1-sst(s.ws[1]-.3,s.ws[1]+.05,x))
        cr=I(x,s.x,s.cr)*(1-cab)
        za=I(x,s.x,s.zA)-cr*smin(t*t,1.8,.23)-I(x,s.x,s.dip)*(1-sst(.35,.85,t))
        if hasattr(s,'design'):
            from body_design import shape
            ya,za=shape(s,x,a,z,ya,za)
        d1=(a-ya)/np.sqrt(1+smin(gx*gx,60.,5.))
        d1=smax(d1,np.maximum(xe-L,-xe),.05)
        gz=(I(x+h,s.x,s.zA)-I(x-h,s.x,s.zA))/(2*h); d2=(z-za)/np.sqrt(1+np.minimum(gz*gz,30))
        A=smax(d1,d2,k); A=smax(A,I(x,s.x,s.zB)-z,.03)
        if s.k=='p993' and hasattr(s,'design'):
            # 连续的高翼肩从灯杯向轮眉和机盖过渡，灯罩保留近圆形前投影。
            cy,cz,rad,_,retreat,rake,roll,rise=np.asarray(s.design['headlamp_pod'])*.001
            rear=sst(.20,1.04,L-x)
            width=rise+.049*rear
            sy=a-cy-.020*rear
            sz=z-cz+.037*rear
            # 灯桶下方的冲压面连续落到前杠，避免在主灯下部再冒出半个球面。
            saddle=sz+.73*ramp(-sz,.092)
            shoulder=np.hypot(sy,saddle*1.026)-width
            # 翼肩只属于灯桶：灯杯以下连续收窄，前杠转角交回车身平面控制线，不留侧壁折棱。
            shoulder=shoulder+.62*ramp(cz-.115-z,.17)*(1-sst(.55,.95,L-x))
            lower=ramp(cz-.146-z,.185)
            apron=.61*lower+2.9*lower*lower
            cap=(x-L+retreat+rake*(z-cz)+roll*(a-cy)+apron)/np.sqrt(1+rake*rake+roll*roll)
            pod=smax(cap,shoulder,.052)
            pod=smax(pod,L-1.19-x,.19)
            A=smin(A,pod,.093)
        zt=I(x,s.x,s.zT); hh=np.clip((s.H-zt)/(s.H-s.zbelt),0,1); mid=(s.bl[1]+s.ws[0])/2; xs=x+((s.bf+s.br)*sst(mid-.26,mid+.26,x)-s.br)*a*a*hh**.7
        drop=.9*(ramp(xs-s.ws[1]+.02)+ramp(s.bl[0]+.02-xs)); zb=I(xs,s.x,s.zT)-drop-s.rc*a*a*np.clip(1-hh,0,1); gz=(I(xs+h,s.x,s.zT)-I(xs-h,s.x,s.zT))/(2*h); e1=(z-zb)/np.sqrt(1+gz*gz)
        yb=np.polyval(s.pyl,np.clip(x,s.wspan[0]-.7,s.wspan[1]+.3))-I(z,s.z,s.g); gy=(I(z+h,s.z,s.g)-I(z-h,s.z,s.g))/(2*h); e2=(a-yb)/np.sqrt(1+gy*gy)
        Bm=smax(e1,e2,kr); xx=np.maximum(s.bl[0]-.4-x,x-s.ws[1]-.4); Bm=np.maximum(Bm,xx); Bm=np.maximum(Bm,s.zbelt-.25-z)
        return smin(A,Bm,join)
def ramp(u,w=.20):
    """C3 的渐起斜坡（代替折线 max(u,0)）：风挡根部、后窗根部平顺没入车身，不留沟"""
    t=np.clip(u/w+.5,0,1); return np.where(u>w/2,u,w*t**4*(t*t-3*t+2.5))
def resolve_saddles(field,h):
    """Surface Nets 的格面若四条边都被穿过，会把两片曲面挤到同一条四面共边。
    仅在这些鞍点格面上调整距零最近的采样符号。随后仍投回原连续母面。
    """
    for _ in range(10):
        count=0
        for axis in range(3):
            d=np.moveaxis(field,axis,0)
            q=d<0
            a,b,c,e=q[:,:-1,:-1],q[:,1:,:-1],q[:,1:,1:],q[:,:-1,1:]
            x,y,z=np.nonzero((a!=b)&(a==c)&(b==e))
            if not len(x):continue
            count+=len(x)
            corners=np.array([[0,0],[1,0],[1,1],[0,1]])
            v=d[x[:,None],y[:,None]+corners[:,0],z[:,None]+corners[:,1]]
            ix=np.argmin(abs(v),axis=1)
            j=(x,y+corners[ix,0],z+corners[ix,1])
            # 同时抬高已重判点下一轮的代价，防止在两个相邻格面之间来回振荡。
            d[j]=np.where(d[j]<0,1.,-1.)*(abs(d[j])+.025*h)
        if not count:return
    raise ValueError("采样网格存在未消解鞍点，应提高此处采样率")

def nets(fn,lo,hi,h):
    """naive surface nets + 牛顿投影 → 顶点、四边形（外向逆时针）"""
    ax=[np.arange(l,u+h,h) for l,u in zip(lo,hi)]; F=np.empty([len(a) for a in ax],np.float32); YY,ZZ=np.meshgrid(ax[1],ax[2],indexing="ij")
    for i in range(0,len(ax[0]),16): X=ax[0][i:i+16]; F[i:i+16]=fn(X[:,None,None]+0*YY[None],YY[None]+0*X[:,None,None],ZZ[None]+0*X[:,None,None])
    resolve_saddles(F,h)
    I=F<0; nx,ny,nz=F.shape; cnt=np.zeros((nx-1,ny-1,nz-1),np.int8); P=np.zeros(cnt.shape+(3,),np.float32);
    for d in range(3):
        sl=[slice(None)]*3; a=list(sl); b=list(sl); a[d]=slice(0,-1); b[d]=slice(1,None); fa,fb=F[tuple(a)],F[tuple(b)]; cr=(fa<0)!=(fb<0); t=np.where(cr,fa/np.where(cr,fa-fb,1),0)
        o=[q for q in range(3) if q!=d]
        for i in(0,1):
            for j in(0,1):
                q=[slice(None)]*3; q[o[0]]=slice(i,F.shape[o[0]]-1+i); q[o[1]]=slice(j,F.shape[o[1]]-1+j); c=cr[tuple(q)]; cnt+=c; P[...,d]+=np.where(c,t[tuple(q)],0); P[...,o[0]]+=c*i; P[...,o[1]]+=c*j
    m=cnt>0; idx=-np.ones(cnt.shape,np.int64); idx[m]=np.arange(m.sum()); g=np.argwhere(m); V=np.array(lo)+(g+P[m]/cnt[m][:,None])*h; Q=[]
    for d in range(3):
        o=[(d+1)%3,(d+2)%3]; a=[slice(None)]*3; b=[slice(None)]*3; a[d]=slice(0,-1); b[d]=slice(1,None); c=np.argwhere(I[tuple(a)]!=I[tuple(b)]); c=c[(c[:,o[0]]>0)&(c[:,o[1]]>0)&(c[:,o[0]]<F.shape[o[0]]-1)&(c[:,o[1]]<F.shape[o[1]]-1)]
        ins=I[c[:,0],c[:,1],c[:,2]]; R=[]
        for i,j in((1,1),(0,1),(0,0),(1,0)): e=c.copy(); e[:,o[0]]-=i; e[:,o[1]]-=j; R.append(idx[e[:,0],e[:,1],e[:,2]])
        R=np.stack(R,1); R[~ins]=R[~ins][:,::-1]; Q.append(R)
    Q=np.concatenate(Q); e=h*.3
    for _ in range(4): f0,G=grad(fn,V,e); st=(f0/np.maximum((G**2).sum(1),.15))[:,None]*G; V=V-np.clip(st,-h*.6,h*.6)
    return V,Q
def grad(fn,V,e=.004):
    x,y,z=V.T; g=np.stack([(fn(x+e,y,z)-fn(x-e,y,z)),(fn(x,y+e,z)-fn(x,y-e,z)),(fn(x,y,z+e)-fn(x,y,z-e))],1)/(2*e); return fn(x,y,z),g
if __name__=="__main__":
    import time
    for k in sys.argv[1:]:
        t=time.time(); c=Car(k); V,Q=nets(c.f,(-.06,-c.W/2-.06,.02),(c.L+.06,c.W/2+.06,c.H+.06),.02)
        print(k,"轮心",np.round(c.wx,3),"实测轴距",round(c.wx[1]-c.wx[0],3),"真",c.c["WB"],"腰线",round(c.zbelt,2),"风挡",np.round(c.ws,2),"后窗",np.round(c.bl,2),"侧窗",np.round(c.wspan,2),"弯",np.round((c.bf,c.br),2),"基宽",round(c.bmax,3),"收腰",np.round(c.gfit[0],2),round(c.gfit[1],3),len(V),len(Q),round(time.time()-t,1),"s")
        np.savez(f"/tmp/shell_{k}.npz",V=V,Q=Q)
