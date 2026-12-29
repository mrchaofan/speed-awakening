"""肩线数值拟合。前、后参考轮廓 → 5 个控制站的单侧内收量，写回 surface.json 的 coachwork_mm.shoulder。
两视图取较宽者为目标，避免跟随单张参考的误差。窗台处保留玻璃外侧的肩台。只调曲面控制量，不碰网格。
用法 .venv/bin/python stage3/scripts/shoulder_fit.py [--write] 车型..."""
import sys;sys.path.insert(0,"stage3/scripts")
import json
import numpy as np
from PIL import Image
from scipy.optimize import least_squares
import body_design,partcheck,shell

# 轮胎满行程顶面高度（m，装配检查实测再留余量）。其下不收窄，保住轮拱与内衬间隙
CLEAR=dict(e46gtr=.765,fd3s=.700,nsx=.756,p993=.740,ae86=.640)

def target(k,car,ppm=256):
    im=np.asarray(Image.open(f'stage3/ref/v_{k}.png').convert('RGB'))
    w=int(5.28*ppm)//2;h=round(1.75*ppm);c=(car.L/2,0,.74)
    u=(np.arange(w)-(w-1)/2)/ppm;z=.74-(np.arange(h)-(h-1)/2)/ppm;T=[]
    for v in ('front','rear'):
        lab=partcheck.reference(car,im,v,(w,h),c,ppm)[1]
        m=(lab>0)&~np.isin(lab,[shell.ID['mirror'],shell.ID['wing']])
        T.append([(u[j[-1]]-u[j[0]])/2 if len(j:=np.flatnonzero(r))>4 else np.nan for r in m])
    return z[::-1],np.nanmax(T,0)[::-1]

def silhouette(c,zs):
    x=np.linspace(.35,c.L-.35,64);X,Z=np.meshgrid(x,zs,indexing='ij')
    lo=np.full(X.shape,.3);hi=np.full(X.shape,1.15)
    for _ in range(13):
        m=(lo+hi)/2;q=c.f(X,m,Z)<0;lo=np.where(q,m,lo);hi=np.where(q,hi,m)
    return lo.max(0)

def fit(k):
    from build_car import master
    path=f'Models/Cars/{k}/surface.json';J=json.load(open(path));D=J['coachwork_mm'];D.pop('shoulder',None)
    ref=shell.Car(k);zr,tr=target(k,ref);c=master(k,path);c.ctrl.pop('p',None)
    b=c.zbelt;h=np.array([b-.32,b-.21,b-.12,b-.04,b+.06]);zc=CLEAR.get(k)
    if zc:h=np.r_[zc,zc+(b+.06-zc)*np.array([.25,.5,.75,1.])]
    zs=np.arange(b-.34,b+.035,.015)
    goal=np.interp(zs,zr[np.isfinite(tr)],tr[np.isfinite(tr)])
    # 先还原未收肩的基准，防止重复拟合叠加
    fresh=shell.Car(k);body_design.set_master(fresh,D);base=fresh.p.copy()
    mid=(c.wspan[0]+c.wspan[1])/2;ledge=np.interp(mid,c.x,c.yB)-(np.polyval(c.pyl,mid)+.022)
    cap=float(np.clip(ledge,.012,.115))
    def apply(q):
        s=np.r_[0,np.cumsum(q)];c.p=base-body_design.shoulder_inset(c,[[a*1000,d*1000] for a,d in zip(h,s)]);c.__dict__.pop('_sp',None);return s
    def res(q):
        s=apply(q);r=silhouette(c,zs)-goal
        return np.r_[np.where(r<0,r*1.6,r),.25*np.diff(q),4*max(0,s[-2]-cap)]
    r0=silhouette((apply(np.zeros(4)),c)[1],zs)-goal
    o=least_squares(res,np.full(4,.008),bounds=(0,.06),diff_step=.02,x_scale=.02,max_nfev=14)
    s=apply(o.x);r1=silhouette(c,zs)-goal
    st=[[round(a*1000),round(d*1000,1)] for a,d in zip(h,s)]
    rms=lambda r:round(float(np.sqrt((r**2).mean())*1000),1)
    return k,st,dict(rms=[rms(r0),rms(r1)],worst=[round(float(r.max()*1000),1) for r in (r0,r1)],under=[round(float(r.min()*1000),1) for r in (r0,r1)],cap=round(cap*1000))

if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    a=[q for q in sys.argv[1:] if q!='--write'] or [k for k in shell.C if k!='v60']
    with ProcessPoolExecutor(5) as ex:
        for k,st,r in ex.map(fit,a):
            print(k,st,r,flush=True)
            if '--write' in sys.argv and r['rms'][1]<r['rms'][0]-2:
                p=f'Models/Cars/{k}/surface.json';J=json.load(open(p));J['coachwork_mm']['shoulder']=st
                open(p,'w').write(json.dumps(J,ensure_ascii=False,indent=1)+'\n')
