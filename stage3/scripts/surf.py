"""整车基准曲面 S(u,v) 及检查。
源 = 约十五条五次 B 样条控制线（顶线、底线、俯视半宽、腰线面、车头车尾轮廓、座舱收腰、引擎盖拱度…）＋少量标量，由 shell.Car.f 组合成分区约束的隐式母面。截面拼接、极值限制与特征线不保证整体 C2。
S(u,v)：u 沿车长（两端转入车头/车尾），v 绕截面从车底中线到车顶中线；取值 = 从脊线沿 (u,v) 方向射线与曲面的交点。
surface.json 保存全部控制点；改控制点后重建，曲面、分件、网格一起更新。"""
import sys,json,os; sys.path.insert(0,"stage3/scripts"); import numpy as np, shell
SC=('rc','bf','br','zbelt','H','W','L')

def drivers(c):
    """记录由少量造型参数拟合出来的线。重建时只失效受本次编辑影响的控制网。"""
    p=c.design
    return dict(plan=p['plan'],flare=p['detail'][0],bonnet=p['bonnet'][:6],
                doors=p['doors'],shoulder=p.get('shoulder'),rear=p.get('rear_profile'),front=p.get('front_profile'))

def save(c,path):
    c.f(np.array([1.,2.]),np.array([.3,.3]),np.array([.5,1.]))
    J=dict(id=c.k,version=3,units='m',degree=5,
           curves={n:dict(knots=np.asarray(t).tolist(),control=np.asarray(a).tolist())
                   for n,(t,a) in c.ctl_used.items()},
           scalars={n:float(getattr(c,n)) for n in SC},plan_side=[float(q) for q in c.pyl],
           hardpoints=dict(wx=[float(x) for x in c.wx],R=[float(x) for x in c.R],
                           ws=[float(x) for x in c.ws],bl=[float(x) for x in c.bl],
                           wspan=[float(x) for x in c.wspan]),
           fitted_from=drivers(c),coachwork_mm=c.design)
    from pathlib import Path
    path=Path(path)
    path.parent.mkdir(exist_ok=True,parents=True)
    path.write_text(json.dumps(J,ensure_ascii=False,indent=1,allow_nan=False)+'\n')
    return J

def load(c,path):
    J=json.load(open(path))
    if J['id']!=c.k or J['degree']!=5:raise ValueError('车型或样条次数错误')
    for n in ('L','H','W'):
        if abs(J['scalars'][n]-getattr(c,n))>1.e-6:
            raise ValueError(n+' 是车辆硬点，请同步调整 car_defs、参考标定与车型档案后重建')
    # 控制点可直接编辑。在 plan、flare 等设计参数更改时，由新约束重拟合对应线，
    # 保留同一文件内所有无关曲线的手工调整。旧 v2 文件缺少快照，沿用直接控制点。
    affected={'plan':['yB','yW','p'],'flare':['yB'],'shoulder':['p'],'bonnet':['yf','cr','dip'],
              'doors':['zA'],'rear':['Xr'],'front':['Xf','zB']}
    live=drivers(c)
    previous=J.get('fitted_from',live)
    renew={line for name,lines in affected.items() if live[name]!=previous.get(name) for line in lines}
    c.ctrl={}
    for name,data in J['curves'].items():
        if name in renew:continue
        t,ctrl=np.asarray(data['knots'],float),np.asarray(data['control'],float)
        if t.ndim!=1 or ctrl.ndim!=1 or len(t)!=len(ctrl)+6 or np.any(np.diff(t)<0) or not np.isfinite(np.r_[t,ctrl]).all():
            raise ValueError(name+' 控制网不合法')
        c.ctrl[name]=(t,ctrl)
    for n in SC:setattr(c,n,float(J['scalars'][n]))
    c.pyl=np.array(J['plan_side'])
    c.__dict__.pop('_sp',None)
    c.__dict__.pop('ctl_used',None)
    return c

def S(c,u,v):
    """u∈[0,1] 车尾→车头，v∈[0,1] 底→顶（左半车）。返回 (点)"""
    u,v=np.broadcast_arrays(np.asarray(u,float),np.asarray(v,float)); a=np.pi*(v-.5); R=.45; x0,x1=R,c.L-R; s=u*(x1-x0+np.pi*R)-np.pi*R/2; th=np.where(s<0,s/R,np.where(s>x1-x0,(s-(x1-x0))/R,0.)); xo=x0+np.clip(s,0,x1-x0); z0=.52
    d=np.stack([np.sin(th),np.cos(th)*np.cos(a),np.cos(th)*np.sin(a)],-1); lo=np.zeros(u.shape); hi=np.full(u.shape,1.6)
    for _ in range(44): t=(lo+hi)/2; f=c.f(xo+d[...,0]*t,d[...,1]*t,z0+d[...,2]*t); lo=np.where(f<0,t,lo); hi=np.where(f<0,hi,t)
    t=(lo+hi)/2; return np.stack([xo+d[...,0]*t,d[...,1]*t,z0+d[...,2]*t],-1)
def continuity(c,n=400000,seed=0):
    """源曲面连续性：在曲面上随机取点，沿随机切向走小步，看位置、法线、法曲率的跳变随步长是否按连续函数衰减"""
    r=np.random.default_rng(seed); u,v=r.random(n//20)*.94+.03,r.random(n//20)*.6+.38; p=S(c,u,v)
    def nr(q): g=shell.grad(c.f,q,.0015)[1]; return g/np.linalg.norm(g,axis=1)[:,None]
    def proj(q):
        for _ in range(4): f0,g=shell.grad(c.f,q,.0015); q=q-(f0/np.maximum((g**2).sum(1),.1))[:,None]*g
        return q
    dist,g0=shell.grad(c.f,p,.0015)
    residual=np.abs(dist)*1000/np.maximum(np.linalg.norm(g0,axis=1),1.e-9)
    N=nr(p); t=np.cross(N,r.normal(size=p.shape)); t/=np.linalg.norm(t,axis=1)[:,None]; K={}
    def curv(q,h): a,b=nr(proj(q+t*h)),nr(proj(q-t*h)); return ((a-b)*t).sum(1)/(2*h)
    out={}
    for h in(.008,.004,.002): out[h]=np.degrees(np.arccos(np.clip((nr(proj(p+t*h/2))*nr(proj(p-t*h/2))).sum(1),-1,1)))
    k0,k1=curv(p,.004),curv(proj(p+t*.004),.004); return dict(参数点数=len(p),G0_方程法向残差mm_最大值=round(float(residual.max()),10),法线角_步长8_4_2mm_99分位=[round(float(np.percentile(out[h],99)),3) for h in out],相邻4mm曲率跳变_1每米_中位_99分位=[round(float(q),3) for q in np.percentile(np.abs(k1-k0),[50,99])])
if __name__=="__main__":
    for k in sys.argv[1:]:
        path=f"Models/Cars/{k}/surface.json"
        if k=="v60":
            from v60 import V60
            c=V60(path)
        else:
            from build_car import master
            c=master(k,path)
        print(k,continuity(c))
