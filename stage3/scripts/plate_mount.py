"""前牌照托架。独立冲压件与两个紧固座，沿参考图的真实安装位置放样。
宽、高、中心、固定孔位置以 mm 表示。车库模型不印车牌号码。"""
import numpy as np
from front_intake import depth,unit
from coach_shapes import loft,can,STEEL,RUBBER
from lamps import rr

# (横向中心，中心高度，宽，高，安装横梁高度，两安装座偏移，安装总成)
SCHEDULE={
    'r35':[0,447,372,171,462,127,'BumperF'],
    'r34':[0,403,363,173,481,121,'BumperF'],
    'supra':[0,412,385,171,409,136,'BumperF'],
    'ae86':[0,289,344,181,238,123,'BumperF'],
    'p993':[0,375,569,125,369,185,'BumperF'],
    'f40':[0,151,352,129,132,119,'BumperF'],
    'nsx':[0,284,376,173,262,141,'Intake'],
    'fd3s':[0,311,353,190,373,122,'BumperF'],
    'evo9':[594,352,330,174,441,115,'BumperF'],
    'e30m3':[0,359,585,138,349,204,'BumperF'],
    'golf2':[0,383,550,133,380,188,'BumperF'],
    'santana':[0,394,523,141,393,182,'BumperF'],
    'p406':[0,402,568,124,410,194,'BumperF'],
    'v60':[0,391,554,130,407,192,'BumperF']
}

def install(c,emit):
    design=c.coach if c.k=='v60' else c.design
    spec=design.setdefault('front_plate',SCHEDULE.get(c.k))
    if not spec:return {}
    cy,cz,w,h,bar,hole=np.asarray(spec[:6])*.001
    a,b=np.meshgrid(np.linspace(-w*.5,w*.5,15),np.linspace(-h*.5,h*.5,8))
    ab=np.c_[a.ravel(),b.ravel()]
    xf=depth(c,cy+ab[:,0],cz+ab[:,1])
    plane=np.linalg.lstsq(np.c_[ab,np.ones(len(xf))],xf,rcond=None)[0]
    ky,kz=np.clip(plane[:2],[-.73,-.16],[.73,.16])
    x0=(xf-ab@[ky,kz]).max()+.019
    def plane_at(y,z):return x0+(y-cy)*ky+(z-cz)*kz
    def send(piece):
        m,v,n,u,f,col=piece
        v=v.copy();n=n.copy()
        v[:,0]+=plane_at(v[:,1]+cy,v[:,2]+cz)
        v[:,1:]+=[cy,cz]
        n[:,1]-=ky*n[:,0]
        n[:,2]-=kz*n[:,0]
        emit('PlateF',m,v,unit(n),u,f,col)
    def frame(rows,rgb,metal):
        section=[]
        for d,border,r in rows:
            q=rr(w-.002*border,h-.002*border,.001*r,n=7)
            section.append(np.c_[np.full(len(q),d*.001),q])
        send(loft(section,rgb,metal,cap=True,cap_axis=(1,0,0)))
    frame([(-14.,4.,12.),(-11.,.8,11.),(-6.,0.,11.),(-.5,.3,10.),(1.2,1.,10.),
           (1.6,5.,9.),(.5,6.2,8.)],(.019,.021,.024,.46),.085)
    frame([(.3,6.,7.),(1.3,6.,7.),(2.7,7.,6.),(3.,9.,5.),(2.4,10.,5.)],(.037,.039,.042,.34),.35)
    for sign in (-1.,1.):
        # 与前围的两个硬点连接。侧置牌照在上端有一段伸到保险杠的折角。
        y=sign*hole
        head=np.array([0.,y,h/2-.019])
        send(can(head,[1.,0.,0.],[(.0019,.0052),(.0035,.0057),(.0051,.0042)],STEEL,.7,n=16))
        send(can(head,[1.,0.,0.],[(.005,.0025),(.00535,.0022)],RUBBER,.15,n=6))
        end=depth(c,cy+y,bar).item()-x0-ky*y-kz*(bar-cz)
        if spec[6]=='Intake':end-=.031
        # 固定耳与前围卡槽有 2 mm 的装入量。
        end-=.005 if c.k=='r35' else .002
        start=np.clip(bar-cz,-h/2+.015,h/2-.015)
        section=[]
        for x,z in [(-.011,start),(-.016,start),(min(-.017,end+.006),bar-cz),(min(-.018,end),bar-cz)]:
            section.append(np.c_[np.full(12,x),rr(.034,.013,.004,3)+[y,z]])
        send(loft(section,RUBBER,.18,cap=True))
    return {'PlateF':spec[6]}
