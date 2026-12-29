"""前后围的功能件。蒙皮和内凹件共用裁剪线，金属排管、围圈及扩散器另行安装。"""
import numpy as np
from coach_shapes import TRIM,STEEL,SILVER,RUBBER,loft,sweep,can,casting,mirror
from lamps import surfx
from shell import ID,sst

# 原点仍在车尾地面，尺寸 mm。排气凹位与管口由同一张排布表定位。
OUTLETS={
    'r35':(665,285,155,93,3.2),
    'f40':(0,265,141,56,3.8),
    'p993':(550,191,59,48,2.6),
}

def cut(c,L,x,y,z,nx):
    from panel_layout import FRAME,APRON,rounded_box
    k=c.k
    if k=='r35':
        # V 形大口的中心横梁和下部侧格栅围框。跟随前保险杠整体装拆。
        d=c.L-x
        w=.512-.124*sst(.476,.678,z)
        m=(d<.402)&(z>.188)&(z<.638)&(y<w)&(L==ID['bumper'])
        L[m]=FRAME
        # 四出尾管与中央扩散器是同一黑色下围。外端在圆角处随车侧收束。
        mark=(x<.502)&(y<.851-.11*sst(.21,.49,x))&(z<.403-.039*sst(.57,.841,y))
        L[mark&(L==ID['bumper'])]=FRAME
    if k in OUTLETS:
        cy,cz,w,h,a=OUTLETS[k]
        port=(np.abs((y*1000.-cy)/w)**a + np.abs((z*1000.-cz)/h)**a)<1.
        mask=(x<.33)&port&(nx<-.21)&np.isin(L,[ID['grille'],ID['bumper'],FRAME])
        L[mask]=APRON

def diffuser(c,emit,sport=False):
    """两种赛车的扩散器实际有导流竖片，板件从后口接入底板。"""
    if c.k not in ('e46gtr','r35'):return
    from structure import level
    from partlib import _ext
    if c.k=='e46gtr':
        floor=.114
        height=.245
        stations=(-.613,-.438,-.185,.185,.438,.613)
        width=.602
    else:
        floor=.168
        height=.275
        stations=(-.454,-.301,-.138,.138,.301,.454)
        width=.464
    # CF 延伸版共用原车安装面。替换整件，切勿让原厂和改件两组竖片同时显示。
    material=(.022,.026,.030,.29) if sport else TRIM
    if sport:
        stations=(*stations,0.)
        floor-=.013
    y=np.array(stations)
    x=surfx(c.f,y,y*0+height-.025,c.L,False)
    bottom=level(c,np.full(len(y),.493),y,False)
    for a,b,d in zip(y,x,bottom):
        h=max(.087,d-.012)
        nose=b-(.084 if sport else .045)
        poly=[(nose,floor-.026),(.234,floor-.024),(.504,h),(.473,h+.020),(.233,floor+.059),
              (b+.028,height-.007),(nose+.007,height-.018)]
        emit('Diffuser',*_ext(poly,a-.0045,a+.0045,'CarPart',material,.15))
    y=np.linspace(-width,width,29)
    xf=surfx(c.f,y,y*0+height-.015,c.L,False)
    panel=[]
    for yy,x0 in zip(y,xf):
        if sport:x0-=.036
        # GTR 的两根排气尾管穿过扩散器两侧通道，板在管顶保留隔热空间。
        tunnel=sst(.176,.249,abs(yy))*(1-sst(.373,.448,abs(yy))) if c.k=='e46gtr' else 0.
        h=floor+.026+(height-.039-floor)*tunnel
        tip=height-.024+.010*tunnel
        panel.append([(x0-.038,yy,tip),(x0-.036,yy,height-.008),(x0-.012,yy,height),
                      (x0+.011,yy,height-.011),(.480,yy,h+.008),(.480,yy,h)])
    emit('Diffuser',*loft(panel,material,.15,cap=True,avg=False))

def kit(c,emit):
    k=c.k
    diffuser(c,emit)
    if k=='r35':
        # 下横梁的拖车钩盖，进气口两侧斜撑与风道一起成型。
        x=surfx(c.f,.383,.443,c.L)[0]
        emit('BumperF',*can([x,.383,.443],[1,0,0],[(-.006,.031),(.007,.031),(.008,.028)],TRIM,.17,22))
    if k in OUTLETS:
        # 卷口贴住后围的真实曲面，各条截面从喉口回卷，避免平面框悬在弧面前。
        cy,cz,w,h,a=OUTLETS[k]
        t=np.linspace(0,2*np.pi,57)
        u,v=np.cos(t),np.sin(t)
        sc=(abs(u)**a+abs(v)**a)**(-1/a)
        y=(cy+u*sc*w)*.001;z=(cz+v*sc*h)*.001
        x=surfx(c.f,y,z,c.L,False)
        outline=np.c_[x,y,z]
        if x.min()<-.01:return
        width=.0049 if k=='p993' else .004
        radial=np.c_[0*u,u*sc,v*sc]
        prof=[(1.2,.007),(.93,-.002),(.76,-.005),(-.33,-.005),(-.7,-.002),(-1.0,.013)]
        q=loft(np.stack([outline+width*mult*radial+[d,0.,0.] for mult,d in prof],axis=1),
                    SILVER if k=='p993' else RUBBER,.78 if k=='p993' else .16)
        emit('BumperR',*q)
        if cy:emit('BumperR',*mirror(q))
