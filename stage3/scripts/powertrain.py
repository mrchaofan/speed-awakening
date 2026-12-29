"""机舱可见结构。按档案选择直列、V 型、水平对置或转子、纵置或横置。
安装点由同车的舱口硬点求值。内管路、卡箍、线束和附件外形为布置示意。
"""
import numpy as np
from coach_shapes import (can,casting,loft,spline,sweep,transformed,mirror,STEEL,TRIM,RUBBER,SILVER)
from structure import bounds,axle_width,level
from assemble import SPEC
from scipy.spatial.transform import Rotation

# 布置、气缸/转子数、横置、置后、增压器数；与车辆档案发动机代码对应。
LAYOUT={
    'e46gtr':('V',8,False,False,0), 'e30m3':('I',4,False,False,0),
    'p406':('V',6,True,False,0),    'nsx':('V',6,True,True,0),
    'f40':('V',8,False,True,2),    'p993':('flat',6,False,True,0),
    'r35':('V',6,False,False,2),   'r34':('I',6,False,False,2),
    'supra':('I',6,False,False,2), 'ae86':('I',4,False,False,0),
    'santana':('I',4,False,False,0),'golf2':('I',4,True,False,0),
    'fd3s':('rotor',2,False,False,2),'evo9':('I',4,True,False,1),
    'v60':('I',4,True,False,1)
}
OXIDE=(.32,.021,.012,.43)
ALLOY=(.29,.31,.33,.37)
BLACK=(.030,.031,.033,.36)
HARD=(.055,.057,.062,.29)
FILL=(.36,.315,.19,.51)
YELLOW=(.77,.48,.022,.31)
def rotation(axis,angle):
    return Rotation.from_euler(axis,angle,degrees=True).as_matrix()

def engine(c,k):
    layout,n,trans,rear,turbo=LAYOUT[k]
    cab_r,cab_f=bounds(c)
    # 局部 X 沿曲轴指向附件，Y 跨缸列，Z 朝上。后置 993 附件端朝后。
    x0,x1=(.242,cab_r-.052) if rear else (cab_f+.050,c.L-.338)
    w=c.wx[0 if rear else 1]
    x={'p993':.624,'nsx':1.221,'f40':1.044}.get(k,w+(.025 if trans else .012))
    width=axle_width(c,0 if rear else 1)
    banks=2 if layout in ('V','flat') else 1
    count=n//banks
    length=min(.620,.085*count+.104 if layout!='rotor' else .379)
    ht= .206 if trans else length*.5
    x=float(np.clip(x,x0+ht+.025,x1-ht-.039))
    a=np.linspace(x-ht-.05,x+ht+.05,9)
    lim=np.minimum(level(c,a,0),level(c,a,min(.349,width-.042)))
    ceiling=min(float(lim.min())-.064, (.772 if rear else c.zbelt-.056))
    if k=='p993':ceiling=.639
    if k=='f40':ceiling=.746
    if k=='nsx':ceiling=.706
    floor=float(np.max(level(c,a,.28,False)))+.047
    height=ceiling-floor
    z=ceiling-.102
    base=np.array([x,0.,z])
    R=rotation('z',90 if trans else 180 if k=='p993' else 0)
    out=[]
    def add(q):out.append(transformed(q,R,base))
    def both(q):
        add(q);add(mirror(q))
    # 双层曲轴箱，附件端的皮带轮和外围皮带用旋转截面生成。
    block_w=.345 if layout=='V' else .325 if layout=='flat' else .262
    hb=max(.097,height-.143)
    add(casting([0,0,-hb*.5-.012],[length,block_w,hb],.042,ALLOY,.6))
    add(casting([-.026,0,-hb-.015],[length*.85,block_w*.93,.052],.026,TRIM,.41))
    for yy,zz,rr in [(0,-.114,.054),(-.077,-.029,.034),(.071,-.033,.036)]:
        add(can([length*.5,yy,zz],[1,0,0],[(.000,rr),(.013,rr),(.015,.68*rr),(.023,.55*rr)],STEEL,.82,16))
    for a,b in [((-.084,-.007),(.085,-.007)),((.095,-.036),(.03,-.152)),((-.096,-.039),(-.03,-.152))]:
        add(sweep([[length*.5+.011,*a],[length*.5+.011,*b]],.005,RUBBER,.0,n=6))
    if layout in ('I','V'):
        cam=OXIDE if k in ('ae86','evo9','r34','f40','nsx') else BLACK
        if k in ('e30m3','santana','golf2'):cam=ALLOY
        for bank in ([-1,1] if banks==2 else [1]):
            center=bank*.137 if banks==2 else 0.
            cover_w=.133 if banks==2 else .155
            # 缸盖与密封垫，V 型向外倾斜。
            tilt=rotation('x',-bank*24 if banks==2 else 0)
            def head(q):add(transformed(q,tilt,[0,center,0]))
            for ch,hd,sz,clr,metal in [(-.036,.064,1.14,STEEL,.70),(.000,.009,1.105,RUBBER,0.),(.027,.051,1.0,cam,.26)]:
                head(casting([0,0,ch],[length-.007,cover_w*sz,hd],.016,clr,metal))
            for s in (-1,1):
                head(casting([0,s*cover_w*.321,.050],[length-.028,.026,.016],.010,cam,.29))
            for j,sx in enumerate(np.linspace(-length*.398,length*.398,count)):
                for s in (-1,1):
                    head(can([sx,s*cover_w*.425,.052],[0,0,1],[(0,.0063),(.006,.0063)],SILVER,.82,6))
                head(casting([sx,0,.052],[.032,.036,.014],.008,BLACK,.15,n=3))
                p=[[sx,0,.058],[sx+.010,.04*bank,.067],[sx+.018,bank*.083,.062],[sx+.018,bank*.097,.036]]
                head(sweep(spline(p,7),.004,TRIM,0.,n=6))
                # 一缸一支进气歧管。气道入口沿稳压箱纵向分布。
                v=bank if banks==2 else 1.
                p=[[sx,center-v*.049,-.030],[sx-.008,center-v*.079,.018],
                   [sx-.006,v*.037 if banks==2 else -.123,.051],[sx,v*.025 if banks==2 else -.188,.018]]
                add(sweep(spline(p,11),.023,SILVER if k in ('e46gtr','f40','e30m3','r35') else HARD,.63,n=8))
                p=[[sx,center+v*.036,-.068],[sx,center+v*.078,-.069],[sx-.02,center+v*.113,-.110],
                   [sx*.3+.10,center+v*.128,-.163]]
                add(sweep(spline(p,9),.015,ALLOY,.68,n=7))
            if bank==1:
                head(can([-length*.337,.036,.055],[0,0,1],[(0,.023),(.016,.025),(.020,.021)],RUBBER,0.,16))
                head(casting([-length*.337,.036,.077],[.033,.010,.005],.003,YELLOW,.14,n=2))
        my=0 if banks==2 else -.177
        mz=.068 if banks==2 else .018
        add(casting([0,my,mz],[length*.88,.113,.061],.048,HARD if k not in ('r35','f40') else ALLOY,.43))
        for j in np.linspace(-.34,.34,5):
            add(casting([length*j,my,mz+.031],[.008,.095,.008],.003,STEEL,.57,n=2))
        # 增压车型冷侧管路。普通进气车型连接空气滤清器。
        if trans:
            p=[[length*.42,my,mz],[length*.53,my,.028],[length*.58,-.112,.011],[length*.59,-.228,-.036]]
        else:
            s=1 if banks==2 else -1
            a=min(width-.085,.291)
            p=[[length*.42,my,mz],[length*.50,my+.038*s,mz-.016],[length*.51,s*a*.77,.002],[length*.43,s*a,-.058]]
        add(sweep(spline(p,16),.032,RUBBER,.09,10))
        for i in (2,11):
            v=spline(p,16)
            add(can(v[i],v[i+1]-v[i-1],[(-.004,.033),(.004,.033)],SILVER,.84,12,cap=False))
        if k=='v60':
            # B 系列上部一体吸声罩，保留加注口位置。
            add(casting([.055,0,.085],[.369,.297,.026],.038,TRIM,.08))
            for dy in (-.093,-.056,-.019,.018):
                add(casting([.044,dy,.098],[.248,.007,.006],.003,STEEL,.25,n=2))
    elif layout=='flat':
        # 993：水平对置两侧缸组、曲轴箱上风扇与斜向进风蜗壳。
        both(casting([-.04,.195,-.086],[.415,.201,.158],.045,ALLOY,.63))
        for i in np.arange(-.20,.157,.033):
            both(casting([i,.203,-.063],[.011,.20,.096],.005,STEEL,.63,n=2))
        add(can([.089,0,-.023],[1,0,0],[(-.19,.09),(-.07,.131),(0,.128),(.014,.124)],TRIM,.47,24))
        add(can([.115,0,-.023],[1,0,0],[(-.018,.041),(.024,.038),(.029,.022)],ALLOY,.72,20))
        for ang in np.arange(0,360,30):
            add(transformed(casting([0,.075,0],[.015,.082,.012],.005,SILVER,.65,n=3),rotation('x',ang),[.111,0,-.023]))
        for i in (-.16,-.06,.04):
            both(sweep(spline([[i,.064,-.031],[i,.154,.045],[i,.223,.016],[i,.234,-.073]],11),.024,ALLOY,.63))
        add(casting([-.12,0,.053],[.178,.25,.079],.034,BLACK,.09))
    else:
        # 13B 双转子：并置的壳体、端板和弯曲进气管。
        for s in (-1.,1.):
            add(can([s*.073,0,-.064],[1,0,0],[(-.057,.141),(-.049,.146),(.050,.146),(.058,.141)],ALLOY,.68))
        for q in (-.139,0,.139):
            add(can([q,0,-.064],[1,0,0],[(-.012,.15),(.012,.15)],STEEL,.74))
        for q in (-.10,-.04,.034,.10):
            add(sweep(spline([[q,-.16,-.046],[q,-.133,.077],[q,.036,.087],[q,.124,.027]],12),.022,ALLOY,.65))
        add(casting([0,-.165,.016],[.335,.082,.101],.038,TRIM,.32))
    # 压气机外壳及其出口。双涡轮直六沿同侧排列，V 型分列两边。
    for j in range(turbo):
        sx=(j-.5)*.195 if banks==1 and turbo>1 else -.068
        sy=(1 if j==0 or banks==1 else -1)*min(width-.10,block_w*.5+.113)
        g=np.array([sx,sy,-.112])
        add(can(g,[1,0,0],[(-.045,.042),(-.02,.075),(.016,.074),(.031,.041),(.067,.033)],ALLOY,.63,14))
        add(sweep(g+np.array([[0,0,.033],[0,.027,.066],[.035,.034,.097],[.127,.017,.11]]),.024,STEEL,.69))
    if k=='f40':
        # 透明百叶下可见的双中冷器及风道。
        for y in (-.361,.361):
            add(casting([0,y,.025],[.451,.159,.142],.028,STEEL,.75))
            for i in np.linspace(-.172,.172,15):
                add(casting([i,y,.098],[.010,.140,.014],.004,SILVER,.72,n=2))
            add(sweep(spline([[.202,y,.060],[.295,y,.015],[.319,y*.67,.014],[.215,y*.36,.007]],13),.035,ALLOY,.78))
    # 散热、蓄电及加注附件按车辆坐标装在固定车架。
    if not rear:
        # 横置散热器不能跨入跳灯电机及灯井。
        radiator=c.L-(.372 if k=='ae86' else .278)
        core=min(width,{'ae86':.364,'fd3s':.486,'e46gtr':.420}.get(k,1.))
        top=float(np.min(level(c,radiator,np.array([0.,width*.81]))))-.097
        bottom=float(level(c,radiator,0.,False))+.059
        out.append(casting([radiator,0,(bottom+top)*.5],[.051,core*1.76,top-bottom],.013,BLACK,.42))
        from heat_exchanger import tubes
        out.extend(tubes(radiator+.026,0.,bottom,top,core*.85))
        for yy in np.linspace(-core*.83,core*.83,21):
            out.append(casting([radiator-.025,yy,(bottom+top)*.5],[.012,.009,top-bottom-.015],.004,ALLOY,.57,n=2))
        if k in ('e46gtr','e30m3','r34','r35','supra','evo9','fd3s','ae86'):
            xt=w-.082
            yt=width+.046
            h=float(level(c,xt,yt))-.069
            h=min(h,float(level(c,xt-.060,yt+.072))-.031)
            for s in (-1,1):
                out.append(can([xt,s*yt,h],[0,0,1],[(-.086,.081),(-.017,.081),(-.006,.070),(0,.047)],STEEL,.59,18))
                for angle in np.arange(0,6,2.0943951):
                    out.append(can([xt+.061*np.cos(angle),s*yt+.061*np.sin(angle),h],[0,0,1],[(-.015,.008),(.006,.008)],SILVER,.78,6))
            path=[[xt,-yt,h],[xt-.075,-yt*.70,h+.022],[xt-.091,0,h+.026],[xt-.075,yt*.70,h+.022],[xt,yt,h]]
            out.append(sweep(spline(path,24),.014,OXIDE if k in ('e46gtr','evo9','r34') else SILVER,.58,n=10))
        bx=cab_f+.159
        by=width-.096
        bz=float(level(c,bx,by))-.158
        out.append(casting([bx,by,bz-.055],[.169,.146,.155],.017,BLACK,.06))
        out.append(casting([bx,by,bz+.027],[.175,.151,.017],.010,TRIM,.18))
        for sign in (-1,1):
            out.append(can([bx-.049,by+.044*sign,bz+.035],[0,0,1],[(0,.011),(.018,.012)],SILVER,.77,9))
            out.append(sweep(spline([[bx-.049,by+.044*sign,bz+.050],[bx-.068,by+.078*sign,bz+.059],
                           [bx-.084,by+.095*sign,bz-.014],[bx,by+.105*sign,bz-.063]],10),.0055,OXIDE if sign>0 else RUBBER,0,n=7))
        out.append(can([bx,-by,bz],[0,0,1],[(-.107,.053),(-.054,.072),(.004,.069),(.034,.039)],FILL,.04,14))
        out.append(can([bx,-by,bz],[0,0,1],[(.032,.03),(.045,.031),(.052,.028)],RUBBER,.0,12))
        for s in (-1,1):
            xx=base[0]+(.137 if trans else .175)
            p=[[radiator-.017,s*width*.66,top-.048],[radiator-.091,s*width*.62,top-.038],
               [xx+.087,s*width*.61,z-.113],[xx,s*.212,z-.102]]
            out.append(sweep(spline(p,14),.018,RUBBER,.07))
    return out
