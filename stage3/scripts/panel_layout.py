"""在未拆分的车身母面上，以米制三维裁剪线判定零件。只返回物理标签，没有投影视图编号。
来自四视图的遮罩只定义开口（侧窗、格栅、灯具），不决定钣金归属。
"""
import numpy as np
from scipy import ndimage as nd
from scipy.interpolate import CubicSpline, PchipInterpolator
from shell import ID, sst, smax, smin
from body_design import VENTS
import trim_design,arches

# 31 起为有独立部件归属或独立装配表面的开口。与 build_car.LN 保持同步。
COWL,HOODVENT,DECKVENT,FUEL,FRAME,APRON,DECKPLATE,SLOT=range(31,39)
# 风挡上沿、后窗下沿/上沿半宽，后窗下沿和上沿中心线 x（来自俯视和侧视的共同约束）
GLASS = {
 'e46gtr':(555,610,521,590,1186), 'r35':(559,570,522,702,1410),
 'p406':(573,668,590,542,1160),   'r34':(500,630,511,602,1375),
 'supra':(573,604,478,497,1331),  'ae86':(495,586,454,305,953),
 'p993':(509,464,450,826,1405),   'f40':(535,498,472,468,1562),
 'nsx':(538,611,559,1001,1712),  'fd3s':(533,618,477,455,1342),
 'evo9':(590,651,585,452,1020),  'e30m3':(530,617,517,628,1146),
 'golf2':(538,598,470,186,542),  'santana':(544,644,548,646,1201),
}
# 端面装载口半宽 (z,y)。上部跨过组合灯，下部沿内侧灯壳到装载口。
# R34 固定双圆灯、桑塔纳水平短盖、Golf 上掀门均不能把固定灯或灯下填板圈进后盖。
BOOT_EDGE = {
 'e46gtr':[(590,439),(606,471),(647,492),(710,519),(772,528),(878,567),(955,622),(1008,638)],
 'p406':[(634,353),(652,380),(713,536),(758,564),(820,574),(884,609),(939,650),(1005,682)],
 'r34':[(645,349),(665,376),(710,383),(810,389),(870,412),(904,487),(930,573),(990,655)],
 'r35':[(828,378),(858,402),(905,432),(959,484),(993,509),(1035,562)],
 'e30m3':[(567,304),(590,327),(648,334),(721,348),(772,598),(800,621),(964,630)],
 'evo9':[(620,410),(684,444),(723,471),(828,584),(929,650),(1020,676)],
}
# 铰接尾门最外缘的平面控制点（x,半宽），与玻璃内口是不同的曲线。
HATCH = {
 'golf2':[(0,668),(176,659),(360,594),(550,542),(596,515)],
 'ae86':[(0,699),(265,658),(520,605),(775,558),(999,501)],
 'supra':[(0,531),(230,619),(440,681),(760,658),(1125,594),(1370,532)],
 'fd3s':[(0,510),(274,659),(600,719),(999,727),(1260,686),(1405,522)],
}
# 后侧围加油口：x,z,长,高,超椭圆阶次,所在侧（-1 为右，+1 为左）；无法判断的车不盲目加盖。
FILLERS = {
 'r35': (456,783,181,181,2,1), 'r34':(567,802,169,143,5,-1),
 'p406':(695,815,170,137,5,-1), 'ae86':(482,694,155,149,6,-1),
 'e30m3':(627,756,182,132,6,-1), 'santana':(756,813,181,137,7,-1),
 'golf2':(629,806,145,124,5,-1),'supra':(542,796,174,144,5,1),
}
# 侧窗分界的下、上端 x 及半柱宽，细窗框作为真实几何保留。
PILLARS={
 'e46gtr':[(1741,1731,23)], 'p406':[(1332,1298,11),(2091,2040,36)], 'r34':[(1806,1879,17)],
 'supra':[(1556,1697,22)], 'ae86':[(1566,1635,48)],'p993':[(1701,1714,19),(2442,2286,12)],
 'e30m3':[(1819,1848,43)],'evo9':[(1206,1337,10),(2069,2005,35)],
 'golf2':[(1562,1572,47)],'santana':[(1307,1370,27),(2131,2140,39),(2792,2771,11)],
 'r35':[(1687,1910,12)],'f40':[(1821,1916,24),(2566,2447,11)],
}

def rounded_box(x,y,w,h,r):
    q=np.abs(x)-w+r; v=np.abs(y)-h+r
    return np.hypot(np.maximum(q,0),np.maximum(v,0))+np.minimum(np.maximum(q,v),0)-r

def params(k):
    return dict(glass=GLASS[k],pillars=PILLARS.get(k,[]),hatch=HATCH.get(k,[]),
                vents=VENTS.get(k,[]),fuel=FILLERS.get(k))

def profile(knots):
    x,y=np.asarray(knots).T*.001
    f=PchipInterpolator(x,y)
    return lambda t:f(np.clip(t,x[0],x[-1]))

class Layout:
    def __init__(self,c,A):
        self.c,self.A,self.k=c,A,c.k
        self.data=D=c.design
        D.setdefault('openings',params(c.k))
        D.setdefault('trims',trim_design.parameters(c.k))
        o=D['openings']
        rx,ry,cx,f,m,r,d0,d1,nose,h=np.array(D['bonnet'])*.001
        self.rx,self.ry=rx,ry
        self.cross,self.d0,self.d1,self.nose,self.bumper=cx,d0,d1,nose,h
        self.yline=CubicSpline([rx,rx+.30,(rx+c.L)*.5,c.L-.25],[ry,r,m,f],bc_type='natural')
        td=D['doors']; self.sill=td[0]*.001
        self.p0,self.p1=np.array(td[3:5])*.001
        self.d0x,self.d1x=td[1][-1]*.001,td[2][-1]*.001
        self.aft=PchipInterpolator(np.linspace(0.,1.,5),np.asarray(td[1])*.001)
        self.fore=PchipInterpolator(np.linspace(0.,1.,5),np.asarray(td[2])*.001)
        self.four=len(td)==7
        self.deck=D['deck'][0]
        self.rear=profile(D['deck'][-1])
        self.hatch=profile(o['hatch']) if o['hatch'] else None
        self.ws,self.g0,self.g1,self.gx0,self.gx1=np.asarray(o['glass'])*.001
        from greenhouse import Rail,RAILS
        self.rail=Rail(o.setdefault("side_rail",RAILS[c.k]))
        self.pillars=o['pillars']
        self.vent_list=o['vents']
        self.filler=o['fuel']
        from front_intake import ports
        self.mouths=ports(c)
        for mouth in self.mouths:
            if 'bonnet_z' in mouth.spec:self.nose=mouth.spec['bonnet_z']*.001
        if c.k=='f40':
            # 后罩两肩各有一只圆口，按俯视边界在后罩曲面上一次裁剪。
            self.shoulder_caps=np.asarray(o.setdefault('filler_pair',[1109,828,59]))*.001
        # 单一开口来源，永远不把另一视图的涂装或轮廓边线裁成零件。
        self.port={}
        for front in (True,False):
            j=0 if front else 1000
            area=A.lab[j:j+(1000 if front else 1048),2760:]
            mask=(area==ID['grille'])|(area==16)
            if self.k=='ae86' and not front:
                # 黑色后杠的反光压筋不是进气孔。
                mask&=np.abs(np.arange(area.shape[1])[None]-668)<164
            ll,n=nd.label(mask)
            keep=(np.bincount(ll.ravel())>720)
            keep[0]=False
            self.port[front]=np.where(keep[ll],area,0)
    def belt(self,x):
        t=np.clip((x-self.d0x)/(self.d1x-self.d0x),-.55,1.2)
        return (1-t)*self.p0+t*self.p1
    def split(self,z):
        if not self.four:return np.zeros_like(z)
        lo,hi=self.data['doors'][5:]
        return (lo+(hi-lo)*np.clip((z-self.sill)/(self.p1-self.sill),0,1))*.001
    def bonnet(self,x,y):
        # 机盖后沿曲线终点与翼子板/风挡下横梁交点完全相同。
        yb=self.yline(np.clip(x,self.rx,self.c.L-.25))
        if self.k=='r35':
            # GT-R 的机盖侧边折线先向车头内收，进入灯座时曲线外翻，避免在灯座上沿留尖角。
            yb=yb-.041*sst(3.65,4.126,x)+.082*sst(4.13,4.399,x)
        aft=self.cross+(self.rx-self.cross)*(y/self.ry)**2
        f=self.data['bonnet'][3]*.001
        lip=self.d0+(self.d1-self.d0)*np.minimum(y/f,1.25)**2.25
        return yb,aft,lip
    def boot_edge(self,x,z):
        # 沿 z 定义装载口和分灯线，前移至后窗下沿时与后盖上表面宽度平滑汇合。
        if not hasattr(self,'deck_edge'):
            self.deck_edge=profile(self.data.setdefault('boot_edge',BOOT_EDGE[self.k]))
        w=self.deck_edge(z)
        if self.k=='e46gtr':return w+.017*sst(.29,.56,x)
        neck=self.data['deck'][3]*.001
        return w+(neck-w)*sst(.178,self.data['deck'][1]*.001+.035,x)
    def port_limit(self,fr,y,z):
        valid=(z>.115)&(z<(self.nose+.11 if fr else min(self.c.zbelt-.045,.885)))&(np.abs(y)<self.c.W*.469)
        if fr and self.k=='ae86':
            # 两个灯盖之间才是上格栅，外段黑色是可翻转灯盖下的饰条。
            valid&=(z<.547)|((np.abs(y)<.309)&(z<.614))
        if not fr and self.k=='f40':
            valid&=np.abs(y)<.875
        if fr and self.k=='p406':
            valid&=(z<.51)|(np.abs(y)<.364)
        if fr and self.k=='e30m3':
            valid&=z<.686
        if fr and self.k=='santana':
            valid&=z<.731
        return valid
    def classify(self,p,n):
        """每个分区只有一个名称。各边界在母面上切一次，两侧共用交点。"""
        from build_car import HOLE,BLK,SAIL,PIL,PLATE,REC_,DOR,LC,GR
        x,ys,z=p.T; y=np.abs(ys); c=self.c; k=self.k
        d=c.L-x; L=np.full(len(x),ID['quarter'],np.int32)
        wxr,wxf=c.wx; rr,rf=c.R
        bottom=(n[:,2]<-.70)&(z<.34)
        if 'front_profile' in self.data or k in ('nsx','evo9'):
            # 前杠一直回卷至下唇下方，垂向转折处才开始底护板。
            bottom&=(d>.309)|(n[:,2]<-.945)
        side=y>.40
        za=self.belt(x)
        xd=self.fore(np.clip((z-self.sill)/(self.p1-self.sill),0,1))
        xa=self.aft(np.clip((z-self.sill)/(self.p0-self.sill),0,1))
        if self.four:
            xd2=self.split(z)
        else:xd2=np.zeros_like(z)
        # 门顶的折面在玻璃接缝外侧也属于门。转入侧窗前允许窗台横跨近水平的肩面。
        ledge=.032 if k in ('fd3s','supra') else .021
        lower=(z>self.sill)&(z<za+ledge)&side
        door=lower&(x>=xa)&(x<=xd)
        L[door]=ID['door']
        if self.four:L[door&(x<=xd2)]=DOR
        sills=(x>wxr)&(x<wxf)&(z<=self.sill)&side
        L[sills]=ID['skirt']
        D=self.data['deck']; dx0,dx1,b0,b1,h0,h1=np.asarray(D[1:7])*.001
        tail_limit=self.rear(x)
        rb=(x<wxr)&(z<tail_limit)
        if k=='supra':
            # 尾灯间是保险杠覆盖件上缘，不能让固定侧围从两灯间露出孤片。
            rb|=(x<.18)&(y<.50)&(z<=h1)
        L[rb]=ID['bumper']
        if k=='f40':
            # 一条从轮弧连续升至 C 柱的侧缝，经后角横接顶梁；车门后方的进气侧板固定。
            joint=1.180+.39*(z-.570)+.140*sst(.840,1.060,z)
            front_edge=joint+(1.624-joint)*(1-sst(.445,.680,y))
            deck=(x<=front_edge)&(z>tail_limit)
            L[(x>wxr)&(x<xa)&(z<=tail_limit)&side]=ID['skirt']
        else:
            if self.hatch:
                width=self.hatch(x)
                # 上边框贯穿后窗上沿，低处侧切线终止于尾灯。
                top=dx0+(dx1-dx0)*(y/b0)**2
                if k=='golf2':top=dx0-.074*(y/b0)**2
            else:
                width=b1+(b0-b1)*sst(.08,dx0+.07,x)
                top=dx0+(dx1-dx0)*(y/b0)**2
                if k in ('r35','r34','evo9','e46gtr','p406'):
                    width-=np.maximum(0,(h1+.09-z))*.76
                if k in BOOT_EDGE:width=self.boot_edge(x,z)
            dz=h0+(h1-h0)*np.minimum(y/np.maximum(width,.1),1)**3
            if k in ('e46gtr','p406'):
                # 后盖与保险杠在装载口的接触线是同一条曲线，不能夹一条三角形侧围。
                dz=tail_limit
            if k=='golf2':
                # 尾门止于灯下齐平的装载口，横梁固定在白车身。
                dz=np.maximum(dz,.661)
                width=np.minimum(width,.499+.179*sst(.650,.882,z))
            deck=(x<top)&(y<width)&(z>dz)&(x<wxr+.78)
            if self.hatch:deck&=(z>np.maximum(h0,self.c.zbelt-.2))|((x<.4)&(z>h0))
            if k=='nsx':
                # 中置车尾上方的饰板和横向翼座归行李厢盖，止于贯穿尾灯上沿。
                deck|=(x<.20)&(y<.629)&(z>.667)
        L[deck]=ID['trunk']
        # 前翼子板是门前缝、风挡下外角、机盖侧缝、灯口、轮拱和杠缝围出的唯一面板。
        edge,at,lip=self.bonnet(x,y)
        # 由门前上角向内转上肩面，避免出现一条沿法线方向选视图的接缝。
        run=np.clip((z-self.p1)/.074,0,1)
        ydoor=np.polyval(c.pyl,self.d1x)+.075
        run=np.maximum(run,np.clip((ydoor-y)/max(.035,ydoor-self.ry),0,1))
        xpost=self.d1x+(self.rx-self.d1x)*run
        side_boundary=np.where(z<self.p1,xd,xpost)
        upper=(x>=side_boundary)&((y>=edge)|(x>=at))&(z<c.zbelt+.19)
        front=upper|(x>self.cross+.01)
        fender=front&(x>=xd)&~door&~sills
        L[fender]=ID['fender']
        threshold=self.bumper
        if k=='f40':threshold=.339+.075*np.clip(d/.7,0,1)
        elif k in ('nsx','fd3s'):threshold=.36+.05*sst(.25,.69,d)
        elif k=='r35':threshold=.638-.019*sst(.28,.50,d)+.026*sst(.51,.77,d)
        elif k in ('p993','r34','evo9','supra','p406'):
            threshold=self.bumper+.013*(1-sst(.22,.64,d))
        # 机盖唇边内侧以下是前围/前杠。外侧杠缝直接收进灯座，
        # 不让前缘退距继续穿过翼板，也不把车鼻中央切给两侧翼子板。
        bumper=(x>wxf)&((z<threshold)|((y<edge)&((d<lip)|(z<self.nose))))
        if k in ('nsx','fd3s'):
            bumper|=(x>wxf)&(d<np.minimum(lip,.310))&(z<self.nose+.14)
        if k=='nsx':
            # 保险杠的尖端在跳灯外角下方回转；让灯盖外缘与保险杠直交。
            bumper|=(d<.265+.100*sst(.435,.675,y))&(z<self.nose+.118)
        if k=='e46gtr':
            bumper|=(x>wxf)&(z<.515)
        if k=='r35':
            bumper|=(d<.287)&(z<.704)
        if k in ('e30m3','golf2','santana'):
            # 上格栅横贯前围，下边固定于前杠上托架，不允许侧翼板在灯杯之间露出孤岛。
            bumper|=(d<.220+.072*sst(.5,.8,y))&(y<.754)&(z<self.nose)
        if k=='p993':
            # 993 的前盖鼻端窄，前杠沿灯座向两侧回绕。
            split=.598-.061*sst(.384,.510,y)+.006*sst(.68,.83,y)
            bumper=(x>wxf)&(z<split)
            # 前行李厢盖的铰接外壳要在两根灯座中间终止。
            bumper|=(x>wxf)&(y<edge)&(d<lip)
        L[bumper]=ID['bumper']
        hood=(x>=at)&(y<edge)&(d>=lip)&(z>self.nose)&(x>self.rx-.004)
        if k=='e46gtr':
            # 用一条有连续切向的侧缝落到灯口。灯内缘以下才向双肾鼻框收拢。
            # 灯口约束只作用于前缘，不能压缩机盖中段和风挡根部的造型控制值。
            nose_width=.320+.426*np.clip(z-.51,0.,.12)+.303*sst(.581,.674,z)+.18*(1-sst(c.L-.53,c.L-.26,x))
            # 双肾下方留一整条钣金。卷边在两灯内缘下部转向灯座，绝不借用格栅边线。
            bottom_edge=.498+.003*sst(.194,.280,y)+.014*sst(.279,.329,y)
            hood=(x>=at)&(y<edge)&(d>=lip)&(z>bottom_edge)&(x>self.rx-.004)
            hood&=y<smin(edge,nose_width,.038)
            L[(z<.515)&(x>wxf)]=ID['bumper']
        if k=='f40':
            # 前翻罩从左右轮眉一直包到底部水平结合线，下面是裙板与前保险杠。
            hood=fender&(z>threshold)
            L[fender&~hood]=np.where(x[fender&~hood]>wxf,ID['bumper'],ID['skirt'])
        L[hood]=ID['hood']
        # 下横梁与防火墙盖板归白车身。风挡、后风挡用明确的玻璃口，不越过钣金边界。
        launch=c.ws[0]-.185*y*y
        w0=launch; w1=at-(.037 if k in ('golf2','ae86','santana','nsx') else .022)
        frac=np.clip((x-w0)/np.maximum(w1-w0,.3),0,1)
        toe,bow={'f40':(.054,.014),'r35':(.034,.012),'santana':(.039,.006),
                 'ae86':(.026,.015)}.get(k,(.019,.021))
        vlim=self.ws+(self.ry-toe-self.ws)*frac+bow*4*frac*(1-frac)
        cut=smax(smax(w0-x,x-w1,.025),y-vlim,.066)
        # 后窗曲线与后盖上沿共用横向弧度；掀背车窗洞须位于尾门框内。
        gl=self.gx0+(dx1-dx0)*(y/b0)**2+.005 if not self.hatch else self.gx0+min(.36,max(-.07,c.br))*y*y
        if k=='f40':gl=.467+.3*y*y
        gt=self.gx1+.09*y*y
        if self.hatch: gt=np.minimum(gt,top-.028)
        frac=np.clip((x-gl)/np.maximum(gt-gl,.25),0,1)
        gw=self.g0+(self.g1-self.g0)*frac+(.009 if k=="santana" else .018)*4*frac*(1-frac)
        if self.hatch: gw=np.minimum(gw,self.hatch(x)-.034)
        if k=='fd3s':gw=np.minimum(self.hatch(x)-.032,gw+.096*4*frac*(1-frac))
        if k=='f40':gw=.432+.136*np.sin(frac*np.pi)
        cutr=smax(smax(gl-x,x-gt,.022),y-gw,.071)
        roof=(z>c.zbelt-.127)&(n[:,2]>-.1)
        # 侧窗在侧面轮廓内一次开孔；上缘未使用俯视投影，避免 C 柱被切断。
        win=self.rail.opening(x,y,z,za,cut,cutr,c)
        wing=side&(n[:,1]*np.sign(ys)>.17)&(win<0)
        pillars=[]
        for x0,x1,b in self.pillars:
            xp=(x0+(x1-x0)*np.clip((z-za)/max(.15,c.H-c.zbelt-.06),0,1))*.001
            pillars.append(xp)
            wing&=np.abs(x-xp)>b*.001
        from door_trim import FRAMED
        if k in FRAMED:
            # 有框车门按最外圈窗槽和 B 柱中线一体冲压，窗台下不留下固定车身窄条。
            # 门上的三角窗与主玻璃之间是同一扇门的导轨。后侧围固定窗独立。
            tail=pillars[0] if k not in ('evo9','p406') else self.d0x
            surround=(win<.029)&(z>=za)&(x>=tail)&(x<=self.d1x)&side
            L[surround]=ID['door']
            if self.four:L[surround&(x<pillars[1])]=DOR
        if k=='r35':
            # 前角折入机盖根部的这一段仍为上窗台。
            L[(x>self.d0x)&(x<self.d1x)&(z>za-.006)&(z<za+.026)&side]=ID['door']
        L[wing]=ID['glass']
        L[roof&(cut<0)]=ID['glass']
        L[roof&(cutr<0)]=ID['glass']
        cowl=(x>=w1)&(x<at)&(y<vlim)&roof
        L[cowl]=COWL
        if k=='r35':
            # A 柱黑饰落在固定车身一侧。涂装不能在翼板后缘切出尖角。
            L[roof&~wing&(x<at)&(cut>0)&(cut<.066)&(y>vlim-.065)&(z>za+.027)&(L==ID['quarter'])]=PIL
        if k=='f40':
            # 透明后罩左右连成一件。百叶排热槽穿透中部，沿中脊和两侧保留支承。
            for a in np.arange(.586,1.53,.126):
                w=.387+.113*np.sin((a-.467)/1.09*np.pi)
                slit=rounded_box(x-a-.052*y*y,y-w*.5-.011,.025,w*.5-.022,.012)
                L[roof&(cutr<0)&(slit<0)]=SLOT
        # 进气、牌照及灯组独立裁剪；以主开口视图定义，按三维范围限制，避免投影穿至另一面。
        for fr in (True,False):
            if fr and self.mouths:continue
            m=((d<.58)&(n[:,0]>.36)) if fr else ((x<.46)&(n[:,0]<-.36))
            m&=self.port_limit(fr,y,z)
            j=np.flatnonzero(m)
            v=2 if fr else 3
            q,r=self.A.px(np.full(len(j),v),p[j])
            port=self.port[fr]
            u=port[np.clip((r-(0 if fr else 1000)).astype(int),0,len(port)-1),np.clip(q.astype(int)-2760,0,port.shape[1]-1)]
            ii=j[u!=0]; isplate=u[u!=0]==PLATE
            L[ii]=np.where(isplate,PLATE,ID['grille'])
            if not fr:L[ii[deck[ii]&isplate]]=DECKPLATE
        for xc,yc,wx,wy,rot,rad,num in self.vent_list:
            a=(x-xc*.001); b=(y-yc*.001)
            th=np.radians(rot); ct=np.cos(th);st=np.sin(th)
            u,v=a*ct+b*st,-a*st+b*ct
            if k in ('r35','f40'):
                m=trim_design.polycut(u,v,[(-wx,-wy),(-wx,wy),(wx,.20*wy),(wx,-.20*wy)],rad)<0
            else:
                m=rounded_box(u,v,wx*.001,wy*.001,rad*.001)<0
            L[m&(L==ID['hood'])]=HOODVENT
            L[m&(L==ID['trunk'])]=DECKVENT
        if k=='p993':
            L[(rounded_box(x-GR[0],y,GR[1],GR[2],.045)<0)&(z>.6)]=REC_
            cy,cz,r=np.asarray(c.design['headlamp_pod'][:3])*.001
            L[(d<.530)&(np.hypot(y-cy,z-cz)<r+.003)]=HOLE
        if k=='f40':
            q,r,rad=self.shoulder_caps
            L[((x-q)**2+(y-r)**2<rad**2)&(z>.773)&(L==ID['trunk'])]=FUEL
        if self.filler:
            a,b,w,h,e,s=self.filler
            fuel=(np.abs((x-a*.001)/(.0005*w))**e+np.abs((z-b*.001)/(.0005*h))**e)<1
            L[fuel&(L==ID['quarter'])&(ys*s>.54)]=FUEL
        trim_design.cut(p,n,L,self.data['trims'])
        from fascia_detail import cut as fascia
        fascia(c,L,x,y,z,n[:,0])
        L=self.A.lampkey(p,L,n)
        if k in ('e46gtr','p406'):
            # 外尾灯和内尾灯的分界是后盖侧缝。透明分色边界不得改变灯壳归属。
            from build_car import LR,LR2,LC2,LA,LA2
            m=(x<.410)&np.isin(L,[LR,LR2,LC,LC2,LA,LA2])
            trunk=y<self.boot_edge(x,z)
            clear=np.isin(L,[LC,LC2])
            amber=np.isin(L,[LA,LA2])
            L[m]=np.where(trunk,np.where(clear,LC2,np.where(amber,LA2,LR2)),
                                  np.where(clear,LC,np.where(amber,LA,LR)))[m]
        L[bottom]=BLK
        if self.mouths:
            front=np.flatnonzero((d<.590)&(n[:,0]>.10)&(z<.92)&(z>.064))
            for port in self.mouths:
                cut=front[port.cut(ys[front],z[front])]
                L[cut]=HOLE
        for ax in (0,1):
            L[(arches.distance(c,ax,x,z)<0)&(y>.35)]=HOLE
        return L
