"""构件库：墙体开间（窗/空调/防盗窗/阳台/店面）、屋顶杂物、路灯、招牌、树、轨道梁墩、列车。"""
import math
from meshlib import *
rng=np.random.default_rng(11); PARTS={}
WHT=(.82,.82,.80,.5); ALU=(.55,.57,.58,.35); DRK=(.09,.09,.10,.6); RST=(.30,.17,.10,.75)
W,H=3.3,3.0
def panel(g,m,x0,x1,z0,z1,d=.22):
    """带洞墙板（洞 x0..x1,z0..z1，进深 d）；局部 y=0 为外墙面"""
    h=W/2; q=lambda a,b,c,e:g.quad(m,(b,0,c),(a,0,c),(a,0,e),(b,0,e))
    q(-h,h,0,z0); q(-h,h,z1,H); q(-h,x0,z0,z1); q(x1,h,z0,z1)
    g.quad(m,(x1,0,z0),(x0,0,z0),(x0,-d,z0),(x1,-d,z0)) ; g.quad(m,(x0,0,z1),(x1,0,z1),(x1,-d,z1),(x0,-d,z1)); g.quad(m,(x0,0,z0),(x0,0,z1),(x0,-d,z1),(x0,-d,z0)); g.quad(m,(x1,0,z1),(x1,0,z0),(x1,-d,z0),(x1,-d,z1))
def win(g,x0,x1,z0,z1,d=.2,mull=1):
    g.quad("Window",(x1,-d,z0),(x0,-d,z0),(x0,-d,z1),(x1,-d,z1)); w,c=x1-x0,(x0+x1)/2; f=.055
    for z in(z0+f/2,z1-f/2): g.box("Paint",(c,-d+.03,z),(w,.07,f),ALU,skip=("-y",))
    for x in [x0+f/2,x1-f/2]+list(np.linspace(x0,x1,mull+2)[1:-1]): g.box("Paint",(x,-d+.03,(z0+z1)/2),(f,.07,z1-z0),ALU,skip=("-y",))
    g.box("Concrete",(c,.05,z0-.05),(w+.2,.26,.08))
def ac(g,x,z,y=.26):
    g.box("Paint",(x,y,z),(.86,.34,.6),WHT); g.tube("Paint",(x-.14,y+.17,z),(x-.14,y+.185,z),.235,n=14,col=DRK)
    for a in(-.12,0,.12): g.box("Paint",(x-.14,y+.19,z+a),(.44,.012,.018),WHT)
    for s in(-.3,.3): g.box("Paint",(x+s,.2,z-.33),(.04,.42,.04),RST); g.box("Paint",(x+s,.03,z-.45),(.04,.04,.24),RST)
    g.tube("Paint",(x+.36,.05,z+.1),(x+.36,.05,z+1.0),.025,n=5,col=WHT,cap=2)
def cage(g,x0,x1,z0,z1,y=.5):
    c=(x0+x1)/2; r=.011
    for x in np.linspace(x0,x1,13): g.box("Paint",(x,y,(z0+z1)/2),(r*2,r*2,z1-z0),RST)
    for z in(z0,(z0+z1)/2,z1):
        g.box("Paint",(c,y,z),(x1-x0,.03,.03),RST)
        for x in(x0,x1): g.box("Paint",(x,y/2,z),(.03,y,.03),RST)
    for x in(x0,x1):
        for t in(.17,.34): g.box("Paint",(x,t,(z0+z1)/2),(r*2,r*2,z1-z0),RST)
    g.box("Metal",(c,y/2,z1+.05),(x1-x0+.12,y+.12,.03),(.35,.42,.5,.5)); g.box("Paint",(c,y/2,z0),(x1-x0,y,.02),RST)
def laundry(g,x0,x1,z,y):
    x=x0+.1; g.tube("Metal",(x0,y,z),(x1,y,z),.012,n=5,col=(.6,.6,.6,.3))
    while x<x1-.35:
        w=rng.uniform(.28,.5); h=rng.uniform(.5,.95); c=[(.75,.2,.2,.9),(.15,.3,.6,.9),(.85,.85,.8,.9),(.3,.5,.35,.9),(.8,.65,.3,.9),(.35,.3,.4,.9)][rng.integers(6)]; g.box("Paint",(x+w/2,y,z-h/2),(w,.03,h),c); x+=w+rng.uniform(.05,.25)
def pot(g,x,y,z):
    g.tube("Paint",(x,y,z),(x,y,z+.22),.09,.12,n=8,col=(.45,.2,.12,.8)); 
    for k in range(4): a=rng.uniform(0,3.14); r=.26; dx,dy=np.cos(a)*r,np.sin(a)*r; g.quad("Leaf1",(x-dx,y-dy,z+.15),(x+dx,y+dy,z+.15),(x+dx,y+dy,z+.7),(x-dx,y-dy,z+.7),(1,1,1,.8))
def balcony(g,m,kind):
    panel(g,m,-1.3,1.3,.05,2.45,.25); win(g,-1.3,1.3,.05,2.45,.24,1); D=1.25; h=W/2-.1
    g.box("Concrete",(0,D/2,-.06),(W-.1,D,.14))
    if kind==0:                                                    # 砖栏板 + 晾衣
        for c,z in(((0,D-.05,.5),(W-.2,.1,1.)),((h-.05,D/2,.5),(.1,D,1.)),((-h+.05,D/2,.5),(.1,D,1.))): g.box(m,c,z)
        g.box("Concrete",(0,D-.05,1.03),(W-.1,.18,.06)); laundry(g,-h+.2,h-.2,2.3,D-.25); pot(g,-1.1,D-.05,1.06); pot(g,.7,D-.05,1.06)
    elif kind==1:                                                  # 封闭阳台：上半铝窗
        for c,z in(((0,D-.05,.45),(W-.2,.1,.9)),((h-.05,D/2,.45),(.1,D,.9)),((-h+.05,D/2,.45),(.1,D,.9))): g.box(m,c,z)
        g.quad("Window",(h,D-.03,.9),(-h,D-.03,.9),(-h,D-.03,2.75),(h,D-.03,2.75))
        for s in(-1,1): g.quad("Glass",(s*h,D*(s<0),.9),(s*h,D*(s>0),.9),(s*h,D*(s>0),2.75),(s*h,D*(s<0),2.75))
        for x in np.linspace(-h,h,5): g.box("Paint",(x,D,1.83),(.05,.06,1.85),ALU)
        for z in(.92,2.2,2.75): g.box("Paint",(0,D,z),(W-.2,.06,.05),ALU)
        g.box("Metal",(0,D/2+.05,2.8),(W-.05,D+.15,.04),(.30,.42,.55,.5))
    else:                                                          # 铁栏杆 + 花
        for x in np.linspace(-h,h,19): g.box("Paint",(x,D-.05,.5),(.02,.02,1.),DRK)
        g.box("Paint",(0,D-.05,1.02),(W-.2,.05,.05),DRK)
        for s in(-1,1): 
            for y in np.linspace(.15,D-.05,6): g.box("Paint",(s*h,y,.5),(.02,.02,1.),DRK)
        for x in(-1.2,-.5,.3,1.1): pot(g,x,D-.18,.02)
        ac(g,.9,.42,.7) 
for t,m in(("T","Tile"),("P","Plaster")):
    g=G(); panel(g,m,-.8,.8,.95,2.4); win(g,-.8,.8,.95,2.4); g.tube("Paint",(1.5,.07,0),(1.5,.07,H),.055,n=6,col=(.62,.62,.6,.6),cap=2); PARTS["B_win_"+t]=g
    g=G(); panel(g,m,-1.0,.6,.95,2.4); win(g,-1.0,.6,.95,2.4); ac(g,1.1,.75); PARTS["B_ac_"+t]=g
    g=G(); panel(g,m,-.9,.9,.95,2.4); win(g,-.9,.9,.95,2.4); cage(g,-1.05,1.05,.8,2.5); ac(g,-.3,.38); PARTS["B_cage_"+t]=g
    g=G(); panel(g,m,-.35,.35,1.5,2.2); win(g,-.35,.35,1.5,2.2,mull=0); g.tube("Paint",(.95,.08,0),(.95,.08,H),.06,n=6,col=(.6,.6,.58,.6),cap=2); g.tube("Paint",(1.2,.07,0),(1.2,.07,H),.04,n=6,col=(.5,.42,.3,.6),cap=2); g.box("Metal",(-.9,.1,1.9),(.35,.2,.35),(.6,.6,.6,.4)); PARTS["B_bath_"+t]=g
    for k in range(3): g=G(); balcony(g,m,k); PARTS[f"B_balc{k}_{t}"]=g
    g=G(); g.quad(m,(W/2,0,0),(-W/2,0,0),(-W/2,0,H),(W/2,0,H)); PARTS["B_blank_"+t]=g
g=G(); h=W/2                                                       # 现代高层：玻璃幕墙开间
g.quad("Glass",(h,-.04,.5),(-h,-.04,.5),(-h,-.04,H),(h,-.04,H)); g.box("Paint",(0,0,.25),(W,.12,.5),(.62,.64,.66,1)); [g.box("Paint",(x,.05,H/2),(.09,.2,H),(.5,.52,.55,1)) for x in(-h+.045,0)]; g.quad("Window",(h*.9,-.06,.55),(.1,-.06,.55),(.1,-.06,2.9),(h*.9,-.06,2.9)); PARTS["B_glass"]=g
# 店面 4.0 高、开间 3.3
g=G(); SH=4.0; g.quad("Shop",(h-.12,-.22,0.05),(-h+.12,-.22,.05),(-h+.12,-.22,3.0),(h-.12,-.22,3.0)); g.box("Concrete",(-h+.06,-.2,SH/2),(.24,.7,SH)); g.box("Concrete",(h-.06,-.2,SH/2),(.24,.7,SH)); g.box("Concrete",(0,-.2,3.55),(W,.7,.9)); g.box("Concrete",(0,-.1,.02),(W,.9,.08))
g.box("Metal",(0,.05,3.05),(W-.3,.24,.22),(.5,.5,.5,.4)); g.box("Glow",(0,-.1,2.93),(2.2,.12,.04),(1,.9,.72,1)); PARTS["B_shop"]=g
g=G(); a=[(-h+.1,.1,3.1),(h-.1,.1,3.1),(h-.1,1.5,2.65),(-h+.1,1.5,2.65)]; g.add("Paint",a+[(x,y,z-.02) for x,y,z in a],[[0,1,2],[0,2,3],[4,6,5],[4,7,6]]+[t for i in range(4) for t in([i,i+4,(i+1)%4+4],[i,(i+1)%4+4,(i+1)%4])],None,(.55,.12,.1,.8)); [g.tube("Metal",(s*(h-.15),.1,2.6),(s*(h-.15),1.45,2.66),.015,n=5,col=(.6,.6,.6,.4)) for s in(-1,1)]; PARTS["P_awning"]=g
g=G(); g.signbox("Metal",(0,.1,.425),(3.1,.2,.85),[(1,-1.55,1.55,0,.85,"Sign",None,(0,0,0,1))],(.3,.3,.32,.5)); PARTS["S_h"]=g
g=G(); g.signbox("Metal",(0,.75,0),(.16,.95,5.2),[(s,.28,1.22,-2.55,2.55,"Sign",None,(1,1,1,1)) for s in(-1,1)],(.2,.2,.22,.5),"x")
for z in(-1.8,1.8): g.box("Metal",(0,.15,z),(.06,.4,.06),(.3,.3,.3,.5))
PARTS["S_v"]=g
# 街面小件：折叠桌+塑料凳、踏板摩托、货筐、垃圾桶
def tdisc(g,k,px,py,r,rt,z,R=.56,n=28):
    """从餐桌俯视图 k 取以 (px,py) 为心、r 为半径（占图宽）的圆，铺在桌面对应位置、高度 z；rt 为实际缩放"""
    a=np.arange(n)*2*np.pi/n; c=np.array([px-.5,.5-py])*2*R; V=np.vstack([np.c_[c[0]+rt*np.cos(a),c[1]+rt*np.sin(a),0*a+z],[*c,z]]); uv=np.vstack([np.c_[px+r*np.cos(a),py-r*np.sin(a)],[px,py]]); uv=(uv*[682,682]+[k*682,3412])/4096.; i=np.arange(n); g.add("Guide",V,np.c_[i,(i+1)%n,np.full(n,n)],uv,(1,1,1,.5),N=np.tile([0,0,1.],(n+1,1)))
for tk in range(2):                                                        # 0 九宫格火锅桌，1 小面早点桌
    g=G(); R_=.56; g.tube("Paint",(0,0,.70),(0,0,.738),R_,n=28,col=((.36,.03,.02,.45),(.30,.19,.10,.7))[tk],cap="p"); tdisc(g,tk,.5,.5,.492,R_,.738); [g.tube("Metal",(x*.36,y*.36,0),(-x*.14,-y*.14,.7),.013,n=6,col=(.6,.6,.6,.4)) for x in(-1,1) for y in(-1,1)]
    def dish(px,py,r,h,wall=(.80,.80,.77,.3),foot=.62): c=np.array([px-.5,.5-py])*2*R_; q=r*2*R_; g.tube("Paint",(*c,.741),(*c,.741+h),q*foot,q,n=20,col=wall,cap="p"); tdisc(g,tk,px,py,r*.985,q,.741+h,n=20)
    if tk==0:
        c=np.array([.492-.5,.5-.472])*2*R_; g.tube("Metal",(*c,.741),(*c,.862),.255,.272,n=32,col=(.62,.62,.63,.28),cap="p"); a_=np.arange(32)*np.pi/16; U_=np.c_[np.cos(a_),np.sin(a_)]; g.strip("Metal",np.c_[c+U_*.272,np.full(32,.862)],np.c_[c+U_*.258,np.full(32,.842)],(.66,.66,.67,.25),closed=True); tdisc(g,0,.492,.472,.222,.258,.842,n=32); [g.tube("Metal",(c[0]+s_*.272,c[1]-.05,.83),(c[0]+s_*.31,c[1]+.0,.83),.008,n=6,col=(.6,.6,.6,.3)) for s_ in(-1,1)]; [g.tube("Metal",(c[0]+s_*.31,c[1],.83),(c[0]+s_*.272,c[1]+.05,.83),.008,n=6,col=(.6,.6,.6,.3)) for s_ in(-1,1)]
        for px,py,r,h in((.430,.138,.083,.022),(.610,.133,.100,.024),(.820,.320,.108,.026),(.880,.530,.100,.024),(.115,.462,.102,.024),(.162,.628,.078,.045),(.243,.777,.103,.024),(.627,.845,.092,.024),(.300,.108,.052,.05),(.817,.678,.052,.05),(.338,.892,.058,.05)): dish(px,py,r,h)
    else:
        for px,py,r,h in((.302,.180,.112,.075),(.615,.173,.108,.075),(.258,.758,.115,.075),(.743,.758,.112,.075)): dish(px,py,r,h,foot=.5)
        c=np.array([.158-.5,.5-.390])*2*R_; g.tube("Paint",(*c,.741),(*c,.80),.125,.128,n=20,col=(.42,.27,.12,.7),cap="p"); tdisc(g,1,.158,.390,.115,.128,.80,n=20)
    for k in range(5):
        t=k*1.2566; x,y=.80*np.cos(t),.80*np.sin(t); cc=[(.45,.03,.02,.45),(.02,.09,.34,.45)][(k+tk)%2]; g.tube("Paint",(x,y,.02),(x,y,.40),.170,.128,n=14,col=cc,cap=2); g.tube("Paint",(x,y,.40),(x,y,.42),.135,.130,n=14,col=cc); g.tube("Paint",(x,y,0),(x,y,.03),.180,.176,n=14,col=cc,cap=2)
    PARTS[f"F_table{tk}"]=g
g=G(); [g.tube("Paint",(-.05,y,.25),(.05,y,.25),.25,n=14,col=(.03,.03,.03,.9)) for y in(-.62,.62)]; [g.tube("Metal",(-.06,y,.25),(.06,y,.25),.13,n=10,col=(.6,.6,.62,.3)) for y in(-.62,.62)]
g.box("Paint",(0,-.38,.58),(.3,.75,.36),(1,1,1,1)); g.box("Paint",(0,.12,.32),(.3,.6,.1),(.06,.06,.06,.8)); g.box("Paint",(0,.5,.66),(.34,.12,.62),(1,1,1,1)); g.box("Paint",(0,-.36,.80),(.27,.72,.1),(.04,.04,.04,.7)); g.tube("Metal",(0,.6,.25),(0,.48,1.02),.035,n=6,col=(.5,.5,.5,.3)); g.tube("Metal",(-.34,.44,1.04),(.34,.44,1.04),.018,n=5,col=(.1,.1,.1,.6)); g.box("Glow",(0,.58,.86),(.16,.04,.1),(.9,.92,1,.5)); g.box("Glow",(0,-.77,.62),(.2,.03,.07),(.8,.05,.03,.5)); [g.tube("Metal",(s*.3,.44,1.04),(s*.36,.46,1.2),.008,n=4,col=(.1,.1,.1,.6)) for s in(-1,1)]; [g.box("Paint",(s*.38,.46,1.23),(.12,.02,.08),(.05,.05,.05,.3)) for s in(-1,1)]; PARTS["F_scoot"]=g
g=G(); [g.box("Paint",(x,0,.55),(.42,.4,.8),c) for x,c in((-.25,(.10,.32,.18,.5)),(.25,(.12,.2,.42,.5)))]; g.box("Metal",(0,0,1.0),(1.0,.5,.08),(.4,.42,.44,.4)); [g.box("Metal",(x,0,.5),(.05,.3,1.0),(.3,.3,.3,.4)) for x in(-.5,.5)]; PARTS["F_bin"]=g
# 屋顶杂物
g=G(); g.tube("Metal",(0,0,.9),(0,0,2.5),.75,n=18,col=(.75,.77,.8,.25)); g.tube("Metal",(0,0,2.5),(0,0,2.75),.75,.15,n=18,col=(.75,.77,.8,.25)); [g.tube("Paint",(x,y,0),(x,y,.95),.04,n=5,col=RST) for x in(-.5,.5) for y in(-.5,.5)]; PARTS["R_tank"]=g
g=G(); g.box("Plaster",(0,0,1.4),(4.2,3.4,2.8)); g.box("Concrete",(0,0,2.88),(4.7,3.9,.16)); g.box("Paint",(0,1.72,1.05),(.95,.06,2.1),(.25,.3,.28,.6)); g.box("Concrete",(1.2,-1.0,3.6),(1.6,1.4,1.4)); PARTS["R_hut"]=g
g=G(); [g.box("Paint",(x,y,1.2),(.09,.09,2.4),RST) for x in(-3,0,3) for y in(-2,2)]
for k in range(24): x=-3.4+k*.29; g.box("Metal",(x,0,2.5+(k%2)*.05),(.3,4.8,.04),(.12,.30,.62,.5))
g.box("Paint",(0,-2,1.2),(6.2,.05,2.4),(.5,.5,.48,.7)); PARTS["R_shed"]=g
g=G(); [g.tube("Metal",(0,0,0),(0,0,4.2),.05,n=8,col=(.5,.5,.5,.4)),*[g.box("Metal",(0,0,2.4+k*.35),(1.3-k*.18,.02,.02),(.6,.6,.6,.4)) for k in range(4)]]; g.tube("Paint",(.9,.3,.6),(1.0,.55,.7),.42,.36,n=12,col=WHT); g.tube("Metal",(.9,.2,0),(.9,.3,.6),.03,n=6,col=(.5,.5,.5,.4)); PARTS["R_ant"]=g
g=G(); g.box("Concrete",(0,0,.25),(3.2,1.0,.5)); 
for k in range(16): x,y=rng.uniform(-1.5,1.5),rng.uniform(-.4,.4); a=rng.uniform(0,3.14); r=rng.uniform(.4,.8); dx,dy=np.cos(a)*r,np.sin(a)*r; g.quad("Leaf1",(x-dx,y-dy,.45),(x+dx,y+dy,.45),(x+dx,y+dy,.45+r*1.7),(x-dx,y-dy,.45+r*1.7),(1,1,1,.8))
PARTS["R_green"]=g
# 路灯（朝 +y 伸臂）
g=G(); g.tube("Metal",(0,0,0),(0,0,.5),.14,.12,n=8,col=(.22,.24,.26,.45)); g.tube("Metal",(0,0,.5),(0,0,8.4),.095,.06,n=8,col=(.22,.24,.26,.45)); p=[(0,0,8.4),(0,.5,8.9),(0,1.3,9.15),(0,2.2,9.2)]
[g.tube("Metal",a,b,.05,n=8,col=(.22,.24,.26,.45)) for a,b in zip(p,p[1:])]; g.box("Metal",(0,2.45,9.2),(.32,.85,.12),(.2,.22,.24,.4)); g.box("Glow",(0,2.45,9.13),(.24,.7,.03),(1,.78,.48,1)); g.box("Paint",(0,.13,2.6),(.34,.06,.5),(.1,.3,.55,.5)); PARTS["F_lamp"]=g
# 老电杆+线夹、垃圾桶、配电箱、弯道牌、盆花架
g=G(); g.tube("Concrete",(0,0,0),(0,0,8.5),.17,.11,n=8); [g.box("Paint",(0,0,z),(1.7,.09,.09),RST) for z in(7.4,8.1)]; [g.tube("Paint",(x,0,z),(x,0,z+.16),.045,n=6,col=(.35,.18,.12,.3)) for x,z in((-0.75,8.15),(-.35,8.15),(.35,8.15),(.75,8.15),(-.55,7.45),(.55,7.45))]; g.box("Metal",(0,.25,5.6),(.5,.35,.7),(.5,.52,.5,.5)); PARTS["F_pole"]=g
g=G(); g.box("Paint",(0,0,.55),(.9,.4,1.1),(.28,.42,.33,.6)); g.box("Paint",(0,.21,.6),(.8,.02,.85),(.24,.37,.29,.6)); PARTS["F_cabinet"]=g
g=G(); g.tube("Metal",(0,0,0),(0,0,1.3),.04,n=6,col=(.5,.5,.5,.4)); _y=(.85,.62,.05,.5); g.box("Paint",(0,.03,1.35),(.65,.04,.8),_y,skip=("+y",)); _r=[(.95,)+(-.325,)*2+(.325,)*2,(1.05,-.325,-.08,.08,.325),(1.35,-.325,-.26,-.10,.325),(1.65,-.325,-.08,.08,.325),(1.75,)+(-.325,)*2+(.325,)*2]
for lo_,hi_ in zip(_r,_r[1:]):                                             # 箭头是牌面的一块，按行切成梯形
    for i_ in range(3):
        if lo_[0]<1 or hi_[0]>1.7:
            if i_==1: g.quad("Paint",(.325,.05,lo_[0]),(-.325,.05,lo_[0]),(-.325,.05,hi_[0]),(.325,.05,hi_[0]),_y)
            continue
        g.quad("Paint",(lo_[i_+2],.05,lo_[0]),(lo_[i_+1],.05,lo_[0]),(hi_[i_+1],.05,hi_[0]),(hi_[i_+2],.05,hi_[0]),(.03,.03,.03,.6) if i_==1 else _y)
PARTS["F_chevron"]=g
# 护栏立柱
g=G(); g.box("Metal",(0,0,.28),(.09,.12,.6),(.55,.58,.6,.45)); PARTS["F_post"]=g
# 树：树冠由叶片簇构成，法线取自树冠球心
def tree(leaf,Ht,R,n,tr,seed,big=1.):
    r=np.random.default_rng(seed); g=G(); base=np.array([0,0,Ht*.42]); g.tube("Bark",(0,0,-.6),base,tr,tr*.7,n=8,col=(.24,.19,.14,.9),cap=2); blobs=[]
    for k in range(9):
        a=k*2.4+r.uniform(-.3,.3); e=np.array([np.cos(a)*R*r.uniform(.3,.85),np.sin(a)*R*r.uniform(.3,.85),Ht*r.uniform(.45,.9)]); g.tube("Bark",base,e,tr*.55,tr*.15,n=6,col=(.24,.19,.14,.9),cap=2); blobs.append((e,R*r.uniform(.3,.5)))
    blobs.append((np.array([R*.1,-R*.1,Ht*.86]),R*.45)); C=np.array([0,0,Ht*.62])
    for k in range(n):
        c,br=blobs[r.integers(len(blobs))]; d=r.standard_normal(3); d/=np.linalg.norm(d); d[2]=max(d[2],-.38+.2*r.random()); p=c+d*br*r.uniform(.45,1.25)*[1,1,.75]; s=r.uniform(.6,1.15)*R*.34*big; u=np.cross(d,r.standard_normal(3)); u/=np.linalg.norm(u); v=np.cross(d,u); v=v*.85+d*.5*r.uniform(-1,1)
        q=np.array([p-u*s-v*s,p+u*s-v*s,p+u*s+v*s,p-u*s+v*s]); nn=(q-C)/np.linalg.norm(q-C,axis=1)[:,None]*.6+(q-c)/np.maximum(np.linalg.norm(q-c,axis=1),1e-6)[:,None]*.5; nn/=np.linalg.norm(nn,axis=1)[:,None]; sh=np.clip(.55+.45*np.linalg.norm((p-C)/[R,R,Ht*.4]),.45,1)*r.uniform(.85,1.1); g.add(leaf,q,[[0,1,2],[0,2,3]],((0,1),(1,1),(1,0),(0,0)),(sh,sh,sh*.95,.8),N=nn)
    return g
PARTS["V_tree0f"]=tree("Leaf1",9.5,3.8,46,.2,1,2.); PARTS["V_tree1f"]=tree("Leaf2",12.,5.4,54,.36,2,2.); PARTS["V_tree2f"]=tree("Leaf1",7.,2.6,30,.13,3,1.9)      # 远景树：叶簇少而大
PARTS["V_tree0"]=tree("Leaf1",9.5,3.8,270,.2,1); PARTS["V_tree1"]=tree("Leaf2",12.,5.4,340,.36,2); PARTS["V_tree2"]=tree("Leaf1",7.,2.6,130,.13,3); PARTS["V_bush"]=tree("Leaf1",2.0,1.3,46,.04,4)
g=G(); r=np.random.default_rng(9)                                  # 垂挂藤蔓
for k in range(22): x=r.uniform(-1.6,1.6); L=r.uniform(.7,2.4); w=r.uniform(.35,.6); z=r.uniform(-.2,.2); g.add("Leaf1",[(x+w,.12,z),(x-w,.12,z),(x-w,.2,z-L),(x+w,.2,z-L)],[[0,1,2],[0,2,3]],((0,0),(1,0),(1,1),(0,1)),(.42,.47,.38,.8),N=np.tile([0,.8,.6],(4,1)))
PARTS["V_vine"]=g
# 轻轨墩：柱(单位高，向下)与 T 形盖梁
g=G(); g.box("Concrete",(0,0,-.5),(1.5,1.9,1.)); PARTS["M_col"]=g
g=G(); g.add("Concrete",[(x,y,z) for y in(-.75,.75) for x,z in((-3.1,0),(3.1,0),(3.1,-.7),(.95,-1.7),(-.95,-1.7),(-3.1,-.7))],[[0,2,1],[0,3,2],[0,4,3],[0,5,4],[6,7,8],[6,8,9],[6,9,10],[6,10,11]]+[t for i in range(6) for t in([i,(i+1)%6+6,i+6],[i,(i+1)%6,(i+1)%6+6])]); PARTS["M_cap"]=g
# 单轨列车：封闭曲面车体，见 train.py
import train; PARTS["T_head"]=train.build(1); PARTS["T_mid"]=train.build(0)
# ---------- 行人与车流（朝向 +x） ----------
def ball(g,m,c,r,col,uv=None,n=8,k=5):
    c=np.array(c,float); r=np.array(r,float); th=np.linspace(0,np.pi,k+1); ph=np.arange(n)*2*np.pi/n; V=[c+r*[np.sin(a)*np.cos(b),np.sin(a)*np.sin(b),np.cos(a)] for a in th for b in ph]; F=[]
    for i in range(k):
        for j in range(n): a,b,c_,d=i*n+j,i*n+(j+1)%n,(i+1)*n+(j+1)%n,(i+1)*n+j; F+=[[a,d,c_],[a,c_,b]]
    V=np.array(V); N=(V-c)/r; N/=np.linalg.norm(N,axis=1)[:,None]; g.add(m,V,F,None if uv is None else np.tile(uv,(len(V),1)),col,N=N)
def limb(g,a,b,r0,r1,col,sw=0,piv=0.):
    """sw=±1 随步伐摆动；UV.y 存该点到髋/肩的距离(米)"""
    a,b=np.array(a,float),np.array(b,float); n=7; d=(b-a)/np.linalg.norm(b-a); u=np.cross(d,[0,1,0] if abs(d[1])<.9 else [1,0,0]); u/=np.linalg.norm(u); v=np.cross(d,u); t=np.arange(n)*2*np.pi/n; R=np.outer(np.cos(t),u)+np.outer(np.sin(t),v); V=np.vstack([a+R*r0,b+R*r1]); i=np.arange(n); j=(i+1)%n
    g.add("Ped",V,np.vstack([np.c_[i,j,n+j],np.c_[i,n+j,n+i]]),np.c_[np.full(2*n,float(sw)),np.maximum(piv-V[:,2],0)],col,N=np.vstack([R,R])); 
from scipy.ndimage import gaussian_filter1d
exec(open(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)) if "__file__" in globals() else "stage2/scripts","people.py")).read())
# ---------- 街道设施 ----------
def cell(u0,v0,u1,v1): return ((u0,v1),(u1,v1),(u1,v0),(u0,v0))
g=G()                                                                     # 店前水果筐：敞口筐 + 真水果堆
_FR=[((.80,.30,.03,.5),.052),((.55,.03,.02,.35),.045),((.20,.42,.06,.45),.060),((.80,.60,.06,.5),.050),((.35,.05,.16,.4),.036)]; _q=np.random.default_rng(5)
for i,(x,h,c) in enumerate(((-.56,.0,(.10,.30,.55,.5)),(0,.0,(.60,.12,.08,.5)),(.56,.0,(.12,.38,.2,.5)),(-.56,.33,(.62,.60,.56,.5)),(.02,.33,(.10,.30,.55,.5)))):
    z=h+.02; g.box("Paint",(x,0,z+.02),(.50,.36,.03),c)
    for cy,cx,sx,sy in((.175,0,.50,.015),(-.175,0,.50,.015),(0,.245,.015,.36),(0,-.245,.015,.36)): [g.box("Paint",(x+cx,cy,z+zz),(sx,sy,.055),c) for zz in(.05,.125,.20,.262)]
    fc,fr=_FR[i]; [ball(g,"Ped",(x+a*(2*fr+.002)+(k%2)*fr,b*(2*fr+.002)+(k%2)*fr,z+.19+k*fr*1.3),(fr,fr,fr),tuple(np.array(fc[:3])*_q.uniform(.75,1.15))+(.7,),n=8,k=5) for k in range(3) for a in range(-3+k,4-k) for b in range(-2+k,3-k) if abs(a*(2*fr)+(k%2)*fr)<.23-fr*.6 and abs(b*(2*fr)+(k%2)*fr)<.165-fr*.5]
    if i>2 or i==2: g.box("Paint",(x,.19,z+.36),(.20,.012,.13),(.85,.82,.70,.7)); g.box("Paint",(x,.198,z+.37),(.12,.004,.03),(.6,.05,.03,.7))
PARTS["F_goods"]=g
g=G(); k=np.arange(24)*2*np.pi/24                                          # 井盖
def disc(g,m,r0,r1,z0,z1,col): V=np.vstack([np.c_[r0*np.cos(k),r0*np.sin(k),0*k+z0],np.c_[r1*np.cos(k),r1*np.sin(k),0*k+z1]]); i=np.arange(24); j=(i+1)%24; g.add("Metal",V,np.vstack([np.c_[24+i,j,24+j],np.c_[24+i,i,j]]),None,col,N=np.tile([0,0,1.],(48,1)))
disc(g,"Metal",.40,.35,.004,.014,(.20,.20,.20,.6)); disc(g,"Metal",.35,.335,.014,.004,(.03,.03,.03,.8)); disc(g,"Metal",.335,.001,.010,.010,(.15,.14,.135,.55))
[g.box("Metal",(a*.085,b*.085,.013),(.05,.05,.008),(.24,.23,.22,.4),yaw=.785,skip=("b",)) for a in range(-3,4) for b in range(-3,4) if a*a+b*b<11]; PARTS["F_manhole"]=g
g=G(); g.box("Metal",(0,0,.004),(.72,.42,.012),(.03,.03,.03,.8)); [g.box("Metal",(x,0,.012),(.030,.36,.012),(.22,.22,.22,.5)) for x in np.linspace(-.31,.31,11)]; [g.box("Metal",(0,y,.012),(.72,.035,.013),(.24,.24,.24,.5)) for y in(-.19,.19)]; PARTS["F_drain"]=g
GC=lambda u0,v0,u1,v1:cell(u0,v0/2,u1,v1/2)                                # 街道图集 4096×4096（一半尺度），上半格用 0-1
POST=lambda p:(.5+p%4*.125+.0005,p//4*.375+.001,.5+p%4*.125+.1245,p//4*.375+.374)      # 海报格
for n_ in range(4):                                                        # 悬臂指路牌：立柱在原点，悬臂沿 +x，牌面朝 +y
    g=G(); g.box("Concrete",(0,0,.1),(.8,.8,.5)); g.tube("Metal",(0,0,.2),(0,0,7.9),.15,.12,n=10,col=(.60,.62,.63,.4)); [g.tube("Metal",(0,0,z),(6.2,0,z),.075,.06,n=8,col=(.60,.62,.63,.4)) for z in(6.25,7.65)]; [g.tube("Metal",(x,0,6.25),(x+.9,0,7.65),.045,n=6,col=(.60,.62,.63,.4)) for x in(.3,1.2)]
    x0,x1,z0,z1=2.0,6.4,5.85,8.05; u,v=n_%2*.25,n_//2*.25; g.signbox("Metal",((x0+x1)/2,.12,(z0+z1)/2),(x1-x0+.06,.05,z1-z0+.06),[(1,x0,x1,z0,z1,"Guide",GC(u+.0005,v+.001,u+.2495,v+.249),(1,1,1,.5))],(.55,.57,.58,.5)); PARTS[f"F_guide{n_}"]=g
for n_ in range(4):                                                        # 公交站亭：长 5.2 m 沿 x，开口朝 +y（路侧）
    g=G(); st_=(.16,.18,.19,.4); [g.box("Metal",(x,-.55,1.25),(.09,.09,2.5),st_) for x in(-2.5,-.75,.95,2.5)]; g.box("Metal",(0,-.05,2.56),(5.5,1.55,.09),(.20,.22,.23,.35)); g.box("Metal",(0,.70,2.60),(5.5,.05,.22),(.72,.28,.05,.4)); [g.box("Metal",(x,-.05,2.47),(.06,1.4,.10),st_) for x in(-2.4,-.8,.8,2.4)]
    g.box("Glow",(0,.1,2.505),(4.4,.09,.02),(1,.93,.80,1)); g.signbox("Metal",(.75,.70,2.87),(3.36,.06,.54),[(1,-.9,2.4,2.62,3.12,"Guide",GC(n_*.25+.0005,.876-n_//2*.125,n_*.25+.2495,.999-n_//2*.125),(1,1,1,1))],st_)
    for i,(xa,xb) in enumerate(((-2.42,-.83),(-.67,.87))): [g.box("Metal",((xa+xb)/2,-.56,z),(xb-xa,.05,.05),st_) for z in(.36,1.05,2.13)]
    g.signbox("Metal",(1.72,-.59,1.32),(1.56,.16,1.96),[(sg,1.12,2.32,.42,2.22,"Guide",GC(*POST(n_*2+(sg<0))),(1,1,1,1)) for sg in(1,-1)],(.10,.11,.12,.4)); g.signbox("Metal",(.1,-.545,1.54),(1.58,.03,.44),[(1,-.66,.86,1.35,1.73,"Guide",GC(.5+n_%2*.25+.0005,.876,.7495+n_%2*.25,.999),(1,1,1,.5))],st_); g.box("Paint",(-1.0,-.22,.46),(2.6,.36,.05),(.36,.20,.09,.6)); [g.box("Metal",(x,-.22,.23),(.05,.30,.44),st_) for x in(-2.1,-1.,.1)]; [g.box("Paint",(x,-.38,.80),(1.2,.03,.10),(.36,.20,.09,.6)) for x in(-1.65,-.35)]; PARTS[f"F_bus{n_}"]=g
for n_ in range(4):                                                        # 街边灯箱广告：双面，牌面朝 ±y
    g=G(); g.box("Concrete",(0,0,.06),(1.5,.5,.16)); g.box("Metal",(0,0,.32),(1.05,.16,.5),(.13,.14,.15,.4)); g.box("Metal",(0,0,2.73),(1.52,.30,.07),(.42,.43,.44,.35))
    g.signbox("Metal",(0,0,1.62),(1.46,.24,2.16),[(sg,-.64,.64,.66,2.58,"Guide",GC(*POST((n_*2+(sg<0)*3)%8)),(1,1,1,1)) for sg in(1,-1)],(.17,.18,.19,.35))
    PARTS[f"F_ad{n_}"]=g
for n_,(w_,h_,uv_) in enumerate(((1.4,2.1,(.0005,.501,.1245,.874)),(1.4,2.1,(.1255,.501,.2495,.874)),(2.5,1.875,(.2505,.501,.4995,.874)))):     # 挡墙上的张贴栏，牌面朝 +y
    g=G(); f_=(.20,.23,.21,.6); g.signbox("Metal",(0,.025,h_/2),(w_,.05,h_),[(1,-w_/2,w_/2,0,h_,"Guide",GC(*uv_),(1,1,1,.5))],f_); [g.box("Metal",(s*w_/2,.03,h_/2),(.06,.10,h_+.06),f_) for s in(1,-1)]; [g.box("Metal",(0,.03,z),(w_,.10,.06),f_) for z in(0,h_)]; g.box("Metal",(0,.12,h_+.06),(w_+.2,.30,.03),f_); PARTS[f"F_note{n_}"]=g
for n_ in range(8):                                                        # 大型单立柱广告牌 7.2×4.8 m，双面，牌面朝 ±y
    g=G(); g.box("Concrete",(0,0,.25),(1.6,1.6,.7)); g.tube("Metal",(0,0,.3),(0,0,6.3),.32,.28,n=12,col=(.52,.54,.55,.5)); [g.box("Metal",(x,0,5.86),(.12,2.5,.10),(.25,.26,.27,.5)) for x in(-3,-1,1,3)]; S_=[]
    for sg in(1,-1):
        g.box("Metal",(0,.95*sg,5.90),(7.2,.55,.05),(.33,.34,.35,.6)); [g.box("Glow",(x,1.12*sg,5.99),(.42,.16,.10),(1,.95,.85,.95)) for x in(-2.6,-.9,.9,2.6)]; m_=n_ if sg>0 else (n_+3)%8; u_,v_=m_%4*.25,1+m_//4*.333; S_.append((sg,-3.6,3.6,6.0,10.8,"Guide",GC(u_+.0005,v_+.001,u_+.2495,v_+.332),(1,1,1,.95)))
    g.signbox("Metal",(0,0,8.4),(7.35,.55,4.95),S_,(.20,.21,.22,.5)); PARTS[f"F_board{n_}"]=g
g=G(); g.tube("Metal",(0,5.7,-.6),(0,5.7,3.45),.035,n=6,col=(.22,.23,.24,.5))                                                          # 店前串灯：店檐拉到立杆，沿 +y
for x0 in(-1.5,1.5):
    q=np.array([(x0*(1-t),.15+5.55*t,3.62-.22*t-1.5*t*(1-t)) for t in np.linspace(0,1,9)]); [g.tube("Metal",a_,b_,.012,n=4,col=(.05,.05,.05,.8),cap=2) for a_,b_ in zip(q,q[1:])]
    for p_ in q[1:-1:1]: g.tube("Metal",p_-[0,0,.05],p_,.016,n=6,col=(.06,.06,.06,.6)); g.tube("Glow",p_-[0,0,.115],p_-[0,0,.05],.030,.020,n=8,col=(1,.72,.38,.95))
PARTS["F_bulbs"]=g
g=G()                                                                     # 共享单车（通用样式，车身可染色），沿 y 停放
def ring(g,c,r,t,col,n=16):
    a=np.arange(n)*2*np.pi/n; b=np.arange(5)*2*np.pi/5; A,B=np.meshgrid(a,b,indexing="ij"); N=np.stack([np.sin(B),np.cos(B)*np.cos(A),np.cos(B)*np.sin(A)],-1); C=np.stack([0*A,np.cos(A),np.sin(A)],-1)*r+np.array(c); V=(C+N*t).reshape(-1,3); i,j=np.meshgrid(np.arange(n),np.arange(5),indexing="ij"); i,j=i.ravel(),j.ravel(); q=lambda i,j:(i%n)*5+j%5; g.add("Paint",V,np.vstack([np.c_[q(i,j),q(i+1,j),q(i+1,j+1)],np.c_[q(i,j),q(i+1,j+1),q(i,j+1)]]),None,col,N=N.reshape(-1,3))
for y in(-.52,.52): ring(g,(0,y,.33),.31,.021,(.03,.03,.03,.8)); [g.tube("Metal",(0,y,.33),(0,y+.30*np.cos(a),.33+.30*np.sin(a)),.004,n=3,col=(.6,.6,.6,.3),cap=2) for a in np.arange(10)*np.pi/5]; g.tube("Metal",(-.04,y,.33),(.04,y,.33),.03,n=8,col=(.3,.3,.3,.4))
for a_,b_,r_ in(((0,.52,.33),(0,.38,.92),.02),((0,.40,.80),(0,-.08,.34),.028),((0,-.08,.34),(0,-.24,.86),.02),((0,-.08,.32),(0,-.52,.33),.014),((0,-.20,.62),(0,-.52,.33),.012),((0,.41,.74),(0,-.17,.62),.022)): g.tube("Paint",a_,b_,r_,n=8,col=(1,1,1,1))
g.tube("Metal",(0,.38,.90),(0,.36,1.02),.014,n=6,col=(.5,.5,.5,.3)); g.tube("Paint",(-.27,.31,1.03),(.27,.31,1.03),.013,n=6,col=(.05,.05,.05,.7)); g.box("Paint",(0,-.27,.90),(.15,.26,.05),(.04,.04,.04,.7)); g.box("Metal",(0,.55,.83),(.34,.26,.02),(.35,.36,.37,.4)); [g.box("Metal",(x,.55+y,.93),(.008 if x else .34,.26 if x else .008,.18),(.35,.36,.37,.4)) for x,y in((-.17,0),(.17,0),(0,.13),(0,-.13))]; g.box("Paint",(0,-.52,.675),(.05,.42,.015),(1,1,1,1)); PARTS["F_bike"]=g
g=G(); g.box("Concrete",(0,0,.24),(1.5,.56,.48)); g.box("Ground",(0,0,.485),(1.38,.44,.02))                 # 花箱
for k_ in range(34): x,y=_q.uniform(-.64,.64),_q.uniform(-.18,.18); a=_q.uniform(0,3.14); r=_q.uniform(.16,.30); dx,dy=np.cos(a)*r,np.sin(a)*r; g.quad("Leaf1",(x-dx,y-dy,.45),(x+dx,y+dy,.45),(x+dx*1.1,y+dy*1.1,.45+r*1.7),(x-dx*1.1,y-dy*1.1,.45+r*1.7),(.9,1,.9,.8))
[ball(g,"Ped",(_q.uniform(-.62,.62),_q.uniform(-.2,.2),_q.uniform(.72,.95)),(.035,.035,.03),[(.80,.10,.22,.7),(.85,.55,.08,.7),(.75,.25,.55,.7)][k_%3],n=6,k=4) for k_ in range(26)]; PARTS["F_planter"]=g
def arch(g,x,s,h,rw):
    """轮拱：深色圆只留车身下沿（z=.26）以上，低于它的部分会伸到地面以下"""
    r=rw*1.17; z=rw+.02; a0=math.asin((.26-z)/r); a=np.linspace(a0,math.pi-a0,20); p=np.c_[x+r*np.cos(a),z+r*np.sin(a)]; A,B=[np.c_[p[:,0],np.full(20,s*y),p[:,1]] for y in(h-.10,h-.012)]; c=(.012,.012,.012,.9); g.strip("Paint",A,B,c,closed=True,flip=s>0)
    g.add("Paint",B,[[0,i+1,i] if s>0 else [0,i,i+1] for i in range(1,19)],None,c)
def car(L,Wd,Hr,belt,hood,deck,g0,g1,r0,r1,wb,body=(1,1,1,1),bus=False,rw=.32):
    """通用民用车（非真实车型）：下车身放样 + 座舱玻璃 + 车轮车灯。belt 腰线高，hood/deck 前后盖高，g0..g1 座舱底、r0..r1 车顶范围"""
    g=G(); xs=np.array([-1,-.985,-.94,-.80,-.5,-.2,.1,.4,.7,.86,.95,.99,1])*L/2; S=[]; t=np.arange(20)*2*np.pi/20
    for x in xs:
        e=abs(2*x/L); hw=Wd/2*(1-.13*e**6-(.16 if e>.995 else 0)); zt=np.interp(x,[-L/2,-L/2+.12,g0-.1,g0+.25,g1-.25,g1+.25,L/2-.35,L/2],[deck-.18,deck,deck+.02,belt,belt,hood+.06,hood-.03,hood-.24]); zb=.24+.14*e**8; c_,s_=np.cos(t),np.sin(t); y=np.sign(c_)*abs(c_)**.42*hw; z=(zt+zb)/2+np.sign(s_)*abs(s_)**.42*(zt-zb)/2; S.append(np.c_[np.full(20,x),y,z])
    for a,b in zip(S,S[1:]): g.strip("CarPaint",a,b,body,closed=True,smooth=True,flip=False)
    for a,f in((S[0],True),(S[-1],False)): g.add("CarPaint",np.vstack([a,a.mean(0)]),[[i,(i+1)%20,20][::-1 if f else 1] for i in range(20)],None,body)
    w0,w1=Wd/2-.05,Wd/2-(.10 if bus else .22); b=belt-.03; q=lambda m,p,c: g.quad(m,*p,c); K=(.03,.04,.05,1)
    B=[(g1,-w0,b),(g1,w0,b),(g0,w0,b),(g0,-w0,b)]; R=[(r1,-w1,Hr),(r1,w1,Hr),(r0,w1,Hr),(r0,-w1,Hr)]
    for i in range(4): j=(i+1)%4; q("Glass",(B[i],B[j],R[j],R[i]),K)
    V=[(x*(1 if 1 else 0),y,z) for x,y,z in R]; g.box("CarPaint",((r0+r1)/2,0,Hr+.005),(r1-r0+.05,2*w1+.04,.06),body)
    for i in range(4): g.tube("CarPaint",B[i],R[i],.045,.04,n=6,col=body)
    n=int(round((r1-r0)/(1.35 if bus else 1.05)))
    for s in(-1,1):
        for k in range(1,n+1): x=r0+(r1-r0)*k/(n+1); xb=g0+(g1-g0)*k/(n+1); g.tube("CarPaint" if not bus else "Paint",(xb,s*w0,b),(x,s*w1,Hr),.04,n=5,col=body if not bus else (.02,.02,.02,.4))
        for x in(-wb/2,wb/2):
            g.tube("Paint",(x,s*(Wd/2-.24),rw),(x,s*(Wd/2+.005),rw),rw,n=18,col=(.02,.02,.02,.85)); g.tube("Metal",(x,s*(Wd/2-.05),rw),(x,s*(Wd/2+.012),rw),rw*.62,n=14,col=(.20,.205,.215,.35)); [g.box("Metal",(x,s*(Wd/2+.016),rw),(rw*1.1*abs(math.cos(a_))+.05,.012,rw*1.1*abs(math.sin(a_))+.05),(.34,.35,.36,.35)) for a_ in(0,math.pi/2)]; arch(g,x,s,Wd/2,rw)
        g.box("Glow",(L/2-.06,s*(Wd/2-.32),hood-.20),(.10,.40,.13),(.95,.96,1,1)); g.box("Glow",(-L/2+.05,s*(Wd/2-.28),deck-.20),(.10,.36,.14),(.9,.02,.01,1)); g.box("CarPaint",((g1-.35),s*(Wd/2+.09),b+.07),(.12,.2,.13),body); g.box("Paint",(0,s*(Wd/2-.005),belt*.72),(L*.52,.012,.02),(.03,.03,.03,.5)); [g.box("Paint",(x_,s*(Wd/2-.004),belt*.66),(.012,.012,belt*.55),(.015,.015,.015,.6)) for x_ in(np.linspace(g0+.45,g1-.35,3 if not bus else 5))]; [g.box("Metal",(x_-.12,s*(Wd/2+.006),belt*.86),(.17,.03,.025),(.4,.41,.42,.3)) for x_ in((g0+g1)/2+.02,g1-.42)]
    g.box("Paint",(L/2-.02,0,.46),(.06,Wd*.62,.16),(.015,.015,.015,.6)); g.box("Paint",(L/2+.01,0,.40),(.02,.44,.14),(.02,.06,.35,.4)); g.box("Paint",(-L/2+.005,0,.62),(.03,.44,.14),(.02,.06,.35,.4)); g.box("Paint",(0,0,.27),(L*.93,Wd*.86,.1),(.015,.015,.015,.9)); return g
PARTS["T_car0"]=car(4.55,1.78,1.44,.93,.92,.98,-1.75,1.05,-1.10,.30,2.65); PARTS["T_car1"]=car(4.62,1.86,1.68,1.05,1.05,1.06,-2.15,1.05,-1.85,.35,2.70,rw=.36); PARTS["T_car3"]=car(4.35,1.68,1.88,1.08,1.02,1.08,-2.1,1.62,-2.02,1.05,2.75,rw=.31)
g=car(4.60,1.80,1.46,.94,.92,.98,-1.75,1.05,-1.10,.30,2.67,body=(.80,.42,.02,.35)); g.box("Glow",(-.35,0,1.56),(.18,.62,.13),(1,.75,.25,1)); [g.box("Paint",(0,s*.902,.62),(2.7,.012,.16),(.06,.25,.5,.4)) for s in(-1,1)]; PARTS["T_car2"]=g
g=car(10.8,2.5,3.02,1.18,1.18,1.18,-5.3,5.32,-5.28,5.22,5.9,body=(.62,.05,.03,.35),bus=True,rw=.48); g.box("Glow",(5.32,0,2.86),(.06,1.7,.22),(1,.45,.08,1)); [g.box("Paint",(0,s*1.252,.95),(10.2,.012,.2),(.85,.80,.68,.4)) for s in(-1,1)]; [g.box("Metal",(x,0,3.12),(1.9,1.5,.2),(.75,.76,.76,.4)) for x in(-2.6,2.2)]; PARTS["T_car4"]=g
# 停放车辆：同款，关灯
for i in range(4):
    p=G(); src=PARTS[f"T_car{i}"].d
    for m,L_ in src.items(): p.d[m]=[(V,N,uv,np.c_[c[:,:3]*(.35 if m=="Glow" else 1),np.where(c[:,3]>.9,.4,c[:,3]) if m=="Glow" else c[:,3]],F) for V,N,uv,c,F in L_]
    PARTS[f"T_park{i}"]=p
