import os
"""李子坝城市场景：地形/道路/挡墙/楼体/植被/设施 → SpeedAwakening/Content/Data/city_mesh.bin（烘焙成静态网格）与 city_inst.bin（实例摆放）。
位置依据：OSM 轮廓与道路、卫星图屋顶与林地（stage2/data/survey.npz）；卫星图漏检的居民区按坡向补楼（推断，见统计）。"""
import sys,math,time,io,contextlib; CT0=time.time(); sys.path.insert(0,"stage2/scripts")
src=open("stage1/scripts/gen_world.py").read().split("# --- 盒子（实例化）")[0]
for a_,b_ in(("g=8.;","g=4.;"),("percentile_filter(H,25,size=5),1.2","percentile_filter(H,25,size=9),2.2"),("d<hw+12","d<hw+5"),("-12)/8,0,1)","-5)/5,0,1)"),("+14*t+4","+13*t+3")): assert a_ in src,a_; src=src.replace(a_,b_)   # 地形加密、削坡收窄
NET='''
from network import S as NETS
RD=[dict(n="旗舰",P=P,Z=Z,W=W,ds=ds,closed=True,ext=((),()))]; rp0,rz0,rw0=[P],[Z],[W]; UTURN=[]
for kk,vv in NETS.items():
    p_=np.asarray(vv["xy"],float)[:,:2]; z_=np.asarray(vv["z"],float); L_=np.r_[0,np.cumsum(np.hypot(*np.diff(p_,axis=0).T))]
    if L_[-1]<20: continue
    q_=np.linspace(0,L_[-1],int(L_[-1]/3.)+1); w_=np.broadcast_to(np.asarray(vv.get("width",9.),float),(len(p_),)); p2=np.c_[np.interp(q_,L_,p_[:,0]),np.interp(q_,L_,p_[:,1])]; z2=np.interp(q_,L_,z_); w2=np.maximum(np.interp(q_,L_,w_),7.)
    keep=np.ones(len(p2),bool); pa,za,wa=np.vstack(rp0),np.concatenate(rz0),np.concatenate(rw0)
    for ii,hit in enumerate(cKDTree(pa).query_ball_point(p2,16)):
        if hit:
            hit=np.array(hit); dd=np.hypot(*(pa[hit]-p2[ii]).T)
            if ((dd<wa[hit]/2+w2[ii]/2+.2)&(abs(za[hit]-z2[ii])<4.5)).any(): keep[ii]=False
    nrd=len(RD)
    ii=0
    while ii<len(p2):
        if not keep[ii]: ii+=1; continue
        jj=ii
        while jj<len(p2) and keep[jj]: jj+=1
        a0,b0=max(ii-1,0),min(jj+1,len(p2))
        if b0-a0>(2 if "回头弯" in kk else 5):
            ex=[]
            for e_,k0,st_ in((0,a0,-1),(1,b0-1,1)):                         # 延伸线：沿原线走到主路中心为止；端头标高顺接主路
                dd=np.hypot(*(pa-p2[k0]).T)-wa/2; dd=np.where(abs(za-z2[k0])<4.6,dd,1e9); m_=int(np.argmin(dd)); Xe=[p2[k0]]; k_=k0; best=1e9
                if dd[m_]>14: ex.append(()); continue
                if dd[m_]<8:
                    gap=za[m_]-z2[k0]; Lb=min(max(36.,abs(gap)*26),(b0-a0)*3*.48); q3=np.abs(np.arange(len(p2))-k0)*3./Lb; add_=gap*np.where(q3<1,.5+.5*np.cos(np.pi*np.minimum(q3,1)),0); rg=np.arange(a0,b0); z2=z2.copy(); z2[rg]+=add_[rg]
                while 0<=k_+st_<len(p2) and len(Xe)<14:
                    k_+=st_; dn_=np.hypot(*(pa-p2[k_]).T).min()
                    if dn_>best+.3 and best<4: break
                    best=min(best,dn_); Xe.append(p2[k_])
                    if dn_<1.2: break
                if len(Xe)<2:                                                 # 原线到此为止：直接连到最近主路点
                    Xe.append(pa[m_])
                ex.append(np.array(Xe))
            q0=p2[a0:b0].copy(); zq=z2[a0:b0]; off=np.zeros(len(q0)); T1=np.gradient(q0,axis=0); T1/=np.maximum(np.hypot(*T1.T),1e-9)[:,None]; n1=np.c_[-T1[:,1],T1[:,0]]; tpa=cKDTree(pa); side_=0
            for ii_,cand in enumerate(tpa.query_ball_point(q0,14)):          # 压在下层路正上方且净空不足：横向挪到并排
                cand=[c_ for c_ in cand if .25<abs(za[c_]-zq[ii_])<5.2]
                if not cand: continue
                c_=min(cand,key=lambda t:np.hypot(*(pa[t]-q0[ii_]))); lat=float((q0[ii_]-pa[c_])@n1[ii_]); need=(wa[c_]+w2[a0+ii_])/2+.9; dl=np.hypot(*(pa[min(c_+1,len(pa)-1)]-pa[c_])); tt=(pa[min(c_+1,len(pa)-1)]-pa[c_])/max(dl,1e-9)
                if dl>6 or abs(tt@T1[ii_])<.9 or abs(lat)>=need: continue     # 只处理近乎平行的重叠
                side_=side_ or (1 if lat>=0 else -1); off[ii_]=side_*need-lat
            if (off!=0).sum()>4:
                nz_=np.nonzero(off)[0]; i0_,i1_=nz_[0],nz_[-1]; full=np.interp(np.arange(len(off)),nz_,off[nz_]); r_=np.arange(len(off)); fade=np.clip(1-np.maximum(i0_-r_,r_-i1_)/22.,0,1); fade=fade*fade*(3-2*fade); full=gaussian_filter1d(full*fade,3,mode="nearest"); p2=p2.copy(); p2[a0:b0]=q0+n1*full[:,None]; print("匝道横移",kk,"最大 %.1f m"%abs(full).max())
                for e_,k0 in((0,a0),(1,b0-1)):
                    if len(ex[e_]) and np.hypot(*(ex[e_][0]-p2[k0]))>1: dd=np.hypot(*(pa-p2[k0]).T)+(abs(za-z2[k0])>4.6)*1e9; m_=int(np.argmin(dd)); m2=m_+int(np.sign((pa[min(m_+1,len(pa)-1)]-pa[m_])@(p2[k0]-p2[k0+(1 if e_==0 else -1)])) or 1)*6; ex[e_]=np.array([p2[k0],pa[int(np.clip(m2,0,len(pa)-1))]])
            RD.append(dict(n=kk,P=p2[a0:b0],Z=z2[a0:b0]-.02,W=w2[a0:b0],ds=3.,closed=False,ext=ex)); rp0.append(p2[ii:jj]); rz0.append(z2[ii:jj]); rw0.append(w2[ii:jj])
        ii=jj
    if "回头弯" in kk and len(RD)==nrd: UTURN.append((p2,z2.mean()-1.5,w2.mean()))
RP,RZ,RW=[np.concatenate([d[k] for d in RD]) for k in "PZW"]; RI=np.concatenate([np.full(len(d["P"]),i) for i,d in enumerate(RD)]); RJ=np.concatenate([np.arange(len(d["P"])) for d in RD]); RB=np.zeros(len(RP)); RB[:N]=abs(bank); trA=cKDTree(RP)
YW=math.radians(50); UX=np.array([math.cos(YW),math.sin(YW)]); UY=np.array([-UX[1],UX[0]]); SC0=np.array([-1.5,-2.2])
'''
A0=src.index("dn=tr.query_ball_point"); A1=src.index("H=H.reshape(X.shape); ny"); blk=src[A0:A1].replace("tr.","trA.").replace("P[ids]","RP[ids]").replace("Z[ids]","RZ[ids]").replace("W[ids]","RW[ids]").replace("bank[ids]","RB[ids]")
PLZ='''
rail=np.vstack([ways[825814197]["p"][:-1], ways[584178334]["p"][::-1],ways[584178337]["p"][::-1]]); rp,_=resample(rail,4); rp=gaussian_filter1d(rp,4,axis=0,mode="nearest"); rp,rs=resample(rp,4); s0=rs[np.argmin(np.hypot(*rp.T))]; sx=rs[np.argmin(np.hypot(*(rp-(-455,-309)).T))]
rz=PchipInterpolator([0,s0-620,s0-420,s0-75,s0+75,s0+130,sx-15,sx+15,rs[-1]],[56,57,58.4,62,62,64.6,91,92,118])(rs); td=np.gradient(rp,axis=0); td/=np.hypot(*td.T)[:,None]; ln=np.c_[-td[:,1],td[:,0]]
dk_,kk_=cKDTree(rp).query(Q); lim_=rz[kk_]-4.6+np.maximum(dk_-4.5,0)*.95; cut_=(dk_<18)&(H>lim_)&(H-lim_<10.8); H=np.where(cut_,lim_,H);   # 山坡给轨道让出浅路堑；埋深超过 9 m 的西端按隧道处理
rel=Q-SC0; ea,eb=rel@UX,rel@UY; z0_=float(Z[tr.query(SC0+UY*11.2)[1]]); inn=(abs(ea)<76)&(eb>-12)&(eb<34); dR=tr.query(Q)[0]; H=np.where(inn&(H>z0_-.35)&(eb<30),z0_-.35,H); H=np.where(inn&(eb<27)&(H<z0_-1.5)&(H>z0_-9),z0_-.35,H)
near_c=np.clip((cKDTree(RP).query(Q)[0]-13)/14,0,1)*(1-inn)*np.clip((45-dk_)/25,0,1); near_c=near_c*near_c*(3-2*near_c); Hs_=gaussian_filter(H.reshape(X.shape),1.15).ravel(); H=np.where((H>3)&(Hs_>3),np.minimum(H*(1-near_c)+Hs_*near_c,np.where(dk_<18,np.maximum(lim_,H),1e9)),H)   # 只平滑轨道两侧 45 m 内的坡面，路基与站前不动
'''
src=src[:A0]+NET+blk+PLZ+src[A1:]
exec(src); exec(open("stage2/scripts/junctions.py").read()); from parts import PARTS,G,ac,ALU; from meshlib import write,write_inst; from collections import defaultdict; import curves,bridge,pickle
def _lanes():
    """四条环线的行车线（上一次生成的路线文件），供护栏端头避让"""
    import struct; o=[]
    for n in(3,7,9,10):
        p=f"SpeedAwakening/Content/Data/route{n}.bin"
        if not os.path.exists(p): continue
        b=open(p,"rb").read(); A=np.frombuffer(b,"<f4",struct.unpack_from("<i",b,4)[0]*5,8).reshape(-1,5)[:,:3]*[.01,-.01,.01]; B=np.roll(A,-1,0); o+=[A*(1-t)+B*t for t in(0,.25,.5,.75)]
    return np.vstack(o) if o else np.zeros((0,3))
LANE=_lanes(); LANET=cKDTree(LANE[:,:2]) if len(LANE) else None
def in_lane(E,r=2.8):
    if LANET is None: return np.zeros(len(E),bool)
    return np.array([any(abs(LANE[k,2]-e[2])<2.2 for k in LANET.query_ball_point(e[:2],r)) for e in E])
LAY=pickle.load(open('stage2/data/layout_original.pkl','rb'))                  # 原版楼位、层数、随机状态与树位：调地形时原样重放，城市面貌不变
from shapely import STRtree; from shapely.geometry import LineString,Point,box as sbox
rng=np.random.default_rng(21); I=defaultdict(list); M={k:(g,0,1) for k,g in PARTS.items()}
SHIRT=[(.62,.60,.56),(.05,.06,.09),(.45,.05,.04),(.06,.16,.36),(.55,.36,.08),(.08,.22,.14),(.35,.30,.42),(.70,.66,.52),(.22,.24,.26),(.60,.26,.24)]; CARC=[(.62,.63,.64),(.02,.021,.024),(.75,.75,.73),(.20,.21,.23),(.28,.02,.02),(.03,.07,.20),(.32,.26,.18),(.06,.14,.12)]
def put(n,x,y,z,yaw=0,pitch=0,s=(1,1,1),c=(1,1,1)):
    I[n].append((x,y,z,yaw,pitch,*s,*c))
    if n.startswith("F_table") and rng.random()<.62:                                  # 食客
        for k in rng.permutation(5)[:rng.integers(2,5)]: t=k*1.2566+yaw; I[f"H_sit{rng.integers(4)}"].append((x+.78*math.cos(t),y+.78*math.sin(t),z,t+math.pi+rng.uniform(-.2,.2),0,1,1,1,*SHIRT[rng.integers(len(SHIRT))]))
# ---------- 道路与地形（可碰撞，沿用灰盒同一份几何，物理不变） ----------
def raw(names,mat,col,uvf=None,color=(1,1,1,1)):
    g=G()
    for n,m,cf,U,vn,F_ in sec:
        if n in names: V=U/[100,-100,100]; g.add(mat,V,F_,None,color,N=vn*[1,-1,1])
    return (g,col,0)
M["W_road"]=raw(("road",),"Asphalt",1); M["W_deck"]=raw(("deck","skirt"),"Concrete",0); M["W_mark"]=raw(("edge","dash"),"Paint",0,color=(.72,.72,.68,.6)); M["C_rail"]=raw(("rail_in","rail_top","rail_out"),"Concrete",1)
M["W_terrain"]=raw(("terrain",),"Ground",1); M["W_water"]=raw(("water",),"Water",0)
# ---------- 占用检测 ----------
tr3=trA
def clash(R,top,pad=2.6):
    ids=tr3.query_ball_point(R.centroid.coords[0],math.sqrt(R.area)*2+22)
    if not ids: return False
    ids=np.array(ids); d=distance(points(RP[ids]),R); return bool(((d<RW[ids]/2+pad)&(RZ[ids]<top+7)).any())
sv=np.load("stage2/data/survey.npz"); FO,WA=sv["forest"]/255.,sv["water"]; PX,PY,MM=float(sv["px0"]),float(sv["py0"]),float(sv["M"])
def pix(p): p=np.atleast_2d(p); return np.clip((p[:,0]/MM+PX).astype(int),0,FO.shape[1]-1),np.clip((PY-p[:,1]/MM).astype(int),0,FO.shape[0]-1)
def forest(p): a,b=pix(p); return FO[b,a]
def water(p): a,b=pix(p); return WA[b,a]
railL=LineString(rp)
osmr=[LineString(w["p"]) for w in ways.values() if w["t"].get("railway")!="monorail" and len(w["p"])>1 and np.hypot(*w["p"].mean(0))<2200 and not w["t"].get("tunnel")]; ORT=STRtree(osmr)
def onroad(R,pad): return any(osmr[k].distance(R)<pad for k in ORT.query(R.buffer(pad)))
# ---------- 楼体 ----------
taken=[g_ for J in JN for g_ in getattr(J["pg"],"geoms",[J["pg"]])]; TINT=[(.80,.90,.83),(.93,.90,.82),(.90,.80,.68),(.88,.88,.88),(.80,.74,.66),(.94,.93,.90),(.86,.74,.66),(.74,.82,.86),(.92,.86,.72),(.74,.50,.40),(.88,.72,.46),(.62,.70,.64),(.66,.46,.38),(.95,.82,.66)]
stat=defaultdict(int); shell=defaultdict(G)
def near_road(x,y): d,i=tr3.query((x,y)); return d-RW[i]/2,i
def march(p,o,z0_):
    """从店面墙根向外走到路缘，返回 (距离, 路面标高)；走不到路返回 7 m"""
    for t in np.arange(.5,24,.5):
        c=p+o*t; ids=tr3.query_ball_point(c,9)
        for i in ids:
            if np.hypot(*(RP[i]-c))<RW[i]/2+.55 and abs(RZ[i]-z0_)<4: return max(t-.4,.3),RZ[i]
    return 6.,z0_
def apron(g,a,b,o,z0_,yaw):
    ta,za=march(a,o,z0_); tb,zb=march(b,o,z0_)
    if abs(ta-tb)>5: ta=tb=min(ta,tb); za=zb=z0_
    za,zb=np.clip([za+.1,zb+.1],z0_-1.5,z0_+1.5); pa,pb=a+o*ta,b+o*tb
    g.quad("Paver",(*a,z0_+.02),(*pa,za),(*pb,zb),(*b,z0_+.02)); g.quad("Concrete",(*b,z0_-3),(*pb,zb-3),(*pa,za-3),(*a,z0_-3)); g.quad("Concrete",(*b,z0_-3),(*a,z0_-3),(*a,z0_+.02),(*b,z0_+.02)); APQ.append((Polygon([a,pa,pb,b]).buffer(0),min(z0_,za,zb))); g.quad("Concrete",(*pa,za-3),(*pb,zb-3),(*pb,zb),(*pa,za)); APR.append((*((a+b)/2),min(ta,tb),*((b-a)/np.hypot(*(b-a))),*o,z0_))
    g.quad("Concrete",(*a,z0_-3),(*pa,za-3),(*pa,za),(*a,z0_+.02)); g.quad("Concrete",(*b,z0_+.02),(*pb,zb),(*pb,zb-3),(*b,z0_-3))
    t=min(ta,tb); m=(a+b)/2; u=(b-a)/np.hypot(*(b-a)); r=rng.random(); h=lambda s_:z0_+.02+((za+zb)/2-z0_)*s_/max((ta+tb)/2,.1)
    if t>5.9 and r<.38 and rng.random()<.8: put("F_bulbs",*(m+o*.1),h(.1),yaw)
    if t>3.2 and r<.38: put(f"F_table{int(rng.integers(3)==0)}",*(m+o*2.2),h(2.2),rng.uniform(0,6)); (put(f"F_table{int(rng.integers(3)==0)}",*(m+o*4.6+u*.5),h(4.6),rng.uniform(0,6)) if t>6.5 else None)
    elif t>2.6 and r<.58: [put("F_scoot",*(m+o*(t-1.2)+u*x),h(t-1.2),yaw+rng.uniform(-.25,.25),c=[(.75,.12,.1),(.12,.25,.5),(.85,.85,.82),(.1,.1,.11),(.2,.45,.3)][rng.integers(5)]) for x in(-1.,0,1.) if rng.random()<.7]
    elif t>1.6 and r<.76: put("F_goods",*(m+o*.75+u*rng.uniform(-.6,.6)),h(.75),yaw)
    if t>1.4 and rng.random()<.30:
        for _ in range(rng.integers(1,3)): d_=rng.uniform(.7,min(t-.5,4.5)); put(f"H_stand{rng.integers(6)}",*(m+o*d_+u*rng.uniform(-1.3,1.3)),h(d_),rng.uniform(0,6.28),c=SHIRT[rng.integers(len(SHIRT))])
    if t>8.5 and not(PARK and min(np.hypot(*(m+o*(t-1.5)-q)) for q in PARK[-40:])<6.2) and rng.random()<.5: q=m+o*(t-1.5); PARK.append(q); PKO[(round(float(q[0]),2),round(float(q[1]),2))]=(o,h(t-1.5)-h(t-2.5),t); put(f"T_park{rng.choice(4,p=[.45,.3,.1,.15])}",*q,h(t-1.5),math.atan2(u[1],u[0])+(math.pi if rng.random()<.5 else 0),c=CARC[rng.integers(len(CARC))])
    if t>2 and rng.random()<.16: put("F_bin",*(m+o*(t-.6)),h(t-.6),yaw)
APR=[]; APQ=[]; PARK=[]; PKO={}
def downs(a,b,o,base,top0,fh):
    """负楼层（用户决定 108）：坡地楼朝下坡的一面，路面以下露出多高的墙，就往下排多少层；返回每个开间的层数"""
    L=np.hypot(*(b-a)); k=max(1,round(L/W_)); dn=np.zeros(k,int)
    if L<3 or top0-base<7: return dn
    e=a+np.outer(np.linspace(0,1,k+1),b-a); h=np.max([hat(e+o*t) for t in(.1,1.2,2.4)],0); h=np.maximum(h[1:],h[:-1]); m=(e[1:]+e[:-1])/2
    dn=np.clip(np.floor((top0-h-.6)/fh),0,14).astype(int)
    for j in np.nonzero(dn)[0]:                                          # 紧贴着路的开间不做，免得阳台伸进车道
        if near_road(*(m[j]+o*1.3))[0]<1.: dn[j]=0
    return dn
def inset(q,d):
    """逆时针轮廓向内退 d，转角对接：相邻两面墙在同一条棱上相交，外壳才封闭"""
    e=np.roll(q,-1,0)-q; n=np.c_[-e[:,1],e[:,0]]/np.hypot(*e.T)[:,None]; m=np.roll(n,1,0); r=q+(n+m)/np.maximum(1+(n*m).sum(1),.25)[:,None]*d
    if not Polygon(r).is_valid:                                      # 腰部比两层墙还窄：那几个角少退一些，免得两边的墙互相穿过、翻面
        k=len(q); c=np.array([min(LineString([q[j],q[(j+1)%k]]).distance(Point(q[i])) for j in range(k) if j not in(i,(i-1)%k)) for i in range(k)]); f=np.minimum(1,.35*c/d); r=q+(r-q)*f[:,None]; stat["窄腰楼收薄墙角"]+=1 if d>.25 else 0
        if not Polygon(r).is_valid: print("  内缩仍自交",q.mean(0).round(1),d)
    return r
def lid(g,mat,q,qi,z,col):
    """屋面：沿用外轮廓的三角划分，只把顶点移到内缩后的位置；尖角处内缩轮廓会自交，直接三角化会多出一块"""
    t=G(); t.poly(mat,q,z); [g.add(mat,np.c_[qi[[int(np.argmin(np.hypot(*(q-v[:2]).T))) for v in V]],np.full(3,z)],[[0,1,2]],None,col) for V,*_ in t.d[mat]]
def face(g,mat,P,to,col=(1,1,1,1)):
    """四边形，正面朝 to"""
    P=[np.asarray(p,float) for p in P]; n=np.cross(P[1]-P[0],P[2]-P[0])+np.cross(P[2]-P[0],P[3]-P[0]); g.quad(mat,*(P if n@np.asarray(to,float)>0 else P[::-1]),col=col)
def panel(g,at,rt,u0,u1,v0,v1,mat,col=(1,1,1,1),R=()):
    """一面墙一张皮：at(u,v) 给出平面上的点，rt=±1 为从外面看时 u 向右为正/负。R 里的 (u0,u1,v0,v1,材质,颜色) 是墙面上换材质的格子（窗），不是贴在墙外的另一张面；材质 None 为洞口"""
    R=[r for r in R if r[0]<u1-1e-6 and r[1]>u0+1e-6 and r[2]<v1-1e-6 and r[3]>v0+1e-6]; cut=lambda a,b,L:np.unique(np.round([a,b,*[x for x in L if a<x<b]],6)); U,V=cut(u0,u1,[x for r in R for x in r[:2]]),cut(v0,v1,[x for r in R for x in r[2:4]])
    for a,b in zip(U,U[1:]):
        for c,d in zip(V,V[1:]):
            r=next((r for r in R if r[0]<(a+b)/2<r[1] and r[2]<(c+d)/2<r[3]),None)
            if r and r[4] is None: continue
            l,e=(a,b) if rt>0 else (b,a); x=(lambda u:((u-r[0]) if rt>0 else (r[1]-u))/(r[1]-r[0])) if r else (lambda u:float(u==e)); y=(lambda v:(r[3]-v)/(r[3]-r[2])) if r else (lambda v:float(v==c))
            g.quad(r[4] if r else mat,at(l,c),at(e,c),at(e,d),at(l,d),r[5] if r else col,uv=((x(l),y(c)),(x(e),y(c)),(x(e),y(d)),(x(l),y(d))))
def foot(g,mat,a,b,ai,bi,o,base,top0,fh,dn,z0,z1):
    """一面墙的墙脚与负楼层：层数相同的开间合成一片，下段是埋进山坡的墙脚，上段与街面以上同一种墙芯（退进 0.3 m）。退台的台面、台阶侧面、转角都接上。z0、z1：左右邻墙的墙脚标高"""
    k=len(dn); e=a+np.outer(np.linspace(0,1,k+1),b-a); ei=e-o*.3; ei[0],ei[-1]=ai,bi; u=(*((b-a)/np.hypot(*(b-a))),0); R=np.split(np.arange(k),np.nonzero(np.diff(dn))[0]+1); Z=[z0]+[top0-dn[r[0]]*fh for r in R]+[z1]
    for x,r in enumerate(R):
        i,j=r[0],r[-1]+1; p,q,pi,qi=e[i],e[j],ei[i],ei[j]; z=Z[x+1]; g.quad("Concrete",(*p,base),(*q,base),(*q,z),(*p,z)); g.quad("Concrete",(*p,z),(*q,z),(*qi,z),(*pi,z))
        if dn[r[0]]: g.quad(mat,(*pi,z),(*qi,z),(*qi,top0),(*pi,top0),(.25,.25,.25,1))
        for zn,v,vi,s_ in((Z[x],p,pi,1),(Z[x+2],q,qi,-1)):               # 邻段更高：露出它的端面
            if zn>z+1e-6: face(g,"Concrete",((*v,z),(*vi,z),(*vi,zn),(*v,zn)),np.array(u)*s_)
CUR=None                                                                 # 正在盖的塔楼：裙房、塔身、冠顶同属一栋
def own(q):
    """每栋楼一个网格，按平面位置命名：改一栋不影响别栋"""
    if CUR: return CUR
    c=np.asarray(q)[:,:2].mean(0); k=f"S_{int(round(c[0]))+2000}_{int(round(c[1]))+1000}"; assert k not in shell,k; return k
def building(q,floors,base,top0,style,tint,name="bld",roofz=None,shops=True):
    """q: 逆时针轮廓(米)；base 埋入底标高；top0 首层地坪；按开间逐层布置构件"""
    q=np.asarray(q); fh=3.0; g=shell[own(q)]; t4=(*tint,1); t=style[-1] if style!="glass" else "P"; mat="Tile" if t=="T" else "Plaster"
    n=len(q); top=top0+floors*fh; c0=q.mean(0); lod=near_road(*c0)[0]
    qi,qp=inset(q,.3),inset(q,.2); DN=[]; g.poly("Concrete",q,base,up=False)
    for i in range(n): a,b=q[i],q[(i+1)%n]; e_=(b-a)/np.hypot(*(b-a)); DN.append(downs(a,b,np.array([e_[1],-e_[0]]),base,top0,fh))
    for i in range(n):
        a,b=q[i],q[(i+1)%n]; L=np.hypot(*(b-a))
        u=(b-a)/L; o=np.array([u[1],-u[0]]); yaw=math.atan2(-u[1],-u[0]); a_,b_=qi[i],qi[(i+1)%n]; ap,bp=qp[i],qp[(i+1)%n]
        dn=DN[i]; foot(g,mat,a,b,a_,b_,o,base,top0,fh,dn,top0-DN[i-1][-1]*fh,top0-DN[(i+1)%n][0]*fh); r2=np.random.default_rng([108,int(abs(a.sum())*100),int(abs(b.sum())*100)]); g.quad(mat,(*a_,top0),(*b_,top0),(*b_,top),(*a_,top),(.25,.25,.25,1))
        g.quad(mat,(*a,top),(*b,top),(*b,top+1.1),(*a,top+1.1),t4); g.quad("Concrete",(*bp,top+.02),(*ap,top+.02),(*ap,top+1.1),(*bp,top+1.1)); g.quad("Concrete",(*a,top+1.1),(*b,top+1.1),(*bp,top+1.1),(*ap,top+1.1)); g.quad("Concrete",(*a_,top),(*b_,top),(*b,top),(*a,top))
        if L<.3: continue
        k=max(1,round(L/W_)); sx_=L/k/W_
        mids=a+np.outer((np.arange(k)+.5)/k,b-a); col_=rng.choice(6,k,p=[.26,.2,.18,.1,.2,.06]) if L>5 else np.full(k,5); bk=rng.integers(3,size=k)
        for j in range(k):
            m=mids[j]; dr,ir=near_road(*(m+o*2)); f0=0
            if shops and dr<22 and abs(RZ[ir]-top0)<1.8 and L>5 and hat(m+o*3)[0]<top0+1.2:
                apron(g,a+(b-a)*j/k,a+(b-a)*(j+1)/k,o,top0,yaw)
                put("B_shop",*m,top0,yaw,s=(sx_,1,1)); f0=1; stat["店面"]+=1
                if rng.random()<.9: put("S_h",*(m+o*.12),top0+3.1,yaw,s=(sx_,1,1.35))
                if rng.random()<.4: put("P_awning",*(m+o*.1),top0,yaw,s=(sx_,1,1))
                if floors>3 and rng.random()<.42: put("S_v",*(m+o*.05),top0+7.4+rng.uniform(0,1.5),yaw,s=(1,1.25,rng.uniform(.75,1.2)))
            for f in range(-dn[j],floors):                               # 负数是负楼层：同一列样式、同一染色接着往下排（用户决定 110），只有随机数另取，不打乱上面楼层原有的排布
                if f<0: rg_=r2; stat["负楼层开间"]+=1
                else: rg_=rng
                z=top0+f*fh+(1.0 if f0 and f==0 else 0)
                if f==0 and f0: continue
                if f==1 and f0: put("B_blank_"+t,*m,z,yaw,s=(sx_,1,1),c=tint)
                if style=="glass": put("B_glass",*m,z,yaw,s=(sx_,1,1),c=tint); continue
                ct=col_[j]; r_=rg_.random()
                if ct==5: nme="B_blank_"
                elif ct==4: nme=f"B_balc{bk[j] if r_<.6 else rg_.integers(3)}_"
                else: nme=("B_win_","B_ac_","B_cage_","B_bath_")[ct if r_<.62 or ct==3 else rg_.integers(3)]
                if dr>230 and nme.startswith("B_cage"): nme="B_win_"
                if f==1 and f0 and nme[:5] in("B_ac_","B_cag","B_bal"): nme="B_win_" if j%3 else "B_bath_"      # 店招正上方不挂空调外机、防盗网
                put(nme+t,*m,z,yaw,s=(sx_,1,1),c=tuple(np.clip(np.array(tint)*rg_.uniform(.93,1.05),0,1)))
    lid(g,"Plaster",q,qp,top+.02,col=tuple(np.array([(.30,.30,.29),(.24,.235,.22),(.34,.24,.19),(.22,.27,.25)][rng.integers(4)]))+(.9,));
    if floors>19:                                                    # 高楼轮廓灯
        lc=[(1,.62,.28,1),(.25,.75,1,1),(1,.3,.55,1),(.55,.9,1,1),(1,.8,.5,1)][rng.integers(5)]; vert=rng.random()<.5
        for i in range(n):
            a,b=q[i],q[(i+1)%n]; L=np.hypot(*(b-a))
            if L<4: continue
            o=np.array([(b-a)[1],-(b-a)[0]])/L; ya=math.atan2(*(b-a)[::-1]); g.box("Glow",(*((a+b)/2+o*.15),top+1.2),(L,.35,.6),lc,ya)
            if vert: zl=top0-fh*min(int(DN[i][0]),int(DN[i-1][-1])); g.box("Glow",(*(a+o*.12),(zl+top)/2),(.45,.45,top-zl),lc,ya)
    L1=np.hypot(*(q[1]-q[0])); yw=math.atan2(*(q[1]-q[0])[::-1]); pg=Polygon(q).buffer(-3)
    if pg.area>14:
        x0,y0,x1,y1=pg.bounds
        for nm,p_ in(("R_hut",.9),("R_tank",.8),("R_tank",.4),("R_ant",.5),("R_green",.7),("R_green",.4),("R_shed",.3)):
            if rng.random()<p_ and style!="glass":
                for _ in range(8):
                    v=(rng.uniform(x0,x1),rng.uniform(y0,y1))
                    if pg.contains(Point(v)): put(nm,*v,top+.02,yw+rng.integers(2)*math.pi/2); break
    taken.append(Polygon(q)); stat[name]+=1
W_=3.3
def ring_(c,u,v,wa,wb,ex,tw,z,m=36):
    th=np.arange(m+1)*2*np.pi/m; cx,sy=np.cos(th).round(12),np.sin(th).round(12); x=np.sign(cx)*abs(cx)**ex*wa/2; y=np.sign(sy)*abs(sy)**ex*wb/2; ct,st_=math.cos(tw),math.sin(tw); x,y=x*ct-y*st_,x*st_+y*ct; return np.c_[c+np.outer(x,u)+np.outer(y,v),np.full(m+1,z)]
def curtain(g,rs_,col=(.6,.6,.6,1)):
    """幕墙放样：UV 按 3.3 m 开间 × 3.6 m 层高"""
    for A_,B_ in zip(rs_,rs_[1:]):
        L_=np.r_[0,np.cumsum(np.hypot(*np.diff(A_[:,:2],axis=0).T))]; k=round(L_[-1]/3.3); ua=L_/L_[-1]*k; uv=np.vstack([np.c_[ua,A_[:,2]/3.6],np.c_[ua,B_[:,2]/3.6]]); g.strip("Glass",A_,B_,col,uvs=uv,smooth=True)
def bar(g,mat,S,col,closed=False,smooth=False):
    """截面扫成的实体条。S：n×4×3，每个截面四点依次相邻；closed 首尾相接成环，否则两端封口"""
    S=np.asarray(S,float); c=S.mean(1); w=np.arange(len(S) if closed else len(S)-1); v=(w+1)%len(S)
    for k in range(4):
        A,B=S[:,k],S[:,(k+1)%4]; n=np.cross(A[v]-A[w],B[w]-A[w]); g.strip(mat,A,B,col,closed=closed,flip=bool((n*((A+B)[w]/2-c[w])).sum()<0),smooth=smooth)
    if not closed: face(g,mat,S[0],c[0]-c[1],col); face(g,mat,S[-1],c[-1]-c[-2],col)
def band_h(g,mat,P,h,col,dep=.12):
    """水平环带（下沿 P、高 h），向环心方向厚 dep"""
    P=np.asarray(P,float); d=P[:,:2].mean(0)-P[:,:2]; I=P.copy(); I[:,:2]+=d/np.hypot(*d.T)[:,None]*dep; z=np.array([0,0,h]); bar(g,mat,np.stack([P,P+z,I+z,I],1),col,closed=True)
def band_v(g,mat,P,nrm,w,col,dep=.45):
    """竖直点列 P 上的竖向灯条：宽 w 沿水平切向，nrm 为朝外水平法向，向内厚 dep（嵌进幕墙）；两端缩进 2 cm，不与顶面、底面共面"""
    P=np.array(P,float); P[0,2]+=.02; P[-1,2]-=.02; nr=np.asarray(nrm,float); nr=nr/np.maximum(np.hypot(*nr.T),1e-9)[:,None]; tg=np.c_[-nr[:,1],nr[:,0],nr[:,0]*0]*.5*w; I=P.copy(); I[:,:2]-=nr*dep; bar(g,mat,np.stack([P-tg,P+tg,I+tg,I-tg],1),col)
def belt(g,mat,A,e,out,h,col,dep=.7):
    """幕墙外的水平腰线：玻璃环 A、朝外单位向量 e，挑出 out、半高 h，内侧嵌进幕墙"""
    O,I=A.copy(),A.copy(); O[:,:2]+=e*out; I[:,:2]+=e*(out-dep); z=np.array([0,0,h]); bar(g,mat,np.stack([O-z,O+z,I+z,I-z],1),col,closed=True,smooth=True)
def crown(g,c,u,v,wa,wb,z,ex,tw,kind,lc):
    if kind==0:                                                           # 尖塔
        g.tube("Metal",(*c,z),(*c,z+34),.8,.22,n=8,col=(.7,.72,.75,.35)); g.box("Glow",(*c,z+34.2),(.7,.7,.7),(1,.05,.03,1)); [g.tube("Metal",(*(c+u*a*wa*.3+v*b*wb*.3),z),(*c,z+15),.32,n=6,col=(.7,.72,.75,.35)) for a in(-1,1) for b in(-1,1)]
    elif kind==1:                                                         # 格栅冠：24 根斜杆 + 顶环平带
        A=ring_(c,u,v,wa*1.0,wb*1.0,ex,tw,z,48); B=ring_(c,u,v,wa*1.1,wb*1.1,ex,tw+.12,z+11,48); [g.tube("Metal",a,b,.28,n=6,col=(.75,.78,.8,.35)) for a,b in zip(A[::2][:-1],B[::2][:-1])]; band_h(g,"Glow",B[:-1],.35,lc)
    elif kind==2:                                                         # 斜切顶灯环：3 圈平带
        for k in range(3): A=ring_(c,u,v,wa*(1.02-.0*k),wb*1.02,ex,tw,z+1+k*2.2,36); band_h(g,"Glow",A[:-1],.30,lc)
    else: g.tube("Concrete",(*c,z),(*c,z+3),min(wa,wb)*.36,n=20); g.tube("Metal",(*c,z+3),(*c,z+3.5),min(wa,wb)*.46,n=24,col=(.3,.42,.36,.5)); g.box("Glow",(*c,z+4),(.6,.6,.6),(1,.05,.03,1))
def tower(q,floors,base,top0,name):
    """高层：裙房 + 塔身；塔身三类：扭转曲面、退台幕墙、竖肋石材"""
    global CUR
    q=np.asarray(q); CUR=own(q); R=Polygon(q).minimum_rotated_rectangle; e=np.array(R.exterior.coords)[:4]; a,b=np.hypot(*(e[1]-e[0])),np.hypot(*(e[2]-e[1])); u=(e[1]-e[0])/a; 
    if b>a: u=(e[2]-e[1])/b; a,b=b,a
    v=np.array([-u[1],u[0]]); c=np.array(R.centroid.coords[0]); c0_=c; pf=int(rng.integers(3,6)); H=floors*3.3; form=rng.integers(3) if is_north(c[None])[0] else 2; lc=[(1,.62,.28,1),(.25,.75,1,1),(1,.3,.55,1),(.55,.9,1,1),(1,.8,.5,1)][rng.integers(5)]
    building(q,pf,base,top0,rng.choice(["oT","oP"]),TINT[rng.integers(len(TINT))],name); z0=top0+pf*3+.1; zt=top0+H; g=shell[CUR]; a,b=min(a*.86,46),min(b*.86,34)
    if form<2: z0-=.1                                                    # 塔身座进裙房屋面，不留缝
    if form==0:
        tw=rng.uniform(.35,1.1)*rng.choice([-1,1]); ex=rng.uniform(.38,.8); bl=rng.uniform(-.12,.12); n=30; ss=np.linspace(0,1,n+1); f=lambda s_:(1-.24*s_**1.8+bl*math.sin(math.pi*s_)); rs_=[ring_(c,u,v,a*f(s_),b*f(s_),ex,tw*s_,z0+(zt-z0)*s_) for s_ in ss]; curtain(g,rs_)
        for k in range(0,36,9):
            P_=np.array([p_[k]+[*(p_[k][:2]-c)/np.hypot(*(p_[k][:2]-c))*.2,0] for p_ in rs_]); band_v(g,"Glow",P_,P_[:,:2]-c,.35,lc)
        for A_ in rs_[3::4]: belt(g,"Metal",A_[:-1],(A_[:-1,:2]-c)/np.hypot(*(A_[:-1,:2]-c).T)[:,None],.25,.5,(.72,.75,.78,.35))
        g.poly("Concrete",rs_[0][:-1,:2],z0,up=False); fa,ex_,tw_=f(1),ex,tw; g.poly("Concrete",rs_[-1][:-1,:2],zt)
    elif form==1:
        zs=[z0,z0+(zt-z0)*rng.uniform(.45,.6),z0+(zt-z0)*rng.uniform(.75,.86),zt]; ks=[1,rng.uniform(.80,.88),rng.uniform(.6,.72)]
        for i in range(3):
            off=u*a*(1-ks[i])*.25*rng.choice([-1,0,1]); rs_=[ring_(c+off,u,v,a*ks[i],b*ks[i],.12,0,z_,24) for z_ in np.linspace(zs[i],zs[i+1],4)]; curtain(g,rs_); g.poly("Concrete",rs_[-1][:-1,:2],zs[i+1]); g.poly("Concrete",rs_[0][:-1,:2],zs[i],up=False); A=ring_(c+off,u,v,a*ks[i]+.3,b*ks[i]+.3,.12,0,zs[i+1]+.6,24); [g.tube("Glow",p_,r_,.18,n=4,col=lc) for p_,r_ in zip(A,A[1:])]
            for w_,l_,n1,n2 in((u,a*ks[i],v,b*ks[i]),(v,b*ks[i],u,a*ks[i])):
                for t in np.arange(-l_/2+2.2,l_/2-1,3.3*2):
                    for sg in(-1,1): g.box("Metal",(*(c+off+w_*t+n1*sg*(n2/2+.12)),(zs[i]+zs[i+1])/2),(.28,.5,zs[i+1]-zs[i]-.04),(.66,.70,.74,.35),math.atan2(w_[1],w_[0]))
        fa,ex_,tw_=ks[2],.12,0; c=c+off
    else:
        m_=a*rng.uniform(.10,.16); m_=m_ if m_<b*.45 else min(b*.3,max(b-5.4,1.2)/2); pts_=[(-a/2+m_,-b/2),(a/2-m_,-b/2),(a/2,-b/2+m_),(a/2,b/2-m_),(a/2-m_,b/2),(-a/2+m_,b/2),(-a/2,b/2-m_),(-a/2,-b/2+m_)]; qq=np.array([c+u*x+v*y for x,y in pts_]); mid=int((floors-pf)*.72); tn=TINT[rng.integers(len(TINT))]; building(qq,mid,z0-.6,z0,"oP",tn,name+"塔身",shops=False); q3=c+(qq-c)*.8; z2_=z0+mid*3; building(q3,max(floors-pf-mid,3),z2_-.5,z2_,"glass",(.55,.68,.78),name+"塔身",shops=False); zt=z2_+max(floors-pf-mid,3)*3; fa,ex_,tw_=.7,.2,0
    crown(g,c,u,v,a*fa,b*fa,zt,ex_,tw_,int(rng.integers(4)) if is_north(c0_[None])[0] else 3,lc); CUR=None
def seeded(fn,key):                                                     # 每栋楼/每条路用自己的随机种子：局部改动不影响其它网格，烘焙可跳过
    def w(*a,**k):
        global rng
        old=rng; rng=np.random.default_rng(key(*a)); r=fn(*a,**k); rng=old; return r
    return w
tower=seeded(tower,lambda q,*a:[91,int(abs(np.asarray(q)[:,0].mean())*100),int(abs(np.asarray(q)[:,1].mean())*100)])
building=seeded(building,lambda q,*a:[int(abs(np.asarray(q)[:,0].mean())*100),int(abs(np.asarray(q)[:,1].mean())*100)])
def ccw(q): q=np.asarray(q)[:,:2]; q=q[:-1] if np.allclose(q[0],q[-1]) else q; a=np.sum(q[:,0]*np.roll(q[:,1],-1)-q[:,1]*np.roll(q[:,0],-1)); return q if a>0 else q[::-1]
def try_build(q,lv,name,north=False,pad=2.6):
    R=Polygon(q).buffer(0)
    if R.geom_type!="Polygon" or R.area<60 or R.area>6000: return False
    q=ccw(np.array(R.simplify(.6).exterior.coords)); c=q.mean(0)
    if not(-1690<c[0]<890 and -790<c[1]<1690) or R.distance(railL)<7: return False
    if abs(c[0])<75 and abs(c[1])<75 and STATION.distance(R)<4: return False
    if any(R.distance(taken[k])<2.2 for k in near_taken(c)): return False
    h=hat(q); b=h.min()
    if b<4: return False
    lo=b if h.max()-b<9 else h.max()-9; rg=np.array([R.exterior.interpolate(t,True).coords[0] for t in np.linspace(0,1,24,endpoint=False)]); dd,ii_=tr3.query(rg); dd=dd-RW[ii_]/2; kk_=int(np.argmin(dd)); dr,ir=dd[kk_],ii_[kk_]
    if dr<20 and abs(RZ[ir]-lo)<9: lo=RZ[ir]+.12
    if lo<b-1: lo=b
    top=lo+lv*3
    if clash(R,top,pad): return False
    if lv>17 and R.area>260 and (north or rng.random()<.5): tower(q,lv,b-4,lo,name); return True
    tall=lv>20; st="glass" if (north and lv>16 and rng.random()<.75) or (tall and rng.random()<.25) else rng.choice(["oT","oP"]); building(q,lv,b-4,lo,st,TINT[rng.integers(len(TINT))] if st!="glass" else [(.55,.68,.78),(.62,.66,.70),(.72,.62,.5),(.45,.6,.62)][rng.integers(4)],name); return True
cellm=defaultdict(list)
def near_taken(c):
    for k in range(near_taken.n,len(taken)): e=taken[k].centroid; cellm[int(e.x//70),int(e.y//70)].append(k)
    near_taken.n=len(taken); a,b=int(c[0]//70),int(c[1]//70); return [k for i in(-1,0,1) for j in(-1,0,1) for k in cellm[a+i,b+j]]
near_taken.n=0
# 穿楼建筑：OSM 轮廓长 122m 宽 23m，走向 50°
yw=math.radians(50); ux=np.array([math.cos(yw),math.sin(yw)]); uy=np.array([-ux[1],ux[0]]); SC=np.array([-1.5,-2.2]); HL,HW=59.,11.2
R0=lambda a,b:SC+ux*a+uy*b
STATION=Polygon([R0(-HL,-HW),R0(HL,-HW),R0(HL,HW),R0(-HL,HW)])
dc,ic=tr.query(R0(0,HW)); z0=float(Z[ic]); print("车站立面到路边 %.1fm 路面标高 %.1f"%(dc-W[ic]/2,z0)); 
g=G(); FH=3.55; NF=8; PT=z0+NF*FH; OR=(.70,.30,.14,1); WB=(.80,.80,.77,1); g0=min(hat(R0(a,b))[0] for a in(-HL,0,HL) for b in(-HW,HW))-3
P3=lambda a,b,z:(*R0(a,b),z)
nb=30; bw=2*HL/nb; hz0,hz1,hb=60.4,67.6,5.4; zc_=hz1+.02; SF,LF=HW-.15,HW-.3; WINS=[]                 # SF 窗墙面、LF 临街底层店面后的墙面；hz0~hz1、±hb 为列车洞口
for sd in(1,-1):
    b=HW*sd
    for f in range(NF):
        zf=z0+f*FH
        if f==0 and sd>0: continue
        g.box("Plaster",(*R0(0,b+.25*sd),zf+.05),(2*HL+.6,1.1,.55),WB,yw); g.box("Plaster",(*R0(0,b+.02*sd),zf+.62),(2*HL-.1,.35,.62),WB,yw)
        for k in range(nb):
            a=-HL+(k+.5)*bw; [WINS.append((sd,x0,x1,zf+.93,zf+FH-.22,"Window",(1,1,1,1))) for x0,x1 in((a-bw/2+.4,a),(a,a+bw/2-.4))]; [g.box("Paint",(*R0(a+e,b-.1*sd),zf+2.1),(.07,.1,2.5),ALU,yw) for e in(-.9,0,.9)]; g.box("Paint",(*R0(a,b-.1*sd),zf+2.45),(bw-.8,.1,.07),ALU,yw)
            if rng.random()<.3: put("P_ac",*R0(a+rng.uniform(-.8,.8),b+.02*sd),zf+.62,yw+(0 if sd>0 else math.pi))
    for k in range(nb+1): a=-HL+k*bw; g.box("Tile",(*R0(a,b+.12*sd),(z0+FH+PT)/2),(.85,.6,PT-z0-FH),OR,yw)
    if sd>0:
        for k in range(nb): a=-HL+(k+.5)*bw; put("B_shop",*R0(a,b),z0-.05,yw,s=(bw/3.3,1,FH/4)); (put("S_h",*R0(a,b+.15),z0+2.75,yw,s=(bw/3.3,1,.9)) if k%4!=3 else None)
# 楼体外壳：四面墙、底、顶合成一个封闭实体；窗是墙面上的格子。中段是列车穿过的站厅，站厅四壁、地面、顶板与外壳在两端洞口相接
z1_=z0+FH; HI,SI=HL-.3,HW-.45; GT=("Tile",(.86,.87,.85,1)); hole=lambda R:[(-hb-.2,hb+.2,hz0-.2,zc_,None,None)]+R
for sd in(1,-1):
    WN=[r[1:] for r in WINS if r[0]==sd]; panel(g,lambda u,v:P3(u,sd*SF,v),-sd,-HL,HL,z1_,PT,"Plaster",WB,WN); lb=LF if sd>0 else HW; panel(g,lambda u,v:P3(u,sd*lb,v),-sd,-HL,HL,g0,z1_,"Concrete",(1,1,1,1),WN if sd<0 else ())
    panel(g,lambda u,v:P3(u,sd*SI,v),sd,-HI,HI,hz0-.8,zc_,"Plaster",WB,WN); face(g,"Concrete",[P3(x,sd*y,z1_) for x,y in((-HL,SF),(HL,SF),(HL,lb),(-HL,lb))],(0,0,-sd))
for e in(-1,1):
    a=HL*e; GW=[]
    for z_ in(hz0-.35,hz1+.35): g.box("Plaster",(*R0(a,0),z_),(1.4,2*hb+2.4,.7),WB,yw)
    for b_ in(-hb-.4,hb+.4): g.box("Plaster",(*R0(a,b_),(hz0+hz1)/2),(1.4,.8,hz1-hz0),WB,yw)
    for f in range(NF+4):
        zf=hz0-3.4-f*3.2
        if zf<z0-6: break
        for b_ in(-8.2,-3.,3.,8.2): GW.append((b_-.6,b_+.6,zf,zf+1.5,"Window",(1,1,1,1))); g.box("Paint",(*R0(a+.05*e,b_),zf+.75),(.1,.06,1.5),ALU,yw); g.box("Concrete",(*R0(a+.1*e,b_),zf-.06),(.3,1.4,.1),yaw=yw)
    at_=lambda u,v:P3(a,u,v); panel(g,at_,e,-HW,LF,g0,z1_,*GT,GW); panel(g,at_,e,-SF,SF,z1_,PT,*GT,hole(GW)); panel(g,lambda u,v:P3(HI*e,u,v),-e,-SI,SI,hz0-.8,zc_,*GT,hole([]))
    g.box("Tile",(*R0(a-.05*e,(HW+LF)/2),(g0+z1_)/2),(.1,HW-LF,z1_-g0),GT[1],yw)                                             # 临街底层转角：店面后退处的山墙端柱
    [face(g,"Tile",[P3(HI*e,sd*(hb+.2),hz0-.2),P3(a,sd*(hb+.2),hz0-.2),P3(a,sd*(hb+.2),zc_),P3(HI*e,sd*(hb+.2),zc_)],(*(-uy*sd),0),GT[1]) for sd in(-1,1)]; [face(g,"Concrete",[P3(HI*e,-hb-.2,z_),P3(a,-hb-.2,z_),P3(a,hb+.2,z_),P3(HI*e,hb+.2,z_)],(0,0,d_)) for z_,d_ in((hz0-.2,1),(zc_,-1))]
    b_=9.7
    for k_,(u0,u1) in enumerate(((180,333),(354,499),(519,675),(691,842))):   # 山墙竖排站名：一字一格正排
        m_=(u0+u1)/2/1024; zt_=PT-2.4-k_*2.35; fcq=[P3(a+.12*e,b_-1.05,zt_-2.1),P3(a+.12*e,b_+1.05,zt_-2.1),P3(a+.12*e,b_+1.05,zt_),P3(a+.12*e,b_-1.05,zt_)]; ul,ur=m_-80/1024,m_+80/1024
        g.quad("StationSign",*(fcq if e>0 else [fcq[1],fcq[0],fcq[3],fcq[2]]),(1,1,1,1),uv=((ul,.70),(ur,.70),(ur,.06),(ul,.06)))
# 车站内部：站台、立柱、顶灯
for sd in(-1,1):
    g.box("Concrete",(*R0(0,sd*8.2),61.6),(2*HL-1.42,5.6,1.7),yaw=yw); [g.box("Plaster",(*R0(a,sd*6.4),65.05),(.9,.9,5.3),(.72,.22,.16,1),yw) for a in np.arange(-54,55,9.)]; [g.box("Glow",(*R0(a,sd*7.6),67.2),(1.8,.25,.06),(.95,.97,1,1),yw) for a in np.arange(-56,57,4.)]; g.box("Paint",(*R0(0,sd*5.6),63.),(2*HL-4,.05,1.1),(.55,.6,.6,.2),yw)
for x_,y0_,y1_,z_,d_ in((HI,-SI,SI,zc_,-1),(HI,-SI,SI,hz0-.8,1),(HL,-SF,SF,PT,1),(HL,-HW,LF,g0,-1)): face(g,"Concrete",[P3(-x_,y0_,z_),P3(x_,y0_,z_),P3(x_,y1_,z_),P3(-x_,y1_,z_)],(0,0,d_))
for b_ in(-HW,HW): g.box("Plaster",(*R0(0,b_),PT+.5),(2*HL+.6,.35,1.1),WB,yw)
for a_ in(-HL,HL): g.box("Plaster",(*R0(a_,0),PT+.5),(.35,2*HW,1.1),WB,yw)
g.quad("StationSign",P3(9,HW+1.0,z0+FH+.9),P3(-9,HW+1.0,z0+FH+.9),P3(-9,HW+1.0,z0+FH+5.4),P3(9,HW+1.0,z0+FH+5.4)) 
for f in range(1,NF+1): g.box("Glow",(*R0(0,HW+.83),z0+f*FH-.32),(2*HL,.05,.07),(1,.66,.32,1),yw)
for e in(-1,1):
    for b_ in(-hb-.4,hb+.4): g.box("Glow",(*R0((HL+.75)*e,b_),(hz0+hz1)/2),(.08,.12,hz1-hz0),(.2,1,.8,1),yw)
    g.box("Glow",(*R0((HL+.75)*e,0),hz1+.1),(.08,2*hb+.9,.12),(.2,1,.8,1),yw)
M["L_station"]=(g,1,0); g=G(); ac(g,0,.0); PARTS["P_ac"]=g; M["P_ac"]=(g,0,1)
for k,(a0,a1,fl) in enumerate(((-55,-21,13),(-17,17,13),(21,55,12))):    # 三栋淡绿塔楼，进退折线轮廓
    m=(a0+a1)/2; q=[R0(a0,-9.5),R0(m-4,-9.5),R0(m-4,-7),R0(m+4,-7),R0(m+4,-9.5),R0(a1,-9.5),R0(a1,8.5),R0(m+7,8.5),R0(m+7,6.2),R0(m-7,6.2),R0(m-7,8.5),R0(a0,8.5)]; building(q,fl,PT-.5,PT,"oP",(.78,.90,.83),"车站塔楼",shops=False)
    for e in(-1,1): g=M["L_station"][0]; [g.box("Plaster",(*R0(m+e*5+x,y),PT+fl*3+2.6),(.4,.4,3.4),(.78,.9,.83,1),yw) for x in(-2,2) for y in(-3,3)]; g.box("Plaster",(*R0(m+e*5,0),PT+fl*3+4.4),(5.,7.,.35),(.78,.9,.83,1),yw)
for a in np.arange(-56,57,3.4): put("R_green",*R0(a,HW-1.2),PT+.05,yw); put("V_vine",*R0(a,HW+.25),PT+.9,yw) if rng.random()<.6 else None
taken.append(STATION)
gp=G(); q_=[P3(a,HW+b,z0-.03) for a,b in((-75,13.8),(-75,-.2),(75,-.2),(75,13.8))]; b_=[(x,y,z-1.7) for x,y,z in q_]; gp.quad("Paver",*q_); gp.quad("Concrete",*b_[::-1]); [gp.quad("Concrete",q_[i],b_[i],b_[(i+1)%4],q_[(i+1)%4]) for i in range(4)]      # 广场：1.7 m 厚的封闭平台，底埋进地里；伸进路面的角由 road_clip.py 压到路面以下
for a in np.arange(-54,58,18.): put("V_tree2",*R0(a,HW+9.5),z0-.1,rng.uniform(0,6),s=(rng.uniform(.75,.9),)*3); gp.box("Concrete",(*R0(a,HW+9.5),z0+.15),(1.7,1.7,.4),yaw=yw)
for a in(-40,-8,26):                                                   # 公交站棚
    c=R0(a,HW+12.4); [gp.box("Metal",(*R0(a+x,HW+12.9),z0+1.3),(.09,.09,2.6),(.25,.28,.3,.4),yw) for x in(-3.6,0,3.6)]; gp.box("Metal",(*R0(a,HW+12.3),z0+2.65),(8,1.9,.1),(.2,.35,.32,.4),yw); gp.box("Glow",(*R0(a+2.4,HW+12.9),z0+1.35),(2.2,.12,1.5),(.8,.95,1,1),yw); gp.box("Paint",(*R0(a-1.4,HW+12.6),z0+.45),(3.6,.4,.08),(.45,.28,.16,.6),yw)
M["W_plaza"]=(gp,1,0)
for _ in range(34):                                                    # 站前广场：等车、拍照、逛店的人
    a_,b_=rng.uniform(-54,54),HW+rng.uniform(1.2,12); p_=R0(a_,b_); put(f"H_stand{rng.integers(6)}",*p_,z0-.03,yw+math.pi/2+(math.pi if rng.random()<.6 else 0)+rng.uniform(-.8,.8),c=SHIRT[rng.integers(len(SHIRT))])
PLAZA_W=[np.array([[*R0(a_,HW+b_),z0-.03] for a_ in A_]) for b_,A_ in((3.2,np.linspace(-66,66,23)),(6.,np.linspace(-66,66,23)),(11.,np.linspace(-66,66,23)))]
taken.append(Polygon([R0(-78,HW),R0(78,HW),R0(78,HW+14),R0(-78,HW+14)]))
# ---------- 朝天门未来主义地标：四座风帆塔 + 空中水晶连廊 ----------
def sail(c,t,wa,wb,H,bow,name):
    """弧面收分塔身：wa 沿排向、wb 进深，bow 为朝江面外鼓量；竖向亮边 + 每 5 层横向灯带"""
    g=G(); u=np.array([math.cos(t),math.sin(t)]); v=np.array([-u[1],u[0]]); zb=float(min(hat(rect(*c,wa,wb,t)).min(),hat(c)[0])); zs=np.linspace(0,1,41); rs_=[]; m_=28; th=np.arange(m_)*2*np.pi/m_
    for s_ in zs:
        k=(1-.55*s_**2.2); off=bow*math.sin(math.pi*min(s_*.85+.05,1)); x=np.sign(np.cos(th))*abs(np.cos(th))**.55*wa/2*k; y=np.sign(np.sin(th))*abs(np.sin(th))**.55*wb/2*k+off; rs_.append(np.c_[c+np.outer(x,u)+np.outer(y,v),np.full(m_,zb-6+(H+6)*s_)])
    curtain(g,[np.vstack([A_,A_[:1]]) for A_ in rs_])
    g.poly("Metal",rs_[-1][:,:2],zb+H,(.6,.65,.7,.3)); g.poly("Concrete",rs_[0][:,:2],rs_[0][0,2],up=False)
    for k_ in(0,m_//2):
        P_=[]; nr_=[]
        for A_ in rs_: d_=(A_[k_][:2]-A_[:,:2].mean(0)); d_=d_/np.hypot(*d_)*.25; P_.append([*(A_[k_][:2]+d_),A_[k_][2]]); nr_.append(d_)
        band_v(g,"Glow",np.array(P_),np.array(nr_),.45,(.45,.85,1,1))
    for A_ in rs_[3::3]:
        e=A_[:,:2]-A_[:,:2].mean(0); e/=np.hypot(*e.T)[:,None]; belt(g,"Metal",A_,e,.22,.45,(.7,.74,.78,.35))
    M[name]=(g,1,0); return zb,rs_
def landmark():
    sp=[d for d in RD if "螺旋塔" in d["n"]]; c0=np.vstack([d["P"] for d in sp]).mean(0); best=None
    for x in np.arange(-420,421,20.):
        for y in np.arange(-420,421,20.):
            c=c0+(x,y); dist=math.hypot(x,y)
            if best and dist>best[0]: continue
            if not(-1660<c[0]<860 and -760<c[1]<1660) or not is_north(c[None])[0]: continue
            for t in np.arange(0,math.pi,math.pi/12):
                u=np.array([math.cos(t),math.sin(t)]); cs=[c+u*o for o in(-81,-27,27,81)]; Rs=[Polygon(rect(*k,30,24,t)) for k in cs]
                if any(hat(k)[0]<5 or water(k)[0] or clash(R,1e3,2.) for k,R in zip(cs,Rs)): continue
                best=(dist,cs,t); break
    if not best: print("地标：未找到空地"); return
    _,cs,t=best; v=np.array([-math.sin(t),math.cos(t)]); tw=c0-np.mean(cs,0); sg=1 if tw@v>0 else -1; hs=[]; H_=[215,262,262,215]
    zt=min(hat(c)[0] for c in cs)+205
    for i,(c,h) in enumerate(zip(cs,H_)): zb,_r=sail(c,t,28,22,h-(hat(c)[0]-min(hat(k)[0] for k in cs)),6*sg,f"L_sail{i}"); taken.append(Polygon(rect(*c,34,36,t)))
    g=G(); a,b=cs[0]-(cs[3]-cs[0])*.12,cs[3]+(cs[3]-cs[0])*.12; n=60; ax=a+np.outer(np.linspace(0,1,n),b-a)+v*sg*7; th=np.arange(18)*2*np.pi/18; rr=np.sqrt(np.clip(1-(np.linspace(-1,1,n))**8,.02,1)); ring=[np.c_[ax+np.outer(rr*math.cos(q)*13,v),zt+rr*math.sin(q)*7.5+6*(1-np.linspace(-1,1,n)**2)] for q in th]
    for k in range(18): g.strip("Glass",ring[k],ring[(k+1)%18],(.5,.5,.5,1),smooth=True,flip=True)
    for e_,d_ in((0,-1),(-1,1)): g.add("Glass",[ring[k][e_] for k in range(18)],[(0,k,k+1)[::d_] for k in range(1,17)],None,(.5,.5,.5,1))      # 两端封口
    for k in(0,9):
        for p_,q_ in zip(ring[k],ring[k][1:]): g.tube("Glow",p_,q_,.5,n=5,col=(1,.72,.38,1),cap=2)
    for i in range(0,n,6): [g.tube("Metal",ring[k][i]*1.,ring[(k+1)%18][i]*1.,.30,n=6,col=(.8,.84,.88,.3),cap=2) for k in range(18)]
    M["L_skybridge"]=(g,1,0); print("地标中心",np.mean(cs,0).round(0),"朝向 %.0f° 距螺旋塔 %.0f m 连廊标高 %.0f"%(math.degrees(t),best[0],zt))
def rect(x,y,a,b,t): c,s=math.cos(t),math.sin(t); return [(x+c*a/2*i-s*b/2*j,y+s*a/2*i+c*b/2*j) for i,j in((-1,-1),(1,-1),(1,1),(-1,1))]
landmark()
if LAY:
    miss=[]
    for q,lv,nm_,nor,pad,st_ in LAY["rec"]:
        rng.bit_generator.state=st_
        if not try_build(q,lv,nm_,nor,pad): miss.append((nm_,Polygon(q).centroid.coords[0]))
    rng.bit_generator.state=LAY["rs1"]; print("按原版布局重放",len(LAY["rec"]),"栋，因道路/轨道调整让位",len(miss),[(n,round(c[0]),round(c[1])) for n,c in miss])
else:
    for e in json.load(open("stage1/data/osm_buildings.json"))["elements"]:
        q=np.array([(p["lon"],p["lat"]) for p in e["geometry"]]); far_=q[0,0]>106.56
        if len(q)<4 or e["id"]==481835399: continue
        q=ctm2l(np.c_[(q[:,0]-CLO)*CKX,(q[:,1]-CLA)*KY]) if far_ else np.array([xy(b,a) for a,b in q])
        if far_ and (~is_north(q)|(distance(points(q),SHORE)<CHANNEL+45)).any(): continue
        try: lv=int(float(e["tags"].get("building:levels",0)))
        except ValueError: lv=0
        lv=lv or int(rng.choice([6,8,11,18,26] if not far_ else [8,14,22,30,38],p=[.3,.3,.2,.12,.08] if not far_ else [.2,.2,.25,.2,.15])); try_build(q,min(lv,60),"OSM轮廓",far_)
    def rect(x,y,a,b,t): c,s=math.cos(t),math.sin(t); return [(x+c*a/2*i-s*b/2*j,y+s*a/2*i+c*b/2*j) for i,j in((-1,-1),(1,-1),(1,1),(-1,1))]
    for x,y,a,b,t,_ in sv["roofs"]:
        if is_north(np.array([[x,y]]))[0]: continue
        q=rect(x,y,min(a,45),min(b,24),t)
        if not onroad(Polygon(q),3.5): try_build(q,int(rng.choice([6,7,8,9,12,17,24],p=[.12,.2,.25,.18,.12,.08,.05])),"卫星屋顶")
    # 漏检居民区补楼：非林地、非水面、不压路，朝向顺等高线
    gxy=np.array([(x,y) for x in np.arange(-900,880,15.) for y in np.arange(-780,1100,15.)]); gxy=gxy+rng.uniform(-4,4,gxy.shape); ok=(~is_north(gxy))&(forest(gxy)<(.42 if True else 0))&(np.hypot(gxy[:,0]+20,gxy[:,1]-60)>95)&(~water(gxy))
    for p in rng.permutation(gxy[ok]):
        if np.hypot(*(p-(620,60)))<150: continue                              # 体育场
        e=9.; gr=np.array([hat(p+(e,0))[0]-hat(p-(e,0))[0],hat(p+(0,e))[0]-hat(p-(0,e))[0]]); t=math.atan2(gr[1],gr[0])+math.pi/2 if np.hypot(*gr)>1 else rng.uniform(0,3.14)
        a,b=rng.uniform(16,30),rng.uniform(11,15); q=rect(*p,a,b,t)
        if not onroad(Polygon(q),5): try_build(q,int(rng.choice([6,7,8,9,12,18],p=[.15,.25,.25,.2,.1,.05])),"推断补楼")
for k,g in shell.items(): M[k]=(g,1,0)
# 店前铺装范围内把地形压到铺装以下
tv=M["W_terrain"][0].d["Ground"][0][0]; tkd=cKDTree(tv[:,:2]); nlow=0
for q_,z_ in APQ:
    c_=q_.centroid; ids=np.array(tkd.query_ball_point((c_.x,c_.y),math.sqrt(q_.area)+9),int)
    if len(ids): ids=ids[distance(points(tv[ids,:2]),q_)<4.2]; nlow+=int((tv[ids,2]>z_-.4).sum()); tv[ids,2]=np.minimum(tv[ids,2],z_-.4)
print("压低地形点",nlow); APT=STRtree([q for q,_ in APQ])
# ---------- 轻轨：双梁 + T 形墩 + 检修道 ----------
g=G()
fb_=curves.spline(np.c_[rp,rz]); qb_=curves.adaptive(fb_,0,len(rp)-1,.008,sub=4,longest=6); bz_=fb_(qb_)[:,2]; bp_=fb_(qb_)[:,:2]; bt_=fb_(np.minimum(qb_+.02,len(rp)-1))[:,:2]-fb_(np.maximum(qb_-.02,0))[:,:2]; bt_/=np.hypot(*bt_.T)[:,None]; bn_=np.c_[-bt_[:,1],bt_[:,0]]
for o in(1.95,-1.95):
    pr=[(-.43,-.0),(-.43,-.45),(-.3,-.6),(-.3,-1.),(-.43,-1.15),(-.43,-1.5),(.43,-1.5),(.43,-1.15),(.3,-1.),(.3,-.6),(.43,-.45),(.43,0)]; A=[np.c_[bp_+bn_*(o+a),bz_+b] for a,b in pr]
    for i in range(12): g.strip("Concrete",A[i],A[(i+1)%12],smooth=False,flip=True)
    for e in(0,-1):                                                     # 工字形截面的端面：上翼缘、腹板、下翼缘
        d_=(*(bt_[e]*(1 if e else -1)),0); v_=[a[e] for a in A]; [face(g,"Concrete",[v_[i] for i in q_],d_) for q_ in((0,1,10,11),(1,2,9,10),(2,3,8,9),(3,4,7,8),(4,5,6,7))]
    for a in(-.47,.47): bar(g,"Metal",np.stack([np.c_[bp_+bn_*(o+a+d),bz_-.8+e] for d,e in((-.03,-.05),(.03,-.05),(.03,.05),(-.03,.05))],1),(.35,.33,.3,.5))
M["L_beam"]=(g,0,0); stp=6
for k in range(2,len(rp)-2,stp):
    y_=math.atan2(*td[k][::-1]); 
    if abs(rs[k]-s0)<62: continue
    c=rp[k]; gd=hat(c)[0]; hb_=rz[k]-1.5-1.7-gd+3; ids=tr3.query_ball_point(c,9.5)
    if any(RZ[q]<rz[k] and np.hypot(*(RP[q]-c))<RW[q]/2+1.8 for q in ids) or water(c)[0]: continue
    if hb_<3.4: continue
    put("M_cap",*c,rz[k]-1.5,y_+math.pi/2); put("M_col",*c,rz[k]-3.1,y_,s=(1,1,hb_)); stat["轻轨墩"]+=1
# 轨道压在路上方的区段：门式墩横跨路面，立柱落在护栏外
RT=cKDTree(rp); PORT=[]
def under_rail(p,z,h,r=3.6):
    d,k=RT.query(p); return bool(d<r and z<rz[k] and z+h>rz[k]-1.9)
def portals():
    g=G(); last=-99.
    def free(c,zc):
        if any(np.hypot(*(RP[q]-c))<RW[q]/2+.95 and RZ[q]<zc for q in tr3.query_ball_point(c,9)): return False
        return not any(taken[t].distance(Point(c))<1. for t in near_taken(c)) and not water(c)[0]
    for k in range(2,len(rp)-2):
        if rs[k]-last<29 or abs(rs[k]-s0)<62: continue
        c=rp[k]; ids=[q for q in tr3.query_ball_point(c,9.5) if RZ[q]<rz[k]-4 and np.hypot(*(RP[q]-c))<RW[q]/2+1.8]
        if not ids: continue
        q=min(ids,key=lambda q:np.hypot(*(RP[q]-c))); t=td[k]; n=ln[k]; m=float((RP[q]-c)@n); zt=rz[k]-1.5
        lo=min(m-RW[q]/2-1.25,-3.1); hi=max(m+RW[q]/2+1.25,3.1)
        while lo>-24 and not free(c+n*lo,zt): lo-=.5
        while hi<24 and not free(c+n*hi,zt): hi+=.5
        if lo<=-24 or hi>=24 or hi-lo>27 or any(np.hypot(*(c+n*x-np.array(o[:2])))<9 for x in(lo,hi) for o in PORT): continue
        L_=hi-lo; y=math.atan2(n[1],n[0]); mid=c+n*(lo+hi)/2; hb=1.15 if L_<17 else 1.5
        u=np.linspace(-1,1,17); top=np.full(17,zt); bot=zt-hb-.55*np.abs(u)**5; e=[mid+n*x*(L_/2+.8) for x in u]                 # 横梁：等高顶面，两端加腋
        bar(g,"Concrete",np.stack([np.c_[[p+t*d for p in e],z_] for d,z_ in((-.8,bot),(.8,bot),(.8,top),(-.8,top))],1),(1,1,1,1))
        for x in(lo,hi): p=c+n*x; gz=hat(p)[0]-2.5; zb=bot[0]+.3; g.box("Concrete",(*p,(gz+zb)/2),(1.3,1.5,zb-gz),yaw=y); PORT.append((*p,zt)); taken.append(Point(p).buffer(1.2))
        last=rs[k]; stat["轻轨门式墩"]+=1
    if g.d: M["L_portal"]=(g,1,0)
portals(); PTT=cKDTree(np.array(PORT)[:,:2]) if PORT else None
# ---------- 每条路：路面(旗舰除外)、标线、护栏、桥墩、沿线布置 ----------
PW=(0,0,1,1,2,3,3,4,5,6,7,7); LOOPS=[]; MOV=[]
for w_ in PLAZA_W:
    LOOPS.append(np.vstack([w_,w_[::-1]+[*(uy*.7),0],w_[:1]]))
    for s_ in np.arange(rng.uniform(0,9),262,13.): MOV.append((f"H_walk{PW[rng.integers(len(PW))]}",len(LOOPS)-1,s_,1.15,SHIRT[rng.integers(len(SHIRT))]))
lamps=[]; SHP=np.array([x[:2] for x in I["B_shop"]]); SHT=cKDTree(SHP); BOARDS=[]; lamps+=[(q[0],q[1],q[2]+8.8) for k in(0,1) for q in I[f"F_table{k}"]][::2]; SPT=cKDTree(np.array([x[:2] for k,v in I.items() if k.startswith('B_') for x in v]))   # 广告牌避让楼体
def below(X,z):
    """挡墙护坡下面有什么：X 平面点 n×2，z 该处护坡面标高 → 地形最低标高、铺装标高（无则 nan）、下面是否有路"""
    lo=tv[tkd.query(X,k=6)[1],2].min(1); pv=np.full(len(X),np.nan); rd=np.zeros(len(X),bool)
    for i,k in zip(*APT.query(points(X),predicate="intersects")): v=APQ[k][1]; pv[i]=v if v<z[i] and not pv[i]>v else pv[i]
    for i,L in enumerate(tr3.query_ball_point(X,12)): L=np.array(L,int); rd[i]=len(L)>0 and bool(((np.hypot(*(RP[L]-X[i]).T)<RW[L]/2+1)&(RZ[L]<z[i]-1.5)).any())
    return lo,pv,rd
BARE=lambda p:np.hypot(*(np.asarray(p)-(-1193,837.5)))<11                # 用户同意去掉的护坡：悬在店门前平台上空，只此一处，留挡墙不留坡
ROCK=lambda p:np.hypot(*(np.asarray(p)-(-870.1,526.)))<7                 # 这里的护坡断面用岩土材质
def retaining(g,E,D,Ze,hw,seg,mur,uvs,name):
    """挡墙 + 墙后护坡：每一连续段是一个封闭实体（有底、有端面、护坡有外侧面，墙脚埋进地形）。护坡悬在铺装或道路上空时做成 0.3 m 厚的板，下面立柱。
    seg：各段起止站点 (i,j)，相邻段共用同一截面，因此只在断开处、做法改变处封端"""
    U=np.unique(np.array(seg)); h=Ze+hw; zt=np.zeros(len(E)); rr=np.full(len(E),7.5); a_,b_=np.array(seg).T
    for _ in range(12):                                                  # 内弯半径不到 7.5 m：护坡收窄到外沿不倒退，免得叠到自己上面
        bad=((E[b_]+D[b_]*rr[b_][:,None]-E[a_]-D[a_]*rr[a_][:,None])*(E[b_]-E[a_])).sum(1)<0
        if not bad.any(): break
        rr[np.r_[a_[bad],b_[bad]]]*=.88
    stat["护坡收窄的断面"]+=int((rr[U]<7.5).sum()); zt[U]=[hat(E[i]+D[i]*rr[i])[0]+.1 for i in U]; f=np.array([0,.2,.42,.64,.83,1.]); R=1.15+(rr[U]-1.15)[:,None]*f
    zs=(h-.05)[U][:,None]*(1-f)+zt[U][:,None]*f; lo,pv,rd=[x.reshape(R.shape) for x in below((E[U][:,None]+D[U][:,None]*R[:,:,None]).reshape(-1,2),zs.ravel())]; S={}
    for n,i in enumerate(U): S[i]=dict(low=min(lo[n].min(),np.nanmin(np.r_[pv[n]-.4,9e9]),Ze[i])-1.,hang=bool(rd[n,1:].any() or np.nanmax(np.r_[zs[n]-pv[n],0])>=1.15),foot=Ze[i]-1. if rd[n,0] else min(Ze[i]-1.,lo[n,0]-1.),pv=pv[n],rd=rd[n])
    kind=lambda i,j:0 if BARE((E[i]+E[j]+(D[i]+D[j])*4.)/2) else 2 if S[i]["hang"] or S[j]["hang"] else 1; K={x:kind(*x) for x in seg}; pre={y:x for x,y in seg}; nxt=dict(seg)
    def prof(i,k):
        """截面点（离路边距离, 标高），依次绕一圈；k：0 只有墙，1 墙 + 埋到地下的护坡，2 墙 + 护坡板"""
        l=S[i]["low"] if k==1 else S[i]["foot"]; b,c=(h[i]-.35,zt[i]-.3) if k==2 else (l,l); q=[(.75,l),(.75,Ze[i]-1),(.75,h[i]),(1.15,h[i])]+([(1.15,h[i]-.05),(rr[i],zt[i]),(rr[i],c),(1.15,b)] if k else [])+[(1.15,l)]*(k!=1); return np.array([(*(E[i]+D[i]*r),z) for r,z in q])
    W_=1 if sum((E[j]-E[i])[0]*D[i][1]-(E[j]-E[i])[1]*D[i][0] for i,j in seg)<0 else -1                  # 整条墙同一绕向：内弯处护坡会自己叠上，逐面判断朝向反而会翻错
    for (i,j),m,uv in zip(seg,mur,uvs):
        k=K[i,j]; A,B=prof(i,k),prof(j,k); cm="Ground" if ROCK(E[i]+D[i]*4) else "Concrete"; mt=["Concrete","Mural" if m else "Concrete","Concrete"]+(["Concrete","Ground",cm,"Concrete"] if k else ["Concrete"])+["Concrete"]*(k==2)+["Concrete"]
        for x in range(len(A)):
            y=(x+1)%len(A); q=[A[x],B[x],B[y],A[y]]; q=q[1:]+q[:1] if k and x==6 else q; g.quad(mt[x],*q[::-W_],uv=(uv if x==1 else ((0,1),(1,1),(1,0),(0,0)))[::-W_])      # 护坡底面与顶面沿同一条对角线分，扭曲时上下两面才不会互相穿出
        for e,C,o,d in((i,A,(pre[i],i) if i in pre else None,1),(j,B,(j,nxt[j]) if j in nxt else None,-1)):
            if o and K[o]==k: continue
            [g.quad(mt_,*[C[x] for x in q_][::-W_*d]) for q_,mt_ in(((0,2,3,-1),"Concrete"),*([((4,5,6,7),cm)] if k else []))]; stat["挡墙封端"]+=1
    last=None; H_=[]                                                      # 挑出的护坡板：外沿下每 3.6 m 一根立柱，落在铺装上，避开已摆好的人和街具
    for i in U:
        if not any(K.get(x)==2 for x in seg if i in x) or S[i]["rd"].any(): continue
        z=S[i]["pv"][-2]; p=E[i]+D[i]*(rr[i]-.3)
        if not zt[i]-z>1.2 or last is not None and np.hypot(*(p-last))<3.6: continue
        if any(np.hypot(q[0]-p[0],q[1]-p[1])<.65 and abs(q[2]-z)<2 for a,v in I.items() if a[:2] in("H_","F_","T_") for q in v): continue
        last=p; t=(E[min(i+1,len(E)-1)]-E[i-1]); g.box("Concrete",(*p,(z-.3+zt[i]-.2)/2),(.3,.3,zt[i]-.2-z+.3),yaw=math.atan2(t[1],t[0])); stat["护坡板立柱"]+=1
    return K,S
def dress(rid,P,Z,W,ds,closed,name):
    global B0
    N=len(P); big="跨江桥" in name; span=(0,-1)
    T=np.gradient(P,axis=0) if not closed else np.roll(P,-1,0)-np.roll(P,1,0); T=T/np.maximum(np.hypot(*T.T),1e-9)[:,None]; Nl=np.c_[-T[:,1],T[:,0]]; an=np.unwrap(np.arctan2(T[:,1],T[:,0])); K=np.gradient(an)/ds; K[abs(K)>.3]=0
    if rid==0: EL_,ER_,ZL_,ZR_=EL,ER,ZL,ZR
    else: EL_,ER_=P+Nl*(W/2)[:,None],P-Nl*(W/2)[:,None]; ZL_=ZR_=Z
    ELx,ERx,ZLx,ZRx=EL_,ER_,ZL_,ZR_; OP=OPN[rid]
    def other(ids,i):
        dj=abs(RJ[ids]-i); dj=np.minimum(dj,N-dj) if closed else dj; return (RI[ids]!=rid)|(dj*ds>25)
    ii=np.arange(N); per=int(30/ds); phl=np.minimum(ii%per,per-ii%per)*ds; phr=np.minimum((ii+per//2)%per,per-(ii+per//2)%per)*ds; gl=np.exp(-(phl/7.5)**2); gr=np.exp(-(phr/7.5)**2)
    ov=gaussian_filter1d((Z-hat(P)>6).astype(float),2)>.5; g=G(); tone=(1,.58,.24,1) if rid%3 else (.25,.72,1,1)
    for s in(1,-1):
        e=(EL_ if s>0 else ER_)+Nl*s*.37; ze=(ZL_ if s>0 else ZR_)
        for i in range(N-1):
            if ov[i] and ov[i+1] and not OP[0 if s>0 else 1][i]: q_=[(*e[i],ze[i]-.70),(*e[i+1],ze[i+1]-.70),(*e[i+1],ze[i+1]-.38),(*e[i],ze[i]-.38)]; g.quad("Glow",*(q_[::-1] if s>0 else q_),tone)
    if g.d: M[f"W_led{rid}"]=(g,0,0)
    if not rid:
        v_=M["W_road"][0].d["Asphalt"][0]; v_[3][:N,3]=np.clip(.12+.8*gl+.25*gr,0,.97); v_[3][N:2*N,3]=np.clip(.12+.8*gr+.25*gl,0,.97)
    if rid:
        cg=np.ones((2*N,4)); cg[:N,3]=np.clip(.12+.8*gl+.25*gr,0,.97); cg[N:,3]=np.clip(.12+.8*gr+.25*gl,0,.97); g=G(); FL,FR=curves.spline(np.c_[EL_,Z]),curves.spline(np.c_[ER_,Z]); qf=np.unique(np.r_[np.arange(N),curves.adaptive(lambda q:np.c_[FL(q),FR(q)],0,N-1,.012,longest=1.)]); CG=curves.polyline(np.c_[cg[:N,3],cg[N:,3]])(qf); cg=np.ones((2*len(qf),4)); cg[:len(qf),3]=CG[:,0]; cg[len(qf):,3]=CG[:,1]; el,er=FL(qf),FR(qf); nf=el[:,:2]-er[:,:2]; nf/=np.hypot(*nf.T)[:,None]; zf_=el[:,2]
        g.strip("Asphalt",el,er,cg,flip=True,smooth=True); M[f"W_road{rid}"]=(g,1,0); g=G(); d_=np.full(N,1.2)
        hid=(np.minimum(hat(EL_),hat(ER_))>Z-1.15)&(hat(P)>Z-1.15); hid&=np.roll(hid,1)&np.roll(hid,-1); sg_=hid[np.clip(np.round(qf).astype(int),0,N-1)]; stat["省去埋在土里的桥底段"]+=int(sg_.sum())
        for a_ in np.split(np.arange(len(qf)),np.nonzero(np.diff(sg_.astype(int)))[0]+1):
            if not sg_[a_[0]]: a_=np.arange(max(a_[0]-1,0),min(a_[-1]+2,len(qf))); g.strip("Concrete",np.c_[el[a_,:2]+nf[a_]*.35,zf_[a_]-1.2],np.c_[er[a_,:2]-nf[a_]*.35,zf_[a_]-1.2],flip=False)
        for s in(1,-1):
            e=(EL_ if s>0 else ER_)+Nl*s*.35; gd=hat(e+Nl*s*1.5); bt=np.where(Z-gd<7,np.minimum(gd-1.5,Z-1.2),Z-1.2); g.strip("Concrete",np.c_[e,Z-1.1],np.c_[e,bt],flip=s<0)
            e=el[:,:2]-nf*.42 if s>0 else er[:,:2]+nf*.42; g.strip("Paint",np.c_[e+nf*.07,zf_+.015],np.c_[e-nf*.07,zf_+.015],(.72,.72,.68,.6),flip=True)
        for i in range(0,N-1,3): a_,b_=P[i],P[i+1]; g.quad("Paint",(*(a_-Nl[i]*.07),Z[i]+.015),(*(b_-Nl[i]*.07),Z[i+1]+.015),(*(b_+Nl[i]*.07),Z[i+1]+.015),(*(a_+Nl[i]*.07),Z[i]+.015),(.75,.62,.18,.6))
        M[f"W_deck{rid}"]=(g,0,0)
        if big:                                                          # 斜拉桥：单独建模，见 bridge.py（用户决定 105）
            g,cb_,span=bridge.build(rid,P,Z,W,T,Nl,ds,hat(P),0.); x_=bridge.check(P,Z,W,Nl,cb_); assert x_==(0,0),x_; stat[f"斜拉索{rid}"]=len(cb_)
            for s in(1,-1): e=(EL_ if s>0 else ER_)+Nl*s*.45; i_=e-Nl*s*.13; bar(g,"Glow",np.stack([np.c_[e,Z-.25],np.c_[e,Z-.5],np.c_[i_,Z-.5],np.c_[i_,Z-.25]],1),(1,.62,.30,1))
            M[f"W_bridge{rid}"]=(g,0,0)
    def fin(g,gs_):
        for k_,g_,c_ in(("W_wall",g,1),("W_side",gs_,0)):
            if g_.d: M[f"{k_}{rid}"]=(g_,c_,0)
    # 护栏：混凝土底座 + 双钢管；碰撞仍用 C_rail 的平滑内侧面
    g=G()
    for s,E_,Ze in((1,ELx,ZLx),(-1,ERx,ZRx)):
        D=Nl*s; o_=OP[0 if s>0 else 1]
        for ix in runs(o_,closed):
            a0_=int(ix[0]); fE=(curves.spline if rid else curves.polyline)(np.c_[E_,Ze],closed); fD=curves.polyline(D,closed); hi_=a0_+len(ix)-1
            if not closed: hi_=min(hi_,N-1)
            fq_=np.linspace(a0_,hi_,max(int((hi_-a0_)*4),1)+1); bl_=in_lane(fE(fq_)) if rid else np.zeros(len(fq_),bool)      # 伸进行车线的护栏端头让开
            for a_ in np.split(np.arange(len(fq_)),np.nonzero(np.diff(bl_.astype(int)))[0]+1):
                if bl_[a_[0]] or len(a_)<3: continue
                qg=curves.adaptive(fE,fq_[a_[0]],fq_[a_[-1]],.025,sub=2 if rid else 1,longest=12); eg=fE(qg); dg=fD(qg); dg/=np.hypot(*dg.T)[:,None]; guard(g,eg[:,:2],dg,eg[:,2],flip=s<0)
            for i in ix[:-1]:
                if not(rid and in_lane([(*E_[i],Ze[i])])[0]): put("F_post",*(E_[i]+D[i]*.17),Ze[i]+.5,np.arctan2(*T[i][::-1]))
    M[f"W_guard{rid}"]=(g,int(rid>0),int(rid==0))
    # ---------- 桥墩 ----------
    over=Z-hat(P); wat=water(P)
    for n_,i in enumerate(range(0,N,max(1,int(26/ds)))):
        if over[i]>6 and not(over[i]>45 and n_%2):
            d=np.hypot(*(P-P[i]).T); low=np.zeros(1,bool); q_=np.array(tr3.query_ball_point(P[i],14)); low=(np.hypot(*(RP[q_]-P[i]).T)<RW[q_]/2+2.6)&(RZ[q_]<Z[i]-5)
            if low.any() or span[0]<=i<=span[1]: continue                   # 有索段由主塔承重，不立墩
            y_=math.atan2(*T[i][::-1]); put("M_cap",*P[i],Z[i]-1.2,y_+math.pi/2,s=(W[i]/6.6,1.2,1)); put("M_col",*P[i],Z[i]-2.7,y_,s=(1.25,1.3,over[i]+3)); stat["桥墩"]+=1
    # ---------- 沿线：挡墙、彩绘、人行道、路灯、电杆、树、爬藤 ----------
    g=G(); gs_=G()
    for s in(1,-1):
        D=Nl*s; E_=ELx if s>0 else ERx; Ze=ZLx if s>0 else ZRx; hh=hat(E_+D*7)-Ze; ok=(hh>1.3)&(abs(hat(E_+D*3)-Ze)<14)&(over<3)
        ow=OP[0 if s>0 else 1]; ow=ow|np.roll(ow,1)|np.roll(ow,-1); ok&=~ow; ok&=~np.array([STATION.distance(Point(p))<24 and rid==0 for p in E_])
        for i in range(N):                                               # 不压到其它路段
            if ok[i]:
                ids=np.array(tr3.query_ball_point(E_[i]+D[i]*1.2,9)); oth=other(ids,i)&(abs(RZ[ids]-Z[i])<9)
                if oth.any(): ok[i]=False
        hw_=np.clip(gaussian_filter1d(np.where(ok,hh,0),3,mode="wrap" if closed else "nearest"),1.6,7.5)
        seg=[(i,(i+1)%N) for i in range(N if closed else N-1) if ok[i] and ok[(i+1)%N]]; MU=[]; UV=[]
        for i,j in seg:
            mur=rid==0 and np.hypot(*(E_[i]-(-20,20)))<190 and hw_[i]>2.6 and s<0; u0,u1=(i*ds/16.)%1,(i*ds/16.)%1+ds/16.; UV.append(((-u0 if mur else u0,1),(-u1 if mur else u1,1),(-u1 if mur else u1,0),(-u0 if mur else u0,0))); MU.append(mur); stat["彩绘挡墙段" if mur else "挡墙段"]+=1
        KS,SS=retaining(g,E_,D,Ze,hw_,seg,MU,UV,name) if seg else ({},{})
        for (i,j),mur in zip(seg,MU):
            z_a,h0=Ze[i],hw_[i]
            if rng.random()<(.12 if mur else .34): put("V_vine",*(E_[i]+D[i]*.72),z_a+h0,math.atan2(*(-D[i])[::-1])-math.pi/2,s=(rng.uniform(.6,1.7),1,rng.uniform(.4,1.6)),c=(rng.uniform(.6,1),)*3)
            if rng.random()<.5:
                r_=rng.uniform(1.8,3.2); z_=z_a+h0-.5
                if KS[i,j]==0: q_=np.atleast_2d(E_[i]+D[i]*r_); l_,v_,_=below(q_,[z_]); z_-=z_a+h0-.05-(v_[0] if np.isfinite(v_[0]) else l_[0])           # 这段没有护坡，长在下面的平台上
                put("V_bush",*(E_[i]+D[i]*r_),z_,rng.uniform(0,6),s=(1.2,)*3)
        gd=hat(E_+D*2.2); flat_=(abs(gd-Ze)<2.2)&~ok&(over<3)&~ow
        rs=np.random.default_rng(9000+rid*2+(s>0)); fr_=[i for i in range(4,N-4) if flat_[i-2:i+3].all()]; bus=[]; bk=[]             # 公交站亭、单车、花箱：先占位，行道树避让
        for i in fr_:
            if all(abs(i-b)*ds>260 for b in bus) and SHT.query(E_[i]+D[i]*2.2)[0]>4 and rs.random()<.25: bus.append(i); put(f"F_bus{rs.integers(4)}",*(E_[i]+D[i]*2.35),Ze[i]+.12,math.atan2(*(-D[i])[::-1])-math.pi/2); stat["公交站"]+=1; [put(f"H_stand{rs.integers(6)}",*(E_[i]+D[i]*1.75+T[i]*x),Ze[i]+.12,math.atan2(*(-D[i])[::-1])+rs.uniform(-.7,.7),c=SHIRT[rs.integers(len(SHIRT))]) for x in(-2.1,-.9,.3,1.9) if rs.random()<.6]
            elif all(abs(i-b)*ds>16 for b in bus) and all(abs(i-b)*ds>42 for b in bk) and rs.random()<.3:
                bk.append(i); y_=math.atan2(*(-D[i])[::-1])-math.pi/2
                if rs.random()<.55: c_=[(.80,.52,.03),(.05,.38,.72),(.10,.55,.35)][rs.integers(3)]; [put("F_bike",*(E_[i]+D[i]*2.35+T[i]*x),Ze[i]+.12,y_+rs.uniform(-.12,.12),c=c_) for x in np.arange(rs.integers(3,7))*.62-1.5]
                else: [put("F_planter",*(E_[i]+D[i]*2.75+T[i]*x),Ze[i]+.12,y_) for x in(-1.7,0,1.7)]
        ra=np.random.default_rng(9500+rid*2+(s>0)); ad=[]                         # 街边灯箱广告：人行道外侧，正对来车略偏
        for i in fr_:
            if all(abs(i-b)*ds>14 for b in bus+bk) and all(abs(i-b)*ds>55 for b in ad) and SHT.query(E_[i]+D[i]*2)[0]>2 and ra.random()<.4: ad.append(i); put(f"F_ad{ra.integers(4)}",*(E_[i]+D[i]*2.1),Ze[i]+.12,math.atan2(*T[i][::-1])-math.pi/2+ra.uniform(-.25,.25)); stat["灯箱广告"]+=1
        for i in fr_:                                                    # 大型广告牌：路外 5.5 m，前后净空，牌面迎车
            p=E_[i]+D[i]*6.2; q=np.array(tr3.query_ball_point(p,9.5),int); far_ok=all(np.hypot(*(p-b))>170 for b in BOARDS)
            if far_ok and abs(hat(p)[0]-Ze[i])<2.5 and SHT.query(p)[0]>9 and SPT.query(p)[0]>9 and not other(q,i).any() and ra.random()<.6: BOARDS.append(p); put(f"F_board{len(BOARDS)%8}",*p,min(hat(p)[0],Ze[i]),math.atan2(*T[i][::-1])-math.pi/2+ra.uniform(-.2,.2)); stat["大型广告牌"]+=1
        bk=bk+ad; nt=[]
        for i in range(2,N-2):
            if ok[i-1:i+2].all() and hw_[i-1:i+2].min()>3.6 and not(rid==0 and s<0 and np.hypot(*(E_[i]-(-20,20)))<195) and all(abs(i-b)*ds>18 for b in nt) and ra.random()<.3: nt.append(i); put(f"F_note{ra.integers(3)}",*(E_[i]+D[i]*.74),Ze[i]+.95,math.atan2(*(-D[i])[::-1])-math.pi/2); stat["张贴栏"]+=1
        nobus=lambda i:all(abs(i-b)*ds>5.5 for b in bus) and all(abs(i-b)*ds>3.2 for b in bk)
        for i in range(N):
            j=(i+1)%N
            if not closed and j==0: continue
            if flat_[i] and flat_[j]:
                a0,b0=E_+D*.36,E_+D*3.2; q=[(*a0[i],Ze[i]+.12),(*a0[j],Ze[j]+.12),(*b0[j],Ze[j]+.12),(*b0[i],Ze[i]+.12)]; gs_.quad("Paver",*(q if s<0 else q[::-1])); q=[(*b0[i],Ze[i]+.12),(*b0[j],Ze[j]+.12),(*b0[j],Ze[j]-2),(*b0[i],Ze[i]-2)]; gs_.quad("Concrete",*(q if s<0 else q[::-1])); stat["人行道段"]+=1
                if i%(3 if rid==0 else 4)==0 and nobus(i) and SHT.query(E_[i]+D[i]*2)[0]>10: put("V_tree2",*(E_[i]+D[i]*2.0),Ze[i]+.1,rng.uniform(0,6),s=(rng.uniform(.8,1.1),)*3,c=(rng.uniform(.8,1),)*3)
                if i%17==4 and nobus(i): put("F_cabinet",*(E_[i]+D[i]*2.7),Ze[i]+.12,math.atan2(*(-D[i])[::-1])-math.pi/2)
        i=0
        while i<N:                                                        # 人行道往返路线
            j=i
            while j<N and flat_[j]: j+=1
            if (j-i)*ds>26:
                ix=np.arange(i,j)[::2]; w1=np.c_[E_[ix]+D[ix]*1.05,Ze[ix]+.12]; w2_=np.c_[E_[ix]+D[ix]*1.6,Ze[ix]+.12][::-1]; lp=np.vstack([w1,w2_,w1[:1]]); LL=np.hypot(*np.diff(lp[:,:2],axis=0).T).sum(); LOOPS.append(lp); v_=rng.uniform(1.0,1.45)
                for s_ in np.arange(rng.uniform(0,30),LL,rng.uniform(26,48)): MOV.append((f"H_walk{PW[rng.integers(len(PW))]}",len(LOOPS)-1,s_,v_,SHIRT[rng.integers(len(SHIRT))]))
            i=j+1
        stepL=int(30/ds)
        for i in range(0 if s>0 else stepL//2,N,stepL):
            if ow[i]: continue
            c=E_[i]+D[i]*.55; ids=np.array(tr3.query_ball_point(c,8)); 
            if (other(ids,i)&(RZ[ids]>Z[i]-4)&(RZ[ids]<Z[i]+11)).any() or under_rail(c-D[i]*1.2,Ze[i],9.6,4.6): continue
            y_=math.atan2(*(-D[i])[::-1])-math.pi/2; put("F_lamp",*c,Ze[i]-.1,y_); lamps.append((*(c-D[i]*2.4),Ze[i]+9.0)); stat["路灯"]+=1
        pol=[i for i in range(3,N,int(34/ds)) if (flat_[i] or ok[i]) and not under_rail(E_[i]+D[i]*2,Ze[i],14,7)]; prev=None
        for i in pol if s<0 else []:
            c=E_[i]+D[i]*(1.7 if ok[i] else 2.9); zb=Ze[i]+(hw_[i]-.3 if ok[i] else 0); y_=math.atan2(*T[i][::-1])+math.pi/2; put("F_pole",*c,zb,y_)
            if prev and np.hypot(*(c-prev[0]))<48:
                for o_,dz in((-.75,8.3),(-.35,8.3),(.35,8.3),(.75,8.3),(-.55,7.6),(.55,7.6)):     # 6 根电线：上横担 4 根、下横担 2 根
                    p0=np.array([*(prev[0]+D[i]*o_),prev[1]+dz]); p1=np.array([*(c+D[i]*o_),zb+dz]); t_=np.linspace(0,1,7)[:,None]; w=p0*(1-t_)+p1*t_; w[:,2]-=(1.1+rng.uniform(0,.5))*4*(t_*(1-t_))[:,0]
                    for u_,v_ in zip(w,w[1:]): gs_.tube("Paint",u_,v_,.022,n=6,col=(.03,.03,.03,.6),cap=False)
            prev=(c,zb)
        curv0=curv_=gaussian_filter1d(K,2,mode="wrap" if closed else "nearest")
        for i in range(0,N,3):
            if not ow[i] and abs(curv_[i])>1/45 and np.sign(curv_[i])!=s: put("F_chevron",*(E_[i]+D[i]*.45),Ze[i]+.55,math.atan2(*(-D[i])[::-1])-math.pi/2,s=(1 if s*1>0 else -1,1,1))
    rs=np.random.default_rng(7000+rid); gk=G(); zm=Z if rid else (ZL_+ZR_)/2; w2=W/2; opn=OP[0]|OP[1]; slope=(ZL_-ZR_)/W                # 路面细节：箭头、斑马线、补丁、井盖、雨水篦
    zat=lambda i,o:zm[i]+slope[i]*o
    def pq(m,i,al,o,L_,w_,col,dz=.018):                                     # 以第 i 点为原点：沿路 al、横向 o（左正）处的矩形
        A=[]
        for a_,b_ in((0,-1),(1,-1),(1,1),(0,1)): f_=(al+a_*L_)/ds; k=int(np.floor(f_)); f_-=k; k0,k1=((i+k)%N,(i+k+1)%N) if closed else (min(max(i+k,0),N-1),min(max(i+k+1,0),N-1)); q=(P[k0]+Nl[k0]*(o+b_*w_/2))*(1-f_)+(P[k1]+Nl[k1]*(o+b_*w_/2))*f_; A.append((*q,zat(k0,o+b_*w_/2)*(1-f_)+zat(k1,o+b_*w_/2)*f_+dz))
        gk.quad(m,*A,col)
    def tri_(i,al,o,sg): 
        k=(i+int(al/ds))%N; b=P[k]+Nl[k]*o; t_,n_=T[k]*sg,Nl[k]*sg; p=[b-n_*.42,b+t_*1.5,b+n_*.42]; gk.add("Paint",[(*x,zat(k,o)+.02) for x in p],[[0,1,2]],None,(.74,.74,.70,.6))
    lanes=((-.25,1),(.25,1 if rid==0 else -1)); step=max(int(78/ds),1)
    for i in range(step//2,N-int(12/ds),step):
        if opn[max(i-3,0):i+4].any() or W[i]<6.4: continue
        for f_,sg in lanes: o=W[i]*f_; pq("Paint",i,0,o,3.0,.16,(.74,.74,.70,.6)); tri_(i,3.0 if sg>0 else 0.0,o,sg)
    cw=[]
    for i in range(int(40/ds),N-int(40/ds),max(int(6/ds),1)):               # 斑马线：两侧都平缓、附近无路口的直段
        if (cw and (i-cw[-1])*ds<190) or opn[i-6:i+7].any() or W[i]<7 or over[i]>3 or abs(curv0[i])>1/90 or rs.random()>.35: continue
        cw.append(i); n_=int((W[i]-1.2)//1.0); [pq("Paint",i,-2,(k_-(n_-1)/2)*1.0,4.,.48,(.76,.76,.73,.6)) for k_ in range(n_)]; [pq("Paint",i,al,sd*W[i]*.25,.35,W[i]*.5-.9,(.76,.76,.73,.6)) for al,sd in(((-4.6,-1),(-4.6,1)) if rid==0 else ((-4.6,-1),(4.2,1)))]; stat["斑马线"]+=1
        [pq("Paint",i,al+dl,sd*W[i]*.25+dw,1.1,.13,(.76,.76,.73,.6)) for sd,al in((-1,-32),(1,-32 if rid==0 else 31)) for dl in(0,) for dw in(-.5,.5)]
    for i in range(3,N-6,max(int(11/ds),1)):
        if rs.random()<.42: pq("Asphalt",i,rs.uniform(0,3),rs.uniform(-.34,.34)*W[i],rs.uniform(1.2,7.5),rs.uniform(.7,2.2),(*([rs.uniform(.50,.78)]*3),.25),.006)
        if rs.random()<.36 and W[i]>6: o=W[i]*(.25*(1 if rs.random()<.5 else -1)+rs.uniform(-.06,.06)); put("F_manhole",*(P[i]+Nl[i]*o),zat(i,o)+.004,rs.uniform(0,6)); stat["井盖"]+=1
        if i%2==0: sd=1 if rs.random()<.5 else -1; o=sd*(w2[i]-.42); put("F_drain",*(P[i]+Nl[i]*o),zat(i,o)+.004,math.atan2(*T[i][::-1]))
    M[f"W_marks{rid}"]=(gk,0,0); last=-999
    for i in range(int(50/ds),N-int(30/ds),max(int(9/ds),1)):                # 悬臂指路牌（右侧立柱，牌面迎车）
        if (i-last)*ds<330 or W[i]<8.4 or opn[max(i-3,0):i+4].any() or abs(curv0[i])>1/120: continue
        c=P[i]-Nl[i]*(w2[i]+.62); ids=np.array(tr3.query_ball_point(P[i],13)); 
        if (other(ids,i)&(RZ[ids]>Z[i]-4)&(RZ[ids]<Z[i]+13)).any() or under_rail(P[i],Z[i],8,9) or (rid==0 and STATION.distance(Point(P[i]))<45): continue
        last=i; put(f"F_guide{rs.integers(4)}",*c,ZR_[i]-.1,math.atan2(*Nl[i][::-1])); stat["指路牌"]+=1
    fin(g,gs_)
dress=seeded(dress,lambda rid,*a:[777,rid])
for k,d in enumerate(RD): dress(k,d["P"],d["Z"],d["W"],d["ds"],d["closed"],d["n"])
def clear_view(names,x0,x1,y0,y1):                                        # 牌面前的视线通道里不种树
    T_=np.array(I["V_tree2"]); keep=np.ones(len(T_),bool)
    for n in names:
        for q in I.get(n,()): d=T_[:,:2]-np.array(q[:2]); c_,s_=math.cos(q[3]),math.sin(q[3]); lx=d[:,0]*c_+d[:,1]*s_; ly=-d[:,0]*s_+d[:,1]*c_; keep&=~((lx>x0)&(lx<x1)&(ly>y0)&(ly<y1)&(abs(T_[:,2]-q[2])<7))
    I["V_tree2"]=[t for t,k in zip(I["V_tree2"],keep) if k]; stat["为视线移走的树"]+=int((~keep).sum())
clear_view([f"F_guide{i}" for i in range(4)],-3,8,-3,34); clear_view([f"F_board{i}" for i in range(8)],-5,5,-20,20); clear_view([f"F_ad{i}" for i in range(4)],-2.2,2.2,-6,6)
build_junctions()
for n_ in [k for k in I if k.startswith(("V_","F_","H_stand"))]:          # 门式墩立柱位置、轨道下方净空不足处的树和街具让开
    hgt=dict(V_tree0=11.,V_tree1=10.,V_tree2=7.5).get(n_,0); K_=[]
    for q in I[n_]:
        if PTT is not None and n_!="F_post" and PTT.query(q[:2])[0]<1.25 and abs(q[2]-hat(q[:2])[0])<9: continue
        if hgt and under_rail(q[:2],q[2],hgt*q[7],4.8): continue
        K_.append(q)
    stat["给轨道让开"]+=len(I[n_])-len(K_); I[n_]=K_
for r,d in enumerate(RD):                                                  # 车流：旗舰以外的路，右侧通行，端头掉头
    n_=len(d["P"]); 
    if r==0 or n_*3<120 or d["W"].min()<8.4: continue
    P_=d["P"]; T_=np.gradient(P_,axis=0); T_/=np.maximum(np.hypot(*T_.T),1e-9)[:,None]; nn=np.c_[-T_[:,1],T_[:,0]]; o_=d["W"]*.23; ix=np.r_[np.arange(3,n_-4,2),n_-4]; f_=np.c_[P_[ix]-nn[ix]*o_[ix,None],d["Z"][ix]]; b_=np.c_[P_[ix]+nn[ix]*o_[ix,None],d["Z"][ix]][::-1]
    arc=lambda k,sg:np.array([[*(P_[k]+(-nn[k]*math.cos(t)*sg+T_[k]*sg*math.sin(t)*.9)*o_[k]),d["Z"][k]] for t in np.linspace(0,math.pi,8)[1:-1]])
    lp=np.vstack([f_,arc(ix[-1],1),b_,arc(ix[0],-1),f_[:1]]); LL=np.hypot(*np.diff(lp[:,:2],axis=0).T).sum(); LOOPS.append(lp); v_=rng.uniform(9.5,14); s_=rng.uniform(0,40); rr=np.random.default_rng(500+r)
    while s_<LL-14: MOV.append((f"T_car{rr.choice(5,p=[.42,.24,.17,.11,.06])}",len(LOOPS)-1,s_,v_,CARC[rr.integers(len(CARC))])); s_+=rr.uniform(38,120)
_nf=0                                                                       # 旗舰环线车流：单行双车道（发卡弯只有 9 m，对向会顶牛），右道慢、左道稀疏且快，起点附近留空
_d=RD[0]; _T=np.roll(_d["P"],-1,0)-np.roll(_d["P"],1,0); _T/=np.hypot(*_T.T)[:,None]; _n=np.c_[-_T[:,1],_T[:,0]]; _o=gaussian_filter1d(np.minimum(_d["W"]*.255,_d["W"]/2-1.95),4,mode="wrap"); _rr=np.random.default_rng(4242); _hw=(_d["W"]/2)
for sg,(g0,g1) in((-1,(90,180)),(1,(170,340))):
    zz_=(ZL if sg>0 else ZR); zz_=_d["Z"]+(zz_-_d["Z"])*_o/_hw; lp=np.c_[_d["P"]+_n*(sg*_o)[:,None],zz_]; lp=np.vstack([lp,lp[:1]]); SL=np.r_[0,np.cumsum(np.hypot(*np.diff(lp[:,:2],axis=0).T))]; LOOPS.append(lp); s_=_rr.uniform(20,60)
    while s_<SL[-1]-60:
        q=lp[np.searchsorted(SL,s_)-1,:2]
        if np.hypot(*(q-_d["P"][0]))>85: MOV.append((f"T_car{_rr.choice(5,p=[.42,.24,.17,.11,.06])}",len(LOOPS)-1,s_,_rr.uniform(11.5,14) if sg<0 else _rr.uniform(15.5,18.5),CARC[_rr.integers(len(CARC))])); _nf+=1
        s_+=_rr.uniform(g0,g1)
print("旗舰环线车流",_nf)
print("道路段",len(RD),"总长 %.1f km"%(sum(len(d["P"])*d["ds"] for d in RD)/1000))
# ---------- 植被：按卫星图林地密度 ----------
st=6.2; gxy=np.array([(x,y) for x in np.arange(-1650,880,st) for y in np.arange(-780,1650,st)]); gxy=gxy+rng.uniform(-2.6,2.6,gxy.shape); nr=is_north(gxy); f=np.where(nr,.35*(rng.random(len(gxy))<.4),forest(gxy)); f=np.where(np.hypot(*gxy.T)<900,f,f*.75); near_=np.hypot(*gxy.T)<750; f=np.where(near_&~nr,np.maximum(f,.34),np.maximum(f,.16)); ok=(rng.random(len(gxy))<f*1.15)&((~water(gxy))|nr)
Tt=STRtree([q.buffer(2.2) for q in taken]); dr,ir=tr3.query(gxy); hg=hat(gxy); ok&=hg>4; ok&=SHT.query(gxy)[0]>9; ok&=~((dr<RW[ir]/2+3.4)&(hg<RZ[ir]+3))
if LAY:
    ok[:]=False; rng.bit_generator.state=LAY["rs2"]; gxy=np.array([(x,y) for x in np.arange(-1650,880,st) for y in np.arange(-780,1650,st)]); gxy=gxy+rng.uniform(-2.6,2.6,gxy.shape); hg=hat(gxy); dr,ir=tr3.query(gxy); nl=0
    for i,(h0,L_) in LAY["trees"].items():
        p=Point(gxy[i])
        if len(Tt.query(p,predicate="within")) or railL.distance(p)<5.5 or hg[i]<4 or (dr[i]<RW[ir[i]]/2+3.4 and hg[i]<RZ[ir[i]]+3): nl+=1; continue
        room=RZ[ir[i]]-hg[i] if dr[i]<RW[ir[i]]/2+5 else 99
        for n_,t in L_:
            if n_=="V_bush" or room>=7: put(n_,t[0],t[1],t[2]+hg[i]-h0,t[3],t[4],t[5:8],t[8:11])
        stat["树"]+=1
    print("树木按原位重放",stat["树"],"让位",nl)
for i in np.nonzero(ok)[0]:
    p=Point(gxy[i])
    if len(Tt.query(p,predicate="within")) or railL.distance(p)<5.5: continue
    room=RZ[ir[i]]-hg[i] if dr[i]<RW[ir[i]]/2+5 else 99
    if room<7: put("V_bush",*gxy[i],hg[i]-.2,rng.uniform(0,6),s=(rng.uniform(1,1.8),)*3); continue
    k=rng.choice(3,p=[.5,.25,.25]) if room>14 else 2; sc=rng.uniform(.75,1.2); c=rng.uniform(.72,1.05); put(f"V_tree{k}",*gxy[i],hg[i]-.3,rng.uniform(0,6),s=(sc,sc,sc*rng.uniform(.9,1.15)),c=(c*rng.uniform(.9,1.1),c,c*.9)); stat["树"]+=1
    if hg[i]>0 and dr[i]<60: put("V_bush",gxy[i][0]+2,gxy[i][1]+1.5,hg[i]-.3,rng.uniform(0,6),s=(rng.uniform(.9,1.7),)*3)
exec(open("stage2/scripts/far.py").read())
# ---------- 真车型替换：轿车/SUV 占位模型 → 第三阶段的经典车；0/1 类按街头常见度抽车型和该车原厂色，2 类为出租车，公交保留 ----------
FLEET=dict(santana=16,golf2=11,p406=13,v60=13,e30m3=8,evo9=8,ae86=7,r34=6,supra=5,fd3s=5,p993=4,r35=4,nsx=3,f40=1)
_W,_K,_S,_B,_R,_G=(.72,.72,.70),(.010,.011,.013),(.46,.47,.48),(.02,.06,.20),(.38,.014,.012),(.12,.125,.13)
FCOL=dict(santana=[(.60,.60,.58),_W,(.22,.02,.02),(.05,.09,.16),_G],golf2=[_R,_W,(.02,.09,.05),_G,(.05,.10,.25)],p406=[(.03,.07,.16),_S,(.03,.10,.08),_G,_K],v60=[(.55,.56,.56),_K,(.08,.12,.17),_W,(.20,.17,.13)],e30m3=[_R,_W,_K,_S],evo9=[_W,_R,_S,(.02,.08,.32)],ae86=[_W,_W,_R],r34=[(.015,.07,.34),_S,_W,_G],supra=[(.62,.12,.01),_K,_W,_R],fd3s=[(.50,.36,.01),_R,_K,_W],p993=[_S,_K,_R,(.03,.10,.07)],r35=[_G,_W,_K,_R],nsx=[_R,_K,_S],f40=[(.50,.010,.008)])
def real_cars():
    import os; ok=[k for k in FLEET if os.path.exists(f"stage3/build/{k}.pkl")]; w=np.array([FLEET[k] for k in ok],float); w/=w.sum(); r=np.random.default_rng(86)
    def pick(c): k=ok[r.choice(len(ok),p=w)]; return f"T_car_{k}",FCOL[k][r.integers(len(FCOL[k]))]
    TX=(.72,.40,.015)
    for i,m in enumerate(MOV):
        if m[0] in("T_car0","T_car1","T_car3"): n,c=pick(m); MOV[i]=(n,*m[1:4],c)
        elif m[0]=="T_car2": MOV[i]=("T_car_taxi",*m[1:4],TX)
    for o in("T_park0","T_park1","T_park2","T_park3"):
        for q in I.pop(o,[]): n,c=pick(q) if o!="T_park2" else ("T_car_taxi",TX); I[n].append((*q[:8],*c))
    # 停放车占地冲突：杆、树、垃圾桶穿车就撤车；人和小件穿车就撤小件
    def hits(names,q,mx,my):
        L=[]
        for n in names:
            A=np.array([t[:3] for t in I[n]],float).reshape(-1,3); d=A-np.array(q[:3]); c_,s_=math.cos(q[3]),math.sin(q[3]); L+=[(n,j) for j in np.nonzero((abs(d[:,0]*c_+d[:,1]*s_)<mx)&(abs(-d[:,0]*s_+d[:,1]*c_)<my)&(abs(d[:,2])<2.5))[0]]
        return L
    hard=[n for n in I if n.startswith(("V_tree","F_lamp","F_post","F_pole","F_sign","F_bin","F_guide","F_ad","F_bus")) and I[n]]; soft=[n for n in I if n.startswith(("H_","F_table","F_scoot","F_goods","F_bike","F_bulbs")) and I[n]]; kill=set(); nc=0
    wp=[]                                                                    # 行人路线加密到 0.5 m
    for l in {m[1] for m in MOV if m[0].startswith("H_walk")}:
        Pw=np.asarray(LOOPS[l],float); d=np.r_[0,np.cumsum(np.hypot(*np.diff(Pw[:,:2],axis=0).T))]; t=np.arange(0,d[-1],.5); wp.append(np.c_[[np.interp(t,d,Pw[:,j]) for j in range(3)]].T)
    wp=np.vstack(wp); nw=0; done=[]
    for o in [k for k in I if k.startswith("T_car_")]:
        keep=[]
        for q in I[o]:
            o_,sl,t_=PKO.get((round(float(q[0]),2),round(float(q[1]),2)),(np.zeros(2),0,0)); u_=np.array([math.cos(q[3]),math.sin(q[3])]); ok_=None
            def busy(p):
                d=wp-np.array(p[:3]); return bool(((abs(d[:,:2]@u_)<2.55)&(abs(d[:,:2]@[-u_[1],u_[0]])<1.1)&(abs(d[:,2])<2.5)).any() or hits(hard,p,2.4,1.05) or any(np.hypot(p[0]-k_[0],p[1]-k_[1])<5.4 for k_ in done))
            for in_ in np.arange(0,max(t_-3.2,.1),.45):                       # 往店铺一侧挪，也允许前后挪一点；都不行才撤
                for al in (0,1.2,-1.2,2.4,-2.4):
                    p=(q[0]-o_[0]*in_+u_[0]*al,q[1]-o_[1]*in_+u_[1]*al,q[2]-sl*in_,*q[3:])
                    if not busy(p): ok_=p; break
                if ok_: break
            if ok_ is None: nw+=1; continue
            q=ok_; done.append(q)
            kill|=set(hits(soft,q,2.5,1.15)); keep.append(q)
        I[o]=keep
    for n in {x[0] for x in kill}: I[n]=[t for j,t in enumerate(I[n]) if (n,j) not in kill]
    print("撤走压行人路线停放车",nw,"撤走穿杆停放车",nc,"撤走穿车小件",len(kill))
    print("真车型：车流",sum(m[0].startswith("T_car_") for m in MOV),"停放",sum(len(v) for k,v in I.items() if k.startswith("T_car_")),"车型",len(ok))
def slope():
    """地图边缘：地形从四边接着往外下坡入江，与地形边共点；路面下方留 2.5 m 以上净空（按数据的 y 朝向计算，写回时取反）"""
    from scipy.ndimage import gaussian_filter
    import sys; sys.path.append("stage3/scripts"); import seal_road as sr
    f_=np.array([1,-1,1.]); V=M["W_terrain"][0].d["Ground"][0][0]*f_; lo,hi=V[:,:2].min(0),V[:,:2].max(0); T=np.vstack([x[0][x[4]] for k,(g_,*_) in M.items() if sr.ROAD(k) for L in g_.d.values() for x in L])*f_; n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); T=T[abs(n[:,2])>.5*np.linalg.norm(n,axis=1)]; g=np.random.default_rng(3); o_=G()
    for ax,val,sg in((0,hi[0],1),(0,lo[0],-1),(1,lo[1],-1),(1,hi[1],1)):
        i=np.abs(V[:,ax]-val)<.01; o=1-ax; t=V[i,o]; z=V[i,2]; t,ix=np.unique(np.round(t,3),return_index=True); z=z[ix]; tt=np.unique(np.r_[t,np.arange(t[0],t[-1],4.)]); zz=np.interp(tt,t,z); D=np.r_[0,1.5,3.5,6,9,12.5,16.5,21,26,32,39,47,56,66,77,89,102,116,131]
        A,B=np.meshgrid(tt,D,indexing="ij"); n1=gaussian_filter(g.standard_normal(A.shape),(5,1.6),mode="nearest"); n1/=n1.std(); sm=gaussian_filter(zz,6,mode="nearest"); f=np.clip(B/9,0,1); Z=np.where(zz[:,None]>-5.5,zz[:,None]*(1-f)+sm[:,None]*f-B*.92-B*.0022*B+n1*np.clip(B/8,0,1)*2.4,zz[:,None]); Z=np.maximum(Z,-6.)
        P=np.zeros(A.shape+(3,)); P[...,o]=A; P[...,ax]=val+sg*B; pts=P[...,:2].reshape(-1,2); road=sr.near(T,pts,8)
        if len(road): r=np.concatenate([road.mean(1),*[road[:,k] for k in range(3)]]); d,j=cKDTree(r[:,:2]).query(pts,k=24,distance_upper_bound=26); lim=np.where(np.isfinite(d),r[np.minimum(j,len(r)-1),2]-2.6+np.maximum(d-7,0)*.9,1e9).min(1).reshape(A.shape); lim[:,0]=1e9; Z=np.minimum(Z,np.maximum(lim,-6)); Z[:,0]=zz
        P[...,2]=Z; n,m=A.shape; I_=np.arange(n*m).reshape(n,m); F=np.concatenate([np.stack([I_[:-1,:-1],I_[1:,:-1],I_[1:,1:]],-1).reshape(-1,3),np.stack([I_[:-1,:-1],I_[1:,1:],I_[:-1,1:]],-1).reshape(-1,3)]); Q=P.reshape(-1,3); F=F[Q[F][:,:,2].max(1)>-5.9]
        fc=lambda F:-np.cross(Q[F[:,1]]-Q[F[:,0]],Q[F[:,2]]-Q[F[:,0]]); F=np.where((fc(F)[:,2]<0)[:,None],F[:,::-1],F); nr=fc(F); N=np.zeros_like(Q); [np.add.at(N,F[:,k],nr) for k in range(3)]; u_,iv=np.unique(F,return_inverse=True); o_.add("Ground",(Q*f_)[u_],iv.reshape(-1,3),N=((N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None])*f_)[u_])
    M["W_slope"]=(o_,1,0); print("地图边缘江坡三角形",o_.tris())
def finish_meshes():
    """弯道分段平面改连续法线；地形换误差驱动网格；所有网格无损清理"""
    t0=sum(M[k][0].tris() for k in M); v0=sum(len(x[0]) for k in M for L in M[k][0].d.values() for x in L)
    d_=M["W_terrain"][0].d["Ground"]; tv=d_[0][0]; ny_,nx=len(gy),len(gx); H_=tv[:,2].reshape(ny_,nx); Q_=np.c_[np.tile(gx,ny_),np.repeat(gy,nx)]; dn,ii=tr3.query(Q_); dn=dn-RW[ii]/2; tol=np.interp(dn,[7,30,120,400],[.04,.10,.25,.45]); tol=np.where(H_.ravel()<-5.9,.02,tol)
    from scipy.interpolate import RectBivariateSpline
    V,N_,F,err=curves.terrain(gx,gy,H_,tol.reshape(H_.shape),keep=dn<12); print("地形 %d → %d 三角形，最大误差/容差 %.2f"%(len(d_[0][4]),len(F),err)); kg_=cKDTree(Q_).query(V[:,:2])[1]; no_=d_[0][1][kg_]; N_=no_/np.maximum(np.linalg.norm(no_,axis=1),1e-9)[:,None]                    # 沿用原版顶点法线：地面材质按法线选投影面，换成梯度法线会在坎边拉出条纹
    M["W_terrain"][0].d["Ground"]=[(V,N_,np.zeros((len(V),2)),np.ones((len(V),4)),F)]
    for k,(g,c_,n_) in M.items():
        if k.startswith(("W_wall","W_deck","L_beam","W_side")): 
            for m in ("Concrete","Ground","Paver"):
                if m in g.d: g.d[m]=curves.smooth(g.d[m])
        for m in list(g.d): 
            g.d[m]=[curves.clean(g.d[m])]
            if not len(g.d[m][0][4]): del g.d[m]
    print("网格清理 三角形 %d → %d 顶点 %d → %d"%(t0,sum(M[k][0].tris() for k in M),v0,sum(len(x[0]) for k in M for L in M[k][0].d.values() for x in L)))
if __name__=="__main__":
    real_cars(); finish_meshes(); slope()
    # 替换完成后仅省去没有引用的旧车。若保留了某类占位车或停车位，仍将其网格写入城市包。
    used = set(I) | {item[0] for item in MOV}
    for prefix in ("T_car", "T_park"):
        for index in range(4):
            name = f"{prefix}{index}"
            if name not in used:
                M.pop(name, None)
    O="SpeedAwakening/Content/Data/"; write(O+"city_mesh.bin",M); write_inst(O+"city_inst.bin",I)
    with open(O+"city_path.bin","wb") as f:
        L=np.array(lamps)*[100,-100,100]; R_=np.c_[rp,rz]*[100,-100,100]; f.write(struct.pack("<4sii",b"SAP1",len(L),len(R_))); f.write(L.astype("<f4").tobytes()); f.write(R_.astype("<f4").tobytes())
    by=defaultdict(list); [by[m[0]].append(m) for m in MOV]
    with open(O+"city_move.bin","wb") as f:
        f.write(struct.pack("<4sii",b"SAV1",len(LOOPS),len(by)))
        for lp in LOOPS: f.write(struct.pack("<i",len(lp))); f.write((lp*[100,-100,100]).astype("<f4").tobytes())
        for k,v in by.items(): f.write(struct.pack("<48si",k.encode(),len(v))); [f.write(struct.pack("<iff3f",m[1],m[2]*100,m[3]*100,*m[4])) for m in v]
    print("移动路线",len(LOOPS),{k:len(v) for k,v in by.items()})
    import os; ni=sum(map(len,I.values())); tri=sum(len(v)*PARTS[k].tris() for k,v in I.items() if k in PARTS); print(dict(stat)); print("实例",ni,"构件",len(PARTS),"展开三角形 %.1f 亿"%(tri/1e8),"静态网格三角形",sum(M[k][0].tris() for k in M if k not in PARTS),"网格 %.0fMB 实例 %.0fMB"%(os.path.getsize(O+"city_mesh.bin")/1e6,os.path.getsize(O+"city_inst.bin")/1e6),"用时 %.0fs"%(time.time()-CT0))
    sh=np.array([x[:4] for x in I["B_shop"]]); sh=sh[sh[:,1]<400]; cnt=[len(x) for x in cKDTree(sh[:,:2]).query_ball_point(sh[:,:2],35)]; j=int(np.argmax(cnt)); print("店面最密处",sh[j].round(1),cnt[j],"最近路点",RP[tr3.query(sh[j,:2])[1]].round(1),RZ[tr3.query(sh[j,:2])[1]].round(1))
    # 近景机位：站在店前铺装外沿，沿店面斜看
    ap=np.array(APR); kt=cKDTree(ap[:,:2]); bs=[]
    for a_ in ap:
        for sg in(1,-1):
            u=a_[3:5]*sg; n_=sum(len(kt.query_ball_point(a_[:2]+u*d,2.2))>0 for d in(3.3,6.6,9.9,13.2,16.5,19.8)); c_=a_[:2]+a_[5:7]*min(a_[2]-.8,7)
            if a_[2]>3.5 and not any(q.distance(Point(c_))<1.5 for q in (taken[k] for k in near_taken(c_))): bs.append((n_+min(a_[2],7)*.1-(np.hypot(*a_[:2])>1100)*5,*c_,a_[7]+1.7,*(a_[:2]+u*13+a_[5:7]*1.),a_[7]+2.9))
    used=[]
    for b_ in sorted(bs,key=lambda x:-x[0]):
        if len(used)<4 and all(np.hypot(b_[1]-x[1],b_[2]-x[2])>120 for x in used): used.append(b_); print("street%d "%len(used)+" ".join("%.1f"%v for v in b_[1:])+" 76")
    print({k:len(v) for k,v in I.items()})
    # 其余环线：在实际路面上寻路后导出 route{N}.bin，供自动驾驶验证支路
    from network import ROUTES; from check import sim; exec(open("stage2/scripts/routes.py").read())
    import walkways; walkways.run()          # 可行走面朝向、行人落地、碰撞标志
