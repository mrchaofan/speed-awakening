"""由 车型档案.json（含 dynamics 字段）与 cars.json 生成逐车物理参数 Content/Data/physics.txt。
每行：车型 键 数值...　以 # 开头的行说明哪些值是估算。游戏与离线测试读同一份文件。用法 physics_data.py [输出路径]"""
import json,math,sys
A=json.load(open('stage3/车型档案.json')); C={c['id']:c for c in json.load(open('SpeedAwakening/Content/Data/cars.json'))}
g=9.81
# 估算与校准表。h 重心高 m；wf 前配重 %；cl 升力系数 前/后（负为下压）；grip 轮胎胶料抓地（由实测侧向 g 反推）；mux 纵向/横向抓地比（由实测制动距离反推）；
# power 功率修正（由实测加速反推，含日规“280 马力协定”的低报）；cdk 风阻修正（由实测极速反推）
E=dict(
 e46gtr=dict(h=.47,wf=50,cl=(-.02,-.10),turbo=0,cd=.34,red=7600),
 ae86  =dict(h=.50,cl=(.08,.08),turbo=0),
 e30m3 =dict(h=.50,cl=(.05,.02),turbo=0),
 santana=dict(h=.54,wf=60,cl=(.10,.10),turbo=0,cd=.42,red=6000,fd=4.111),
 golf2 =dict(h=.53,cl=(.08,.08),turbo=0),
 r34   =dict(h=.50,cl=(.02,-.02),turbo=1,vmax=180),
 supra =dict(h=.48,cl=(.05,-.02),turbo=1,vmax=256),
 fd3s  =dict(h=.45,cl=(.04,.0),turbo=1),
 nsx   =dict(h=.45,cl=(.04,.0),turbo=0),
 evo9  =dict(h=.52,cl=(.03,-.05),turbo=1,cd=.36,vmax=250),
 p993  =dict(h=.47,cl=(.05,.02),turbo=0),
 r35   =dict(h=.49,cl=(-.02,-.06),turbo=1),
 f40   =dict(h=.44,cl=(-.02,-.12),turbo=1),
 v60   =dict(h=.55,wf=57,cl=(.05,.05),turbo=1,vmax=180),
 p406  =dict(h=.53,wf=62,cl=(.08,.08),turbo=0,fd=4.529))
CAL=json.load(open('stage3/scripts/physics_cal.json'))   # 反推结果：grip mux power cdk，由 physics_calibrate.py 得到
REF={'e46gtr':dict(gear_ratios=[4.23,2.53,1.67,1.23,1.0,.83],final_drive=3.62)}
# 稳态扭矩曲线（转速, N·m），只给峰值点推不出形状的涡轮车：平台宽度按公布峰值转速区间，其余点估算
CURVE=dict(r35=[(850,260),(2000,400),(2600,520),(3200,588),(5200,588),(6400,527),(7000,455)],v60=[(850,230),(1400,310),(1800,350),(4800,350),(5400,325),(6200,265)],
 f40=[(850,200),(2000,270),(2500,320),(3000,400),(3500,510),(4000,577),(5000,565),(6000,530),(7000,480),(7750,415)])
# 差速器：0 开放 1 机械限滑(预载 N·m, 锁止比) 2 托森(TBR)
DIFF=dict(e46gtr=(1,60,.45),ae86=(1,60,.45),e30m3=(1,40,.25),santana=(0,0,0),golf2=(0,0,0),r34=(1,60,.45),supra=(2,20,2.6),fd3s=(2,20,2.4),nsx=(2,20,2.4),evo9=(1,40,.35),p993=(1,60,.40),r35=(1,80,.45),f40=(1,60,.40),v60=(0,0,0),p406=(0,0,0))
# 驱动：0 FF 1 后驱 2 四驱后轴直驱(按需向前) 3 四驱中央差速 50:50 4 四驱前轴直驱(按需向后)；末位为中央离合最大容量，折算到车轴（离合容量×主减速比）N·m
DRV=dict(santana=(0,0),golf2=(0,0),p406=(0,0),r34=(2,3200),r35=(2,4800),evo9=(3,2300),v60=(4,2200))
# 横摆惯量系数 k²/(ab)：质量越集中越小。发动机中置最集中，后置挂在轴外最分散
KZ=dict(MR=.90,RR=1.07)
# 后悬柔性转向 °/kN（侧向力外张, 纵向拖滞力外张），按结构取值：半拖曳臂与扭力梁松油或制动时后轮外张，多连杆、双叉臂设计成基本不外张
REAR=dict(e30m3=(.03,.35),golf2=(.05,.10),santana=(.06,.10),ae86=(.01,.03),p993=(.02,.20),p406=(.0,.05))
def aspect(t): return float(t.split('/')[1][:2])
def disc(d,t):   # 每侧盘（鼓）热容 J/K：铸铁 7200 kg/m³、460 J/kgK，环宽按盘径 0.29，通风盘有效厚度按 0.62
    if t<=0: return 4.2*460
    r=d/2e3; return 7200*math.pi*(r*r-(r*.58)**2)*t/1e3*(.62 if t>=16 else 1)*460+2.0*460
L=['# 由 stage3/scripts/physics_data.py 生成，勿手改。est 行列出估算项；逐项来源见 车型档案.json 的 dynamics']
for k in C:
    a,c,e=A[k],C[k],{**E[k],**CAL.get(k,{})}; y=a['dynamics']; dv=lambda n:y[n]['value']; est=['重心高','升力系数','转动惯量','胶料抓地（实测侧向 g 反推）','纵横抓地比（实测制动反推）','制动力分配']+[n for n,q in y.items() if q['confidence']=='估算']
    v=lambda n:a.get(n) if a.get(n) is not None else REF.get(k,{}).get(n)
    def pick(n,alt,label):
        if v(n) is None: est.append(label); return alt
        return v(n)
    m=(a.get('curb_weight_kg_excl_driver_est') or a['curb_weight_kg'])+75; wf=pick('weight_dist_front_pct',e.get('wf'),'前后配重')/100; w=c['wheels']; wb=w[0]['x']-w[1]['x']; b=wb*wf; af=wb-b    # af=重心到前轴
    if a.get('gear_ratios') is None: est.append('齿比')
    G=dv('gears') if 'gears' in y else v('gear_ratios'); fd=pick('final_drive',e.get('fd'),'终传'); red=pick('redline_rpm',e.get('red'),'红线'); cd=pick('drag_cd',e.get('cd'),'风阻系数')
    ar=a.get('frontal_area_m2') or a['frontal_area_m2_est']; pk=e.get('power',1.); P=a['power_kw']*1e3*pk; Pr=a['power_rpm']; T=a['torque_nm']*pk; Tr=a['torque_rpm']
    if abs(pk-1)>.005: est.append('扭矩曲线按实测加速修正 ×%.2f'%pk)
    TP=P/(Pr*math.pi/30); idle=850; rl=max(red,Pr+200)
    if k in CURVE: q=[(r,t*pk) for r,t in CURVE[k]]+[(rl+500,CURVE[k][-1][1]*.6*pk)]
    else:
        q=[(idle,.62*T if not e['turbo'] else .5*T),(.55*Tr+.45*idle,.84*T),(Tr,T)]
        if Pr>Tr+400: q.append((Pr,min(TP,T)))
        q+=[(rl,.86*min(TP,T)),(rl+500,.55*min(TP,T))]
    if k=='p993': est.append('差速器按选装机械限滑')
    if abs(e.get('cdk',1)-1)>.005: est.append('风阻按实测极速修正 ×%.2f'%e['cdk'])
    W,H,LL=c['W'],c['H'],c['L']; izz=m*af*b*KZ.get(a['drivetrain'][:2],1.02); ixx=m*(W*W+H*H)/12*.75; iyy=izz*.97
    dr=DRV.get(k,(1,0)); dt=DIFF[k]; vmax=e.get('vmax',0); Fs=[m*g*b/wb/2,m*g*af/wb/2]; tw=[x['w']*1e3 for x in w]; asp=[aspect(a['tire_f']),aspect(a['tire_r'])]
    # 轮胎：单位胎宽载荷越大，摩擦系数越低、对载荷越敏感；扁平比越高、单位载荷越大，峰值侧偏角越大（侧偏刚度跟不上载荷）。后轮定位（前束、外倾）与柔性转向给 4% 稳定余量，15 车同一公式
    pl=[Fs[i]/tw[i] for i in (0,1)]; mu=[e.get('grip',1.)*(16/pl[i])**.10*(1,1.04)[i] for i in (0,1)]; ap=[(.090+.0009*asp[i])*(pl[i]/16)**.4 for i in (0,1)]; ly=[.30+.0030*x for x in asp]; se=[max(.06,min(.17,.11*x/16)) for x in pl]; mux=e.get('mux',1.08)
    # 转弯直径 → 最大转角（自行车模型中心角）：外前轮外缘走圆；turn 补掉几何式没算的前轮侧偏与差速器拖滞（低速实测圆比几何圆大 2~5%）
    Ro=dv('turn')/2*e.get('turn',1)-w[0]['w']/2; tan=wb/(math.sqrt(Ro*Ro-wb*wb)-w[0]['y']); lock=math.degrees(math.atan(tan))
    # 制动：总力矩为干地抓地的 1.3 倍，前后按 1 g 转移后的理想分配再偏前 4%，保证前轮先锁
    mb=(mu[0]+mu[1])/2*mux; bf=max(.5,min(.84,(b+mb*e['h'])/wb+.04)); tot=1.3*mb*m*g; bk=dv('brk')
    s,sr=[x*1e3 for x in dv('spring')],0; ty=dv('turbo') if e['turbo'] else None
    f=[('mass',m),('cg',af,b,e['h']),('inertia',ixx,iyy,izz),('dims',LL,W,H),('mu',*mu),('mux',mux),('tyre',*ap,*ly,*se),('spring',*s),('roll',dv('roll'),dv('rollf')),('aero',cd*ar*e.get('cdk',1),e['cl'][0]*ar,e['cl'][1]*ar),
       ('gears',*G),('final',fd),('reverse',(a.get('reverse_ratio') or G[0]*.95)),('red',rl),('idle',idle),('shift',dv('shift')),('engineI',dv('engine_inertia')),('eff',.86 if dr[0]>1 else .90,1.8 if '变矩器' in a['gearbox'] else 1),('turbo',e['turbo'])]
    if ty: f.append(('spool',ty['na_torque_share'],ty['spool_tau_s'],ty['spool_rpm']))
    f+=[('torque',*[x for p in q for x in p]),('drive',*dr),('diff',*dt),('vmax',vmax/3.6),('steer',lock,dv('ratio'),dv('turns'),dv('assist'),(.012 if dr[0] in (0,4) and '横置' in a['engine_layout'] else 0)),
       ('rear',*[math.radians(z) for z in REAR.get(k,(.0,.04))]),
       ('brake',tot*bf/2*w[0]['r'],tot*(1-bf)/2*w[1]['r'],disc(*bk[:2]),disc(*bk[2:]),380 if a['year_from']<1998 else 450),
       ('wheelF',w[0]['x'],w[0]['y'],w[0]['r'],w[0]['w'],w[0].get('bump_m',.05)),('wheelR',w[1]['x'],w[1]['y'],w[1]['r'],w[1]['w'],w[1].get('bump_m',.05)),
       ('ref',(dv('a100') if 'a100' in y else a['accel_0_100_s']) or 0,((dv('top') if 'top' in y else 0) or vmax or a['top_speed_kmh'] or 0)/3.6),('refx',dv('brake100'),dv('latg'),dv('turn'),k not in ('ae86','santana','golf2','f40'))]
    L.append('# %s est: %s'%(k,'、'.join(est))); L+=['%s %s'%(k,' '.join([x[0]]+['%.6g'%z for z in x[1:]])) for x in f]
open(sys.argv[1] if len(sys.argv)>1 else 'SpeedAwakening/Content/Data/physics.txt','w').write('\n'.join(L)+'\n'); print(len(C),'辆')
