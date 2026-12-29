"""把逐车动态参数（转向、制动、悬挂、涡轮、实测对照）写进 车型档案.json 的 dynamics 字段，并生成 out/参数来源.md。只补字段，不改旧字段。
每项 = (值, 可信度, 来源或推算依据)。可信度：实测（杂志或机构测得，多为二手转载）/ 厂方 / 资料库 / 论坛 / 代用（相近车型）/ 估算。"""
import json,os
P='stage3/车型档案.json'; A=json.load(open(P))
U=dict(fl='https://fastestlaps.com/models/',cf='https://www.carfolio.com/',us='https://www.ultimatespecs.com/car-specs/')
CD93='https://longtermcar.com/comparison-test-1993-toyota-supra-turbo-takes-on-the-best-sports-cars-of-the-early-1990s-car-and-driver/（Car and Driver 1993-09 转载）'
E30='https://motor-news.space/2020/car-reviews/tested-1988-bmw-m3-races-its-way-into-our-hearts/（Car and Driver 1987-11 转载，美规 192 hp）'
F40G='https://www.gtplanet.net/forum/threads/difficult-car-ferrari-f40.310621/（论坛转述 auto motor und sport 齿比与各挡车速）'
est='估算'
def b(ft,v0=70): return round(ft*.3048*(100/(v0*1.609344))**2,1)     # 英尺制动距离换算到 100-0（等减速度）
D={}
def car(k,**kw): D[k]=kw
# turn=路缘到路缘转弯直径 m；ratio=转向比；turns=打满圈数；assist=助力比例；brake100=100-0 m；latg=侧向 g；spring=前后等效轮端刚度 kN/m；roll=侧倾梯度 °/g；rollf=前轴侧倾刚度占比；brk=前后盘 直径/厚度 mm；shift=换挡动力中断 s
car('e46gtr',turn=(11.0,'代用','普通 E46 M3 36.1 ft：https://www.bimmerfest.com/threads/whats-the-real-0-60-time-for-an-e46-m3.164157/'),ratio=(15.4,'代用','普通 E46 M3：https://www.topspeed.com/cars/bmw/2000-bmw-e46-m3-review/'),turns=(3.0,est,'按转向比与最大转角反推'),assist=(.75,est,'液压助力'),
 brake100=(37.0,'代用','普通 E46 M3：60-0 111~112 ft（https://autotrimdb.com/bmw/m3/e46/）折合 36.4 m，70-0 161 ft 折合 38.7 m，取中间'),latg=(.89,'代用','普通 E46 M3 0.87~0.89 g（Edmunds，经 autotrimdb）。赛车版 1.20 g 不采用'),
 spring=((32,42),est,'普通 M3 弹簧约 25/60~65 N/mm（nam3forum），乘杠杆比平方，公路版 GTR 调硬约三成'),roll=(3.2,est,'低重心硬悬挂'),rollf=(.56,est,''),brk=((325,28,328,20),'厂方','盘径见档案；厚度代用普通 M3'),shift=(.32,est,'手动换挡'))
car('ae86',turn=(9.6,'资料库','最小转弯半径 4.8 m：https://ucarpac.com/catalog/m001/n059/g14930/B885536 ；https://motrs.au/toyota/ae86-corolla/specs'),ratio=(16.5,'资料库','https://projectjdm.org/wiki/specs/toyota-ae86/corolla/trueno'),turns=(3.3,'资料库','https://motrs.au/toyota/ae86-corolla/specs'),assist=(0,'资料库','手动齿条'),
 brake100=(47.0,est,'未查到实测；同期同胎级 CRX Si 70-0 209 ft 折合 50.2 m、VW GTI 16V 48.3 m，本车四轮盘刹且轻，取 47'),latg=(.79,'资料库','200 ft 圆场原厂胎：https://projectjdm.org/wiki/specs/toyota-ae86/corolla/trueno'),
 spring=((19,17),'资料库','弹簧 2.0/1.8 kg/mm（projectjdm），支柱与整体桥杠杆比约 0.97'),roll=(6.5,est,'软弹簧、70 系胎'),rollf=(.58,'估算','前杆 20 mm 空心、后杆 16 mm（projectjdm）'),brk=((234,18,231,9),'资料库','盘径见档案，厚度估算'),shift=(.38,est,'手动换挡'))
car('e30m3',turn=(11.0,'实测','左 10.9 右 11.0 m：https://www.auto-motor-und-sport.de/test/bmw-m3-e30/technische-daten/'),ratio=(19.6,'实测','同左；https://bmwmregistry.com/model_faq.php?id=8'),turns=(3.5,'实测','auto-motor-und-sport 3.5；Carfolio 3.7'),assist=(.6,'厂方','液压助力'),
 brake100=(b(179),'实测','70-0 179 ft，'+E30),latg=(.81,'实测','300 ft 圆场，'+E30),spring=((24,21),'论坛','弹簧约 26/44 N/mm（https://www.rtsauto.com/e30-stock-spring-options-and-spring-rates/），后半拖臂杠杆比约 0.69'),roll=(5.2,est,''),rollf=(.55,est,'收油可控转过头（C/D 描述）'),brk=((280,25,282,12),'厂方','盘径见档案'),shift=(.36,est,'手动换挡'))
car('santana',turn=(10.29,'论坛','无助力版：https://zhidao.baidu.com/question/14054902.html'),ratio=(21.0,est,'无助力齿条常见 20~22'),turns=(3.9,est,''),assist=(0,'论坛','无助力版'),brake100=(46.0,'代用','同平台 VW Quantum 1.8（巴西）100-0 151 ft：'+U['fl']+'vw-quantum-1-8 ；GL5 70-0 207 ft 折合 49.7 m'),
 latg=(.75,'代用','VW Quantum GL5：'+U['fl']+'vw-quantum-gl5'),spring=((18,17),est,'按 1.2/1.4 Hz 乘坐频率'),roll=(8.0,est,'软悬挂'),rollf=(.52,est,'后扭力梁兼作防倾'),brk=((239,12,200,0),'代用','B2 前盘 239×12：https://www.mecatechnic.com/en-GB/p/1-front-brake-disc-239-x-12-mm-for-vw-passat-2_GH28610 ；后鼓 200 mm 估算'),shift=(.45,est,'手动换挡，行程长'))
car('golf2',turn=(10.5,'资料库',U['cf']+'volkswagen-golf-gti-39534'),ratio=(17.5,'资料库','https://tech-racingcars.wikidot.com/vw-golf-mk-ii-gti'),turns=(3.25,'资料库','同左'),assist=(0,'资料库','标配无助力：https://de.wikipedia.org/wiki/VW_Golf_II'),brake100=(b(201),'代用','GTI 16V 70-0 201 ft：'+U['fl']+'vw-golf-gti-16v'),
 latg=(.81,'代用','GTI 16V，同页'),spring=((19,16),est,'按 1.25/1.45 Hz'),roll=(6.0,est,''),rollf=(.45,est,'后扭力梁加稳定杆，弯中后内轮离地'),brk=((239,20,226,10),'论坛','https://www.motor-talk.de/forum/uebersicht-bremsscheiben-am-golf2-t893250.html'),shift=(.40,est,'手动换挡'))
car('r34',turn=(11.2,'资料库','半径 5.6 m：https://trustplanning.co.jp/gtr/bnr34/ ；'+U['cf']+'nissan-skyline-gt-r-29546'),ratio=(15.0,est,'同期 GT-R 齿条量级'),turns=(2.7,'资料库','2.4（whichcar）与 2.9（strikeengine）矛盾，取中'),assist=(.75,'厂方','液压助力'),
 brake100=(37.8,'资料库','60-0 120 ft 与 70-0 151 ft 折合 39.2/36.3 m：https://www.jbskyline.net/r34/gtr/specs/'),latg=(.89,'实测','Road & Track：https://www.geocities.ws/nissanskyline_uk/r34randt.HTM'),spring=((36,33),est,'按 1.4/1.5 Hz'),roll=(3.8,est,''),rollf=(.52,est,''),brk=((324,30,300,22),'资料库','盘径见档案；Brembo'),shift=(.34,est,'手动换挡'))
car('supra',turn=(10.8,'资料库',U['us']+'Toyota/5400/Toyota-Supra-MK4-30i-Turbo.html'),ratio=(16.0,est,'由 3.0 圈与最大转角反推'),turns=(3.0,'资料库','同左'),assist=(.75,'厂方','液压助力'),brake100=(b(160),'实测','70-0 160 ft，'+CD93),latg=(.95,'实测',CD93+'；美规 17 寸宽胎，本车 16 寸胎实际应略低'),
 spring=((27,24),'论坛','弹簧约 75/38 N/mm（supraforums.com.au），前双叉臂杠杆比约 0.6；帖中后轮数值可能已含杠杆比'),roll=(4.2,est,''),rollf=(.57,est,''),brk=((323,32,324,16),'资料库','ultimatespecs 323/324 mm；日规 16 寸车可能更小'),shift=(.34,est,'手动换挡'))
car('fd3s',turn=(10.2,'资料库','https://www.carsguide.com.au/mazda/rx-7/car-dimensions/1993 ；美国论坛 35.4 ft'),ratio=(15.0,'论坛','https://www.rx7club.com/3rd-generation-specific-1993-2002-16/steering-ratio-fd-374451/（另有 16.6）'),turns=(2.9,'论坛','同左'),assist=(.6,est,'助力'),brake100=(b(156),'实测','70-0 156 ft，'+CD93),
 latg=(.97,'实测','R1 正文 0.99 g（'+CD93+'），另有厂方 0.95 g，取中'),spring=((17,16),'论坛','弹簧 4.8/3.6 kg/mm、杠杆比 0.6/0.68：http://www.fd3s.net/suspension.html'),roll=(3.6,est,'重心低'),rollf=(.55,est,''),brk=((294,22,294,20),'厂方','盘径见档案'),shift=(.34,est,'手动换挡'))
car('nsx',turn=(11.6,'厂方','38.2 ft：https://acuranews.com/en-US/releases/release-4edb8848ab8a9f2f9a24ee004c34ca7a-1991-acura-nsx-introduction'),ratio=(19.5,'厂方','可变 18.2~20.8，取中，同左'),turns=(3.24,'厂方','同左'),assist=(0,'厂方','手动挡无助力'),brake100=(b(157),'实测','Car and Driver 70-0 157 ft：'+U['fl']+'honda-nsx-3-0'),
 latg=(.86,'实测','300 ft 圆场，同页'),spring=((18,31),'资料库','弹簧 29.8/38.5 N/mm：https://nsxfaq.com/suspension/ ；前杠杆比约 0.78，后减振器直连轮毂约 0.9'),roll=(3.6,est,''),rollf=(.54,est,'前杆 18.3、后杆 17.5 mm（slashgear）'),brk=((282,28,282,21),'厂方','11.1 in 通风盘'),shift=(.33,est,'手动换挡'))
car('evo9',turn=(11.8,'厂方','https://www.theautochannel.com/news/2005/08/11/140100.html'),ratio=(13.0,'资料库','https://www.velocityjournal.com/models/13008/configuration/27049'),turns=(2.1,'厂方','theautochannel'),assist=(.8,'厂方','助力'),brake100=(b(155),'实测','Car and Driver 70-0 155 ft：https://www.vwvortex.com/threads/c-d-review-2006-mitsubishi-lancer-evolution-ix.1937026/'),
 latg=(.92,'实测','Road & Track 0.91、Edmunds 0.93：https://www.evolutionm.net/forums/evo-general/169152-road-track-evo-ix-mr-vs-wrx-sti.html'),spring=((26.5,21),'论坛','弹簧 180/225 lb/in、杠杆比 0.91/0.73：https://www.evolutionm.net/forums/evo-tires-wheels-brakes-suspension/66296-spring-rate-chart-24.html'),roll=(3.6,est,'前杆 24、后杆 22 mm（evolutionm 引认证文件）'),rollf=(.48,est,''),brk=((320,32,300,22),'厂方','theautochannel'),shift=(.34,est,'手动换挡'))
car('p993',turn=(11.7,est,'未查到来源；按同代 911 量级'),ratio=(16.5,est,'未查到来源；由 2.5 圈与最大转角反推'),turns=(2.5,'资料库',U['cf']+'porsche-911-carrera-170489'),assist=(.6,'资料库','助力齿条，同左'),brake100=(38.0,est,'未查到实测；同期 968 为 70-0 167 ft 折合 40.1 m、NSX 37.7 m，后置车制动载荷更均匀，取 38'),
 latg=(.92,'实测',U['fl']+'porsche-911-carrera'),spring=((24,34),'论坛','弹簧约 26/53 N/mm：https://rennlist.com/forums/993-forum/707761-993-spring-rates.html ，后杠杆比约 0.8'),roll=(3.9,est,''),rollf=(.55,est,'后重车靠前轴侧倾刚度稳住'),brk=((304,32,299,24),'资料库','https://www.auto-data.net/en/porsche-911-993-carrera-3.6-272hp-6607'),shift=(.33,est,'手动换挡'))
car('r35',turn=(11.4,'资料库','半径 5.7 m：https://www.carsensor.net/catalog/nissan/gt_r/F001/M001G001/'),ratio=(15.0,est,'未查到来源'),turns=(2.5,est,''),assist=(.8,'厂方','助力'),brake100=(36.0,'实测','70-0 145~156 ft 折合 34.8~37.5 m（'+U['fl']+'nissan-gt-r），Edmunds 60-0 108 ft 折合 35.3 m'),
 latg=(.96,'实测','Car and Driver 0.96 g，同页；Edmunds 0.91~0.93'),spring=((50,43),'论坛','弹簧 140/67~78 N/mm（Eibach 测，https://www.gtrlife.com/threads/stock-spring-rate.41960/）乘杠杆比平方'),roll=(2.9,est,''),rollf=(.50,est,''),brk=((380,34,380,30),'厂方','盘径见档案'),shift=(.12,est,'双离合'))
car('f40',turn=(11.6,'资料库','https://www.cars-data.com/en/ferrari-f40/turning-circle ；auto-data.net'),ratio=(17.5,est,'无助力齿条，由直径与约 3 圈反推'),turns=(2.9,est,''),assist=(0,'资料库','无助力：https://www.topgear.com/car-news/supercars/how-drive-a-ferrari-f40'),
 brake100=(37.5,'资料库',U['fl']+'ferrari-f40 ：100-0 37 m、120-0 54 m、160-0 96 m（折合约 37.5）；同页 113-0 66 m 与 supercars.net 218 ft 矛盾，折合 52 m，像抱死成绩'),latg=(1.01,'资料库','同页，未注明测试方'),
 spring=((32,46),est,'按 1.75 Hz 乘坐频率'),roll=(2.6,est,'重心低、硬'),rollf=(.50,est,''),brk=((330,32,330,28),'资料库','http://mitorosso.com/f-40/ ；无伺服、无 ABS'),shift=(.50,est,'狗腿式 1 挡、开放式挡槽，1→2 要跨排换挡，比一般手动挡慢'),
 gears=([3.692,2.296,1.636,1.284,1.022],'论坛',F40G+'；等于公布齿比 2.77/1.71/1.23/0.96/0.77（技术手册第 57 页齿数 13:36 等，https://www.manualslib.com/manual/467128/Ferrari-F40.html）再乘 1.33 输入减速。五挡实测 43.5 km/h/千转、一挡约 90 km/h 与之吻合；962group 的 3.45~0.95 对应 1.245，略低'))
car('v60',turn=(11.0,'资料库','ADAC：https://www.adac.de/rund-ums-fahrzeug/autokatalog/marken-modelle/volvo/s60-v60/3generation/322994/ ；Cross Country 11.3 m'),ratio=(16.6,'代用','Cross Country B5 AWD 厂方表：https://www.volvoclub.org.uk/pdf/v60/v60cc-2025-specs.pdf'),turns=(3.0,'代用','同左'),assist=(.88,'厂方','电动助力'),
 brake100=(35.0,'代用','V60 D4，ADAC：https://www.carwow.de/volvo/v60'),latg=(.85,'代用','S60 Recharge，Car and Driver（被稳定系统压低）：https://motor-news.space/2022/car-reviews/tested-2023-volvo-s60-recharge-makes-the-leap/'),spring=((32,27),est,'按 1.25/1.3 Hz'),roll=(5.2,est,''),rollf=(.54,est,''),brk=((345,30,320,20),'代用','同 Cross Country 表'),shift=(.18,est,'液力自动挡，动力不完全中断'))
car('p406',turn=(11.5,'代用','406 旅行版：https://www.largus.fr/fiche-technique/Peugeot/406+Break/I/2002/Break+5+Portes/30+V6+St+Pack+Confort-720272.html'),ratio=(16.5,est,'由 3.0 圈与最大转角反推'),turns=(3.0,'代用','同左'),assist=(.75,'资料库','可变助力'),brake100=(43.0,est,'未查到可读实测；按同期 60 系胎中型车'),latg=(.80,est,'未查到实测'),
 spring=((25,20),est,'按 1.15/1.3 Hz'),roll=(6.2,est,''),rollf=(.50,est,''),brk=((283,26,290,10),'资料库','盘径见档案'),shift=(.40,est,'手动换挡'))
# 加速、极速对照（档案缺的补上）
REFX=dict(supra=dict(a100=(5.5,'实测','Car and Driver 0-60 5.2 s 加 0.3 s，'+CD93+'；档案旧值 5.1 s 无测试出处，不采用')),r34=dict(a100=(5.5,'实测','Road & Track 0-60 5.2 s、1/4 英里 13.7 s 加 0.3 s（geocities 转载）；另有 4.4~4.9 s，出处弱或为轻量版')),evo9=dict(a100=(5.2,'实测','Road & Track 4.7 s、Edmunds 4.9 s 到 60 mph，加约 0.3~0.4 s；日规 GSR'),top=(250,'资料库','日规限速 180，海外 250')),r35=dict(a100=(3.9,'实测','Edmunds 0-60 3.5~3.9 s（不同起步方式），折合 0-100 约 3.7~4.1')),
 f40=dict(a100=(4.6,'实测','auto motor und sport 4.6 s、0-200 11.0 s：https://www.mobile.de/magazin/artikel/ferrari-f40-legenden-der-autobahn-51344 ；厂方 4.1 s 不采用'),top=(321,'实测','同左，厂方 324')))
TURBO=dict(r34=(.60,.42,4400,'并联双涡轮，原厂增压 0.69 bar（jdmmeikan）'),supra=(.58,.34,3200,'顺序双涡轮，第二只约 3500~4000 rpm 接上，0.85 bar'),fd3s=(.62,.34,3000,'顺序双涡轮，第一只约 2500 rpm 起压，4500 rpm 切换'),evo9=(.46,.38,3000,'单涡轮，约 1.2 bar'),r35=(.60,.26,3200,'小双涡轮，低速扭矩平台'),f40=(.46,.60,4000,'大双涡轮 1.1 bar、压缩比 7.7；起压约 3500~4500 rpm（hotcars、theoutlierman）'),v60=(.55,.22,1800,'小涡轮加 48 V 轻混补低速'))
EJ=dict(e46gtr=.15,ae86=.13,e30m3=.17,santana=.16,golf2=.15,r34=.24,supra=.27,fd3s=.13,nsx=.16,evo9=.18,p993=.17,r35=.24,f40=.17,v60=.21,p406=.21)
for k,d in D.items():
    x={n:dict(value=v[0],confidence=v[1],source=v[2]) for n,v in d.items()}
    for n,v in REFX.get(k,{}).items(): x[n]=dict(value=v[0],confidence=v[1],source=v[2])
    if k in TURBO: t=TURBO[k]; x['turbo']=dict(value=dict(na_torque_share=t[0],spool_tau_s=t[1],spool_rpm=t[2]),confidence=est,source=t[3]+'；份额按增压压力、时间常数按叶轮大小估算')
    x['engine_inertia']=dict(value=EJ[k],confidence=est,source='曲轴加飞轮，按排量与缸数；转子机与短行程机较小')
    A[k]['dynamics']=x
json.dump(A,open(P,'w'),ensure_ascii=False,indent=2); os.makedirs('out',exist_ok=True)
L=['# 逐车动态参数来源','','“实测”多为杂志成绩的二手转载，未能打开原文的不当一手资料；“代用”是同平台或相近车型；“估算”没有出处。英尺制动距离按等减速度换算到 100-0。','']
N=dict(turn='转弯直径 m',ratio='转向比',turns='圈数',assist='助力比例',brake100='100-0 m',latg='侧向 g',spring='轮端刚度 kN/m 前/后',roll='侧倾梯度 °/g',rollf='前侧倾刚度占比',brk='制动盘 径/厚 前后 mm',shift='换挡中断 s',gears='齿比',a100='0-100 s',top='极速 km/h',turbo='涡轮',engine_inertia='发动机惯量 kg·m²')
for k in D:
    L+=['## '+k+'　'+A[k]['model_full'],'','| 项 | 值 | 可信度 | 来源或依据 |','|---|---|---|---|']+['| %s | %s | %s | %s |'%(N[n],q['value'],q['confidence'],q['source']) for n,q in A[k]['dynamics'].items()]+['']
open('out/参数来源.md','w').write('\n'.join(L)); print(len(D),'辆')
# 车型档案.md 末尾的简表（可重复生成，只替换本节）
Q='stage3/车型档案.md'; H='\n## 动态参数（底盘模型用）\n'; m=open(Q).read().split(H)[0].rstrip('\n')+'\n'
C=['turn','ratio','assist','brake100','latg','roll','shift','a100','top']; f=lambda k,n: (lambda q: '—' if not q else '%s（%s）'%(q['value'],q['confidence']))(A[k]['dynamics'].get(n))
T=['','来自 `车型档案.json` 各车的 `dynamics` 字段，由 `scripts/dynamics_data.py` 生成，网址见该字段。括号内是可信度：“实测”多为杂志成绩的二手转载，“代用”是相近车型，“估算”没有出处。0-100 与极速两列只列本次新增或改用的值，其余车沿用上表档案。','','| id | '+' | '.join(N[c] for c in C)+' |','|---'*(len(C)+1)+'|']+['| '+' | '.join([k]+[f(k,c) for c in C])+' |' for k in D]
open(Q,'w').write(m+H+'\n'.join(T)+'\n')
