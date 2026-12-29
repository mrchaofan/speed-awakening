"""用离线测量反推五个查不到的量，写进 physics_cal.json：grip（侧向 g）、mux（100-0）、power（控油起步 0-100）、cdk（极速）、turn（转弯直径）。
每个量只由一项实测决定、限制在合理范围内，到边界就停，剩下的误差如实留在对照表里。用法 physics_calibrate.py [轮数]"""
import json,subprocess as sp,sys
CAL='stage3/scripts/physics_cal.json'; F='out/new.txt'; LIM=dict(grip=(.80,1.20),mux=(.88,1.30),power=(1.0,1.02),cdk=(.85,1.25),turn=(.90,1.02))
# 功率只在有证据时允许上调：日规“280 马力协定”车实际高于标称，对照成绩又多来自海外高功率版；GTR 公路版另有 380 bhp 的说法（维基）。其余车按公布功率，差多少如实留着
PMAX=dict(supra=1.18,r34=1.18,evo9=1.08,fd3s=1.05,e46gtr=1.10)
for r in range(int(sys.argv[1]) if len(sys.argv)>1 else 4):
    sp.run([sys.executable,'stage3/scripts/physics_data.py',F],check=True,stdout=sp.DEVNULL); o=sp.run(['bash','stage3/physics_test/run.sh','-cmp'],env={**__import__('os').environ,'PHYS':F},capture_output=True,text=True).stdout
    R=[l.split('\t') for l in o.splitlines() if '\t' in l]; h=R[0]; n=[i for i,x in enumerate(h) if x=='实车']; c=json.load(open(CAL)); w=[0]*5
    for x in R[1:]:
        g=lambda k:float(x[h.index(k)]); q=c.setdefault(x[0],dict(grip=1.,mux=1.08,power=1.,cdk=1.)); d=lambda k,v:q.__setitem__(k,round(min(LIM[k][1],max(LIM[k][0],v)),4))
        abs_=x[h.index('实车ABS')]=='1'; E=[g('侧向g')/float(x[n[3]])-1,g('ABS刹停' if abs_ else '最佳踏板刹停')/float(x[n[2]])-1,g('控油0-100')/float(x[n[0]])-1,g('极速')/float(x[n[1]])-1,g('转弯直径')/float(x[n[4]])-1]; q.setdefault('turn',1.); d('turn',q['turn']/(1+E[4]))
        d('grip',q['grip']/(1+E[0])**.9); d('mux',q['mux']*(1+E[1])**.9*(1+E[0])**.5); q['power']=round(min(PMAX.get(x[0],LIM['power'][1]),max(1.,q['power']*(1+E[2])**.9)),4); 
        if x[0] not in('r34','v60','supra','evo9'): d('cdk',q['cdk']*(1+E[3])**2.4*(1+E[2])**.6)   # 电子限速的车不能用极速反推
        w=[max(a,abs(b)) for a,b in zip(w,E)]
    json.dump(c,open(CAL,'w'),ensure_ascii=False,indent=1); print('第%d轮 最大误差 侧向%.1f%% 制动%.1f%% 加速%.1f%% 极速%.1f%% 转弯直径%.1f%%'%(r+1,*[100*z for z in w]))
