"""按实车侧向 g 反推 grip、按实车 100-0 刹停反推 mux，写回 physics_cal.json 并重新生成 physics.txt。
功率、风阻、转弯修正不动。有 ABS 的车对 ABS 刹停，没有的对最佳踏板刹停；mux 限在 1.0～1.3。
轮胎模型或台架测量方法改动后重跑：python3 stage3/scripts/physics_calibrate.py"""
import json,os,subprocess
os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)),'../..')); CAL='stage3/scripts/physics_cal.json'
def measure():
    subprocess.run(['python3','stage3/scripts/physics_data.py'],check=True,stdout=subprocess.DEVNULL)
    o=subprocess.run(['bash','stage3/physics_test/run.sh','-cmp'],check=True,capture_output=True,text=True).stdout
    return {r[0]:r for r in (l.split('\t') for l in o.splitlines()[1:]) if len(r)>17}
c=json.load(open(CAL)); m=measure()
for n in range(6):
    bad=0
    for k,r in m.items():
        g=float(r[17])/float(r[16]); b=float(r[8] if r[13]=='1' else r[10])/float(r[12]); x=max(1.,min(1.3,c[k]['mux']*b/g))   # 抓地变大时刹停也变短，先扣掉
        bad+=abs(g-1)>.003 or (abs(b-1)>.005 and 1<x<1.3); c[k]['grip']=round(c[k]['grip']*g,4); c[k]['mux']=round(x,4)
    print(n,'未收敛',bad,flush=True)
    if not bad: break
    json.dump(c,open(CAL,'w'),indent=1); m=measure()
print('车 侧g 实车 | 刹停 实车 | 0-100 实车')
for k,r in m.items(): print(k,r[16],r[17],'|',r[8] if r[13]=='1' else r[10],r[12],'|',r[1],r[3])
