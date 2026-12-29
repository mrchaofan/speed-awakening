"""赛事目标时间：由车辆物理参数与引擎内实跑成绩推算，写出 Content/Data/race.txt。纯离线，几秒完成。
用法 race_targets.py [--show]。车辆参数改过之后，用 race_cal.sh 一条命令重新实跑并重算。
依据：
1. 极限时间：每车每线沿路线中线，摩擦圆、下压力、功率曲线与齿比、纵坡、空阻都计入，静止起步，前后两遍扫速度。只有理论上到得了，留作上界。
2. 实开时间：引擎内测试驾驶员（键盘、无辅助、有同样的起步与检查点）按几档配速实跑，race_runs.txt，只取没漏检查点、没重置的局。
   稳健 = 有效的最低一档配速；最快 = 各档里最短的一局。两者都除以该车极限时间，同档车取中位，再与这条路线全部车的中位各取一半（每档实跑车少，免得一辆车的偶然成绩左右整档；某档一局有效实跑都没有时直接用全路线系数），得到“稳健系数、最快系数”。
3. 分档：按各车五线极限时间的几何平均排序，切成四档，让档内快慢差距的最大值最小。
4. 铜 = 稳健 ×1.06（容一次失误）；银 = 最快与稳健的中点；金 = 比最快再快，往极限走 KG。都乘同档中位车的极限时间，取到 0.5 秒，并保证金<银<铜各差至少 2%，慢档的目标不比快档短。"""
import sys,os,struct,math,statistics as st
R=os.path.abspath(os.path.join(os.path.dirname(__file__),'..')); D=R+'/Content/Data/'; G=9.81; ROUTES=(1,3,7,9,10)
def cars():
    c={}
    for l in open(D+'physics.txt',encoding='utf8'):
        w=l.split('#')[0].split()
        if len(w)>2:
            try: c.setdefault(w[0],{})[w[1]]=[float(x) for x in w[2:]]
            except ValueError: pass
    return c
def route(n):
    b=open(D+f'route{n}.bin','rb').read(); k=struct.unpack('<i',b[4:8])[0]; p=[struct.unpack('<5f',b[8+20*i:28+20*i]) for i in range(k)]
    P=[(q[0]/100,q[1]/100,q[2]/100,q[3]/100) for q in p]; ds=[math.dist(P[i][:3],P[(i+1)%k][:3]) for i in range(k)]; K=[];S=[]
    for i in range(k):
        # 以约 ±12 m 的弦求曲率，与车身长度、可走的线宽相称
        w=4; a,m,c=P[i-w],P[i],P[(i+w)%k]; x1,y1,x2,y2=m[0]-a[0],m[1]-a[1],c[0]-m[0],c[1]-m[1]; la,lb=math.hypot(x1,y1),math.hypot(x2,y2); t=abs(math.atan2(x1*y2-y1*x2,x1*x2+y1*y2)); kh=t/((la+lb)/2)
        kh=1/(1/kh+max(m[3]/2-1.4,0)*.6) if kh>1e-5 else kh   # 走线能把半径放大一点
        K.append((kh,(c[2]-m[2])/lb-(m[2]-a[2])/la)); S.append((P[(i+1)%k][2]-P[i-1][2])/(ds[i]+ds[i-1]))
    return ds,K,S
def limit(c,r,stand=12.):
    ds,K,S=r; n=len(ds); m=c['mass'][0]; mu=sum(c['mu'])/2; ax=c['aero']; cd,cl=ax[0],ax[1]+ax[2]; ge=c['gears']; fn=c['final'][0]; rad=c['wheelR'][2]; red=c['red'][0]; tq=c['torque']; tt=list(zip(tq[::2],tq[1::2])); a_,b_,h=c['cg']; dr=int(c['drive'][0]); mx=c.get('mux',[1])[0]; ef=c.get('eff',[.88])[0]; sh=c.get('shift',[.13])[0]   # 纵横抓地比、传动效率、换挡断动力
    share={0:a_and(b_,a_),1:a_/(a_+b_)}.get(dr,1.)
    if dr==1: share=min(share+.12,1.)      # 后驱加速时后轴增载
    if dr==0: share=share-.10
    def tor(x):
        if x<=tt[0][0]: return tt[0][1]
        for (p,q),(u,v) in zip(tt,tt[1:]):
            if x<=u: return q+(v-q)*(x-p)/(u-p)
        return 0
    FG=[max(((tor(max(v/rad*g*fn*9.549,2800))*g*fn/rad*ef if v/rad*g*fn*9.549<red else 0),k) for k,g in enumerate(ge)) for v in range(0,111)]; fdr=[x[0] for x in FG]
    def fx(v): i=min(int(v),109); return fdr[i]+(fdr[i+1]-fdr[i])*(v-i)
    ro=.6125
    def grip(v): return mu*(m*G-ro*cl*v*v)/m   # 单位质量可用抓地
    vm=[]
    for kh,kv in K:
        v=95.
        for _ in range(12): v=min(95.,math.sqrt(max(grip(v),1)/max(kh,1e-4)))
        vm.append(v)
    two=vm+vm; v=[0]*(2*n); v[0]=0.; out=vm[:]
    # 先反向传播刹车，再从静止正向加速；跑两圈前半圈的环
    for i in range(2*n-1,-1,-1):
        j=(i+1)%n; vi=out[j]; k=i%n; gr=S[k]; lat=min((vi*vi*K[k][0])/grip(vi),1); br=mx*grip(vi)*math.sqrt(max(1-lat*lat,0))*.93+ro*cd*vi*vi/m+G*gr; out[k]=min(out[k],math.sqrt(max(vi*vi+2*max(br,1)*ds[k],0)))
    t=0; u=1.5; s=[0]; g0=0; us=0
    for i in range(n):
        gr=S[i]; lat=min((u*u*K[i][0])/grip(u),1); a=min(fx(u)/m,mx*grip(u)*share*math.sqrt(max(1-lat*lat,0)))-ro*cd*u*u/m-G*gr-.12; w=math.sqrt(max(u*u+2*a*ds[i],1)); g1=FG[min(int(u),109)][1]; 
        if g1>g0: w=max(w-max(a,0)*sh,1) if i else w; g0=g1; us=u     # 升挡断一次动力；明显减速后才算降挡
        elif g1<g0 and u<us*.85: g0=g1; us=u
        w=min(w,out[(i+1)%n]); t+=2*ds[i]/(u+w); u=w; s.append(t)
    return t,s
def a_and(b,a): return b/(a+b)
KG,KB,GAP=.12,1.06,1.02; RUNS=os.path.join(os.path.dirname(os.path.abspath(__file__)),'race_runs.txt')
def split(o,gm):
    x=[math.log(gm[c]) for c in o]; n=len(o); C_=((0,a,b,c,n) for a in range(1,n) for b in range(a+1,n) for c in range(b+1,n)); w=lambda q:sorted((x[q[i+1]-1]-x[q[i]] for i in range(4)),reverse=True); q=min(C_,key=w); return [o[q[i]:q[i+1]] for i in range(4)]
def runs():
    A=[]
    for l in open(RUNS,encoding='utf8'):
        w=l.split('#')[0].split()
        if len(w)==8: A.append((w[0],int(w[1]),float(w[2]),float(w[3]),float(w[4]),float(w[5]),int(w[6]),int(w[7])))
    return A
def main():
    C=cars(); R_={r:route(r) for r in ROUTES}; T={(c,r):limit(C[c],R_[r])[0] for c in C for r in ROUTES}; gm={c:math.exp(sum(math.log(T[c,r]) for r in ROUTES)/5) for c in C}; o=sorted(gm,key=gm.get); K=split(o,gm)
    if '--show' in sys.argv:
        for c in o: print(f"{c:9s}{'ABCD'[[c in k for k in K].index(True)]}{gm[c]:7.1f} ",*(f"{T[c,r]:7.1f}" for r in ROUTES),int(C[c]['mass'][0]))
        return
    A=runs(); lo=min(a[2] for a in A); ok=[a for a in A if a[3]>0 and not a[6] and not a[7]]; L=['# 由 Scripts/race_targets.py 生成，不要手改；依据见该脚本开头','# class 车 档(0=A 1=B 2=C 3=D)']
    for q,k in enumerate(K): L+=[f'class {c} {q}' for c in k]
    L.append('# rec 路线 推荐车：每档一辆，取在这条路线上相对自己平均水平最占便宜的')
    for r in ROUTES: L.append(f'rec {r} '+' '.join(min(k,key=lambda c:T[c,r]/gm[c]) for k in K))
    L.append('# target 路线 档 金 银 铜 第一段占比 前两段占比'); half=lambda x:round(x*2)/2; bad=0
    for r in ROUTES:
        def fac(k):
            f={}; w={}
            for a in ok:
                if a[1]!=r or a[0] not in k: continue
                e=a[3]/T[a[0],r]; f[a[0]]=min(f.get(a[0],(9,)),(e,a))
                if a[2]==min(z[2] for z in ok if z[0]==a[0] and z[1]==r): w[a[0]]=e
            return (st.median(x[0] for x in f.values()),st.median(w.values()) if w else None,f) if f else None
        al=fac(o); old=[0,0,0]
        for q,k in enumerate(K):
            x=fac(k)
            if not x and al: x=al; print('路线',r,'ABCD'[q],'档没有有效实跑，用全路线系数代替')
            if not x: print('缺少实跑',r); bad+=1; break
            hi=(x[0]+al[0])/2; sl=max(((x[1] or al[1] or hi*1.06)+(al[1] or hi*1.06))/2,hi); m=st.median(T[c,r] for c in k); g=hi-(hi-1)*KG; v=max((hi+sl)/2,g*GAP); b=max(sl*KB,v*GAP); f=x[2]; p1,p2=(st.median(y[1][n]/y[1][3] for y in f.values()) for n in (4,5))
            old=[max(u,half(m*c)) for u,c in zip(old,(g,v,b))]; L.append(f'target {r} {q} {old[0]} {old[1]} {old[2]} {p1:.4f} {p2:.4f}   # 极限 {m:.1f} 最快系数 {hi:.3f} 稳健系数 {sl:.3f} 实跑车 {",".join(f)} 其中最快 {min(y[1][3] for y in f.values()):.1f}'); print(L[-1])
    if bad: sys.exit('有路线没有有效实跑，没有写文件')
    open(D+'race.txt','w',encoding='utf8').write('\n'.join(L)+'\n'); print('写出',D+'race.txt')
if __name__=='__main__': main()
