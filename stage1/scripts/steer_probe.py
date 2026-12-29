"""从遥测反推：转向指令（低通）对应的几何曲率 与 实际轨迹曲率、横向加速度、赛道曲率。"""
import csv,sys,numpy as np
r=list(csv.DictReader(open(sys.argv[1]))); g=lambda k:np.array([float(x[k]) for x in r])
t,x,y,v,st,lat,s=g('t'),g('x'),g('y'),g('kmh')/3.6,g('steer'),g('lat'),g('s')
sm=lambda a,n=5:np.convolve(a,np.ones(n)/n,'same')
h=np.unwrap(np.arctan2(np.gradient(sm(y)),np.gradient(sm(x)))); yaw=-np.gradient(h,t); yaw=sm(yaw)
k=v*3.6; lim=np.interp(k,[30,120,200],[1,.35,.2]); d=np.radians(38*sm(st)*lim)
kin=v*np.tan(d)/2.7
R=np.fromfile('SpeedAwakening/Content/Data/route1.bin','<f4',offset=8).reshape(-1,5); P=R[:,:2]/100
ph=np.unwrap(np.arctan2(*np.gradient(P,axis=0).T[::-1])); L=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; rk=sm(np.gradient(ph,L),3)
rkap=np.interp(s,L,rk)
free=(abs(lat)<4)&(v>8)
for a,b in[(30,60),(60,90),(90,120),(120,180)]:
    m=free&(k>=a)&(k<b)&(abs(d)>.03)
    if m.sum()>10: print(f'{a}-{b}: n={m.sum()} 实际/几何横摆比 {np.polyfit(kin[m],yaw[m],1)[0]:.2f}  横向g 95分位 {np.percentile(abs(yaw*v)[free&(k>=a)&(k<b)],95)/9.81:.2f} 转角均值° {np.degrees(abs(d[m]).mean()):.1f}')
print(' t   s   km/h lat  转角° 几何横摆 实际横摆 赛道需要')
for i in range(12,75,3): print(f'{t[i]:.1f} {s[i]:6.0f} {k[i]:5.0f} {lat[i]:5.2f} {np.degrees(d[i]):5.1f} {kin[i]:6.2f} {yaw[i]:6.2f} {rkap[i]*v[i]:6.2f}')
