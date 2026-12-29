"""分析 -SAMusicTest 的录音：按日志事件时间核对淡入淡出、扫频、咔哒声、叠放。用法 check_audio.py 录音.wav 日志 图.png 原曲16bit.wav"""
import sys,re,wave,numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
w=wave.open(sys.argv[1]); fs=w.getframerate(); x=np.frombuffer(w.readframes(w.getnframes()),'<i2').reshape(-1,w.getnchannels())[:,:2]/32768.; log=open(sys.argv[2],errors='ignore').read()
ev=[(float(a),b) for a,b in re.findall(r'SA_MUSIC 事件 ([\d.]+) (\S+)',log)]; bad=[]
def ck(t,ok,s): print(('合格 ' if ok else '不合格 ')+t+'：'+s); ok or bad.append(t)
m=x.mean(1); h=fs//100; k=len(m)//h; r=20*np.log10(np.sqrt((x[:k*h]**2).mean(1).reshape(k,h).mean(1))+1e-7); t=np.arange(k)/100
at=lambda s:r[int(s*100)] if int(s*100)<k else -140.; sm=lambda a,b:20*np.log10(np.sqrt((x[int(a*fs):int(b*fs)]**2).mean())+1e-7)
print('录音 %.2f s，%d Hz，峰值 %.2f dBFS'%(len(m)/fs,fs,20*np.log10(np.abs(x).max())))
def cen(a,b): y=m[int(a*fs):int(b*fs)]; S=np.abs(np.fft.rfft(y*np.hanning(len(y))))**2; f=np.fft.rfftfreq(len(y),1/fs); return f[np.searchsorted(np.cumsum(S),.95*S.sum())] if S.sum() else 0
E=dict(); [E.setdefault(n,[]).append(a) for a,n in ev]; q=E['退出'][0]; e=E['进入'][0]
ck('淡入',sm(e,e+.4)<sm(e+2.2,e+4)-15,'进入后 0–0.4 s %.1f dB，2.2–4 s %.1f dB'%(sm(e,e+.4),sm(e+2.2,e+4)))
v=np.where((t>q)&(r>-80))[0]; v=v[t[v]<E['进入'][1]]; ln=t[v[-1]]-q; ck('淡出时长',1.5<=ln<=2.6,'退出后 %.2f s 归于无声；沿途 %s dB'%(ln,'、'.join('%.0f'%sm(q+i*.4,q+i*.4+.3) for i in range(6))))
# 与原曲逐采样对齐：扣除音乐自身变化，只看引擎加了什么
from scipy.signal import fftconvolve
W=wave.open(sys.argv[4]); y=np.frombuffer(W.readframes(W.getnframes()),'<i2').reshape(-1,2)/32768.; N=len(y); ym=y.mean(1); d=lambda u:20*np.log10(np.sqrt((u**2).mean())+1e-9)
def off(t0,lo=0,hi=0):
    lo,hi=0,N/fs+2
    u=m[int(t0*fs):int(t0*fs)+fs]; z=ym[np.arange(int(lo*fs),int(hi*fs))%N]; return int(lo*fs)+int(np.argmax(fftconvolve(z,u[::-1],'valid')))-int(t0*fs)
def cmp(a,b,o): i=np.arange(int(a*fs),int(b*fs)); z=y[(i+o)%N]; u=x[i]; g_=(z*u).sum()/(z*z).sum(); return g_,d(u-g_*z)-d(u)
o1=off(q-3,0,12); o2=off(E['暂停'][0]-4.6,0,8)
def hi(a,b):   # 原曲能量之上，引擎衰减到 −3 dB 相对低频的频率
    i=np.arange(int(a*fs),int(b*fs)); w_=np.hanning(len(i)); P,Q=[np.abs(np.fft.rfft(v*w_))**2 for v in(m[i],ym[(i+o1)%N])]; f=np.fft.rfftfreq(len(i),1/fs); ed=np.geomspace(100,14000,22); qb=np.array([Q[(f>=l)&(f<h_)].sum() for l,h_ in zip(ed,ed[1:])]); pb=np.array([P[(f>=l)&(f<h_)].sum() for l,h_ in zip(ed,ed[1:])]); tr=np.where(qb>qb.max()*1e-6,10*np.log10((pb+1e-15)/(qb+1e-15)),0); lw=10*np.log10(pb[:4].sum()/qb[:4].sum()); tr=np.where(qb>qb.max()*1e-6,tr,lw); k_=np.where(tr<lw-6)[0]; return ed[k_[0]] if len(k_) else 14000
np.seterr(all='ignore'); c=[hi(q+i*.35,q+i*.35+.35) for i in range(5)]; ck('低通扫频',c[4]<1500 and all(a_>=b_*.95 for a_,b_ in zip(c,c[1:])),'退出后每 0.35 s 相对原曲衰减 6 dB 的频率 %s Hz（14000 = 未衰减）'%'、'.join('%.0f'%a_ for a_ in c))
ck('离开后静音',sm(q+2.8,E['进入'][1]-.05)<-90,'%.0f dB'%sm(q+2.8,E['进入'][1]-.05))
a=E['暂停'][0]; g1,_=cmp(a-.4,a,o2); g2,e2=cmp(a+.1,a+2.9,o2); ck('暂停不断',abs(20*np.log10(g2/g1))<.3 and e2<-20,'对原曲增益 暂停前 %.3f、暂停中 %.3f，暂停中残差 %.1f dB'%(g1,g2,e2)); g3,_=cmp(E['音量半'][0]+.5,E['音量满'][0],o2); g4,_=cmp(E['音量满'][0]+.5,E['循环'][0],o2); ck('音量跟随',abs(g3/g4-.5)<.01,'一半 %.3f，满 %.3f'%(g3,g4))
a=E['失焦'][0]; b=E['回焦'][0]; ck('失焦静音再缓升',sm(a+.6,b-.05)<-80 and sm(b,b+.2)<sm(b+1.2,b+2)-8,'失焦中 %.0f，回焦 0–0.2 s %.1f，1.2–2 s %.1f dB'%(sm(a+.6,b-.05),sm(b,b+.2),sm(b+1.2,b+2)))
# 咔哒：1 ms 窗内 8 kHz 以上能量相对前后 20 ms 的突增，在事件附近与平稳播放段比较；另查静音边缘的跳变
def click(a,b,o):   # 1 ms 窗 9 kHz 以上能量，录音减去同位置原曲（按满增益折算）；引擎多出来的瞬态才算咔哒
    i=np.arange(int(a*fs),int(b*fs)); H=lambda v:np.fft.irfft(np.fft.rfft(v*np.r_[np.linspace(0,1,480),np.ones(len(v)-960),np.linspace(1,0,480)])*(np.fft.rfftfreq(len(v),1/fs)>9000),len(v)); g=fs//1000; n=len(i)//g; e_=lambda v:20*np.log10(np.sqrt((H(v)[:n*g]**2).reshape(n,g).mean(1))+1e-6); u=e_(m[i]); z=e_(ym[(i+o)%N]*g4); z=np.maximum.reduce([np.roll(z,k_) for k_ in range(-3,4)]); j_=np.argmax(np.where(u>-75,u-z,-99)); return (u-z)[j_] if u.max()>-75 else -99,u[j_],a+j_/1000
lp=E['循环'][0]
for nm,a,b in[(nm,a,a+d) for nm in('进入','退出','快速反复','暂停','继续','失焦','回焦','音量半','音量满') for a in E[nm] for d in((3.6 if nm=='快速反复' else 2.),)]:
    v_,l_,w_=click(a,min(b,E['进入'][1] if a<E['进入'][1] else ev[-1][0]-.1),o1 if a<E['进入'][1] else o2 if a<lp else off(lp+6,0,12)); ck('无咔哒 %s@%.0f'%(nm,a),v_<3,'高频瞬态最多高出原曲 %.1f dB（%.0f dB @%.2f s）'%(v_,l_,w_) if v_>-99 else '无高频瞬态')
j=re.search(r'同时发声最多 (\d+) 起播 (\d+) 次 停止后组件 (\S+)',log); ck('不叠放',j and int(j[1])<=1 and j[3]=='已释放','同时发声最多 %s，共起播 %s 次，停止后组件%s'%(j[1],j[2],j[3]) if j else '日志缺少结果')
o5=off(lp+1,N/fs-8,N/fs+4); se=(N-o5)/fs   # 接缝在录音中的时刻
o6=off(se+2,0,8); g_,rr=cmp(se-3,se+5,o5); i=np.arange(int(se*fs)-480,int(se*fs)+480); u=x[i]-g_*y[(i+o5)%N]; pk=20*np.log10(np.abs(u).max()/np.abs(x[i]).max()+1e-9); ck('引擎内循环接缝',(o6-o5)%N==0 and pk<-30,'接缝在录音 %.3f s，前后偏移差 %d 采样，8 s 残差 %.1f dB，接缝前后 10 ms 最大误差相对峰值 %.1f dB'%(se,(o6-o5)%N,rr,pk))
plt.rcParams['font.family']=['Hiragino Sans GB']; plt.rcParams['axes.unicode_minus']=False; fig,ax=plt.subplots(2,1,figsize=(16,8),sharex=True); ax[0].plot(t,r,lw=.7); ax[0].set_ylim(-100,0); ax[0].set_title('引擎输出电平（10 ms，dBFS）'); ax[1].specgram(m,2048,fs,noverlap=1024,cmap='magma',vmin=-140,vmax=-30); ax[1].set_title('频谱图 Hz')
for a,b in ev: ax[0].axvline(a,color='#c33',lw=.8); ax[0].text(a+.1,-4,b,fontsize=8); ax[1].axvline(a,color='w',lw=.5)
fig.tight_layout(); fig.savefig(sys.argv[3],dpi=75); print('结论：'+('全部合格' if not bad else '未过 '+'、'.join(bad)))
