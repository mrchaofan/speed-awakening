"""片头曲验收：信号指标 + 乐理指标 + 图。用法 music_check.py 曲子.wav（同名 .json 为乐谱事件，同名 _分轨.npz 可选）"""
import sys,os,json,re,subprocess,wave; sys.dont_write_bytecode=True
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from collections import Counter
import make_music as M
FS=48000; p=sys.argv[1]; base=p[:-4]; W=wave.open(p); n=W.getnframes(); a=np.frombuffer(W.readframes(n),np.uint8).reshape(-1,3); assert W.getframerate()==FS and W.getsampwidth()==3
x=((a[:,0].astype(np.int32)<<8|a[:,1].astype(np.int32)<<16|a[:,2].astype(np.int32)<<24)>>8).reshape(-1,2).T/8388608.; J=json.load(open(base+'.json')); B=J['beat']; bad=[]
def ck(t,ok,s): print(('合格 ' if ok else '不合格 ')+t+'：'+s); ok or bad.append(t)
plt.rcParams['font.family']=['Hiragino Sans GB']; plt.rcParams['axes.unicode_minus']=False; dB=lambda v:10*np.log10(v+1e-15)
# ---- 信号 ----
ff=subprocess.run(['ffmpeg','-hide_banner','-nostats','-i',p,'-af','ebur128=peak=true','-f','null','-'],capture_output=True,text=True).stderr.split('Summary:')[1]; I,LRA,TP=[float(re.search(k+r':\s+(-?[\d.]+)',ff)[1]) for k in('I','LRA','Peak')]
ck('整曲响度',abs(I+14)<.5,'%.1f LUFS（ffmpeg ebur128），自算 %.2f'%(I,M.lufs(x))); ck('真峰值',TP<=-1,'%.1f dBTP，自算 8 倍过采样 %.2f'%(TP,20*np.log10(M.tpeak(x)))); print('     响度范围 %.1f LU；峰均比 %.1f dB；直流 %.1e'%(LRA,20*np.log10(np.abs(x).max()/x.std()),np.abs(x.mean(1)).max()))
e=M.blocks(x); print('     分段响度  '+'  '.join('%s %.1f'%(k,M.lufs(None,e[int(b*4*B/4800):int((b+8)*4*B/4800)])) for k,b in J['sec']))
# 循环点：把首尾相接，看接缝处的样本差、二阶差与高频能量在全曲中的位置
xx=np.concatenate([x[:,-FS*2:],x[:,:FS*2]],1); c=FS*2; d1=np.abs(np.diff(x)).max(0); d2=np.abs(np.diff(x,2)).max(0); s1=np.abs(np.diff(xx))[:,c-1].max(); s2=np.abs(np.diff(xx,2))[:,c-2:c].max()
d3=np.abs(np.diff(xx,3)).max(0); at0=d3[c-3:c].max(); lo_=np.r_[d3[c-243:c-3],d3[c:c+240]]   # 三阶差：跨接缝的三个值与前后 5 ms 内其余位置相比，真正的断点会远远高出
ck('循环点连续',(d1<s1).mean()<.995 and (d2<s2).mean()<.995 and at0<=lo_.max()*1.05,'接缝样本差 %.5f（全曲第 %.0f 百分位），二阶差 %.5f（第 %.0f 百分位），三阶差是前后 5 ms 内最大值的 %.2f 倍'%(s1,100*(d1<s1).mean(),s2,100*(d2<s2).mean(),at0/lo_.max()))
E=lambda y:20*np.log10(np.sqrt((y**2).mean())+1e-9); print('     接缝前 100 ms %.1f dB，后 100 ms %.1f dB'%(E(x[:,-4800:]),E(x[:,:4800])))
lo=M.eq(x.astype(np.float32),('lp',120),('lp',120)); r=np.corrcoef(lo)[0,1]; mono=20*np.log10(((lo[0]+lo[1])/2).std()/np.sqrt((lo**2).mean())); ck('低频单声道兼容',r>.95 and mono>-.5,'120 Hz 以下左右相关 %.3f，合成单声道损失 %.2f dB'%(r,-mono)); mm=x.mean(0); print('     全频相关 %.2f；单声道折叠后响度变化 %.1f LU'%(np.corrcoef(x)[0,1],M.lufs(np.stack([mm,mm]))-M.lufs(x)))
# 频段：能量占比与立体声宽度
Lx,Rx=x; N0=8192; win=np.hanning(N0); K=(n-N0)//4096; ix=np.arange(K)*4096; PL=np.zeros(N0//2+1); PM=PL.copy(); PS=PL.copy(); SP=np.zeros((K,N0//2+1),np.float32)
for i,o in enumerate(ix): A,C=np.fft.rfft(Lx[o:o+N0]*win),np.fft.rfft(Rx[o:o+N0]*win); m_,s_=np.abs(A+C)**2/4,np.abs(A-C)**2/4; PM+=m_; PS+=s_; SP[i]=m_+s_
PL=PM+PS; f=np.fft.rfftfreq(N0,1/FS); BD=[(20,60),(60,120),(120,250),(250,500),(500,1000),(1000,2000),(2000,4000),(4000,8000),(8000,16000)]; z=[(PL[(f>=l)&(f<h_)].sum(),PS[(f>=l)&(f<h_)].sum()/PL[(f>=l)&(f<h_)].sum()) for l,h_ in BD]; T=sum(q[0] for q in z); print('     倍频程能量（相对总量 dB / 侧向占比）  '+'  '.join('%d–%d %.1f/%.0f%%'%(l,h_,dB(q[0]/T),100*q[1]) for (l,h_),q in zip(BD,z)))
sl=np.polyfit(np.log2(f[(f>100)&(f<10000)]),dB(PL[(f>100)&(f<10000)]),1,w=1/np.sqrt(f[(f>100)&(f<10000)]))[0]; print('     100 Hz–10 kHz 频谱斜率 %.1f dB/倍频程（流行母带常见约 −4～−6）'%sl)
# 节拍：起音检测与网格
q=512//4; sp=np.array([]); m=mm[:n//128*128].reshape(-1,128); from numpy.lib.stride_tricks import sliding_window_view as sw
G=np.abs(np.fft.rfft(sw(mm,512)[::128]*np.hanning(512)))[:, 8:]; fl=np.maximum(np.diff(np.log1p(50*G),axis=0),0).sum(1); pk=np.where((fl[1:-1]>fl[:-2])&(fl[1:-1]>=fl[2:])&(fl[1:-1]>np.percentile(fl,96)))[0]+1; pk=np.array([k_ for k_ in pk if fl[k_]>=fl[max(0,k_-18):k_+19].max()]); t=(pk+1)*128+256; g=B/4; er=((t+g/2)%g-g/2)/FS*1000; er-=np.median(er); ck('节拍对齐',(np.abs(er)<25).mean()>.85,'%d 个强起音，相对十六分网格偏差中位绝对值 %.1f ms，%.0f%% 在 25 ms 内'%(len(er),np.median(np.abs(er)),100*(np.abs(er)<25).mean()))
# ---- 乐理 ----
ev=J['ev']; L=sorted(ev['lead'],key=lambda e:e[0]); ch=J['chords']; chord=lambda o:ch[int(o//4)%len(ch)][min(int(o%4*len(ch[int(o//4)%len(ch)])/4),len(ch[int(o//4)%len(ch)])-1)]
iv=[b[2]-a[2] for a,b in zip(L,L[1:]) if b[5]-a[5]<3]; A=np.abs(iv); print('     主旋律 %d 音，音域 %d 半音（MIDI %d–%d）；进行：同音 %.0f%% 级进 %.0f%% 三度 %.0f%% 四五度 %.0f%% 更大 %.0f%%'%(len(L),max(e[2] for e in L)-min(e[2] for e in L),min(e[2] for e in L),max(e[2] for e in L),*[100*((A>=l)&(A<=h_)).mean() for l,h_ in((0,0),(1,2),(3,4),(5,7),(8,99))]))
def cons(E):
    s=o=0; w=[]
    for _,d,m_,v,k,q in E:
        k_=0
        lo_,pc=chord(q+.01); ok=m_%12 in pc or m_%12==lo_; s+=d*ok; o+=d
        if not ok and d>.9*B: w.append((k,int(q//4)+1,q%4,m_))
        if not ok and any((m_-c_)%12==1 for c_ in pc) and d>.9*B: bad_.append((k,int(q//4)+1,q%4+1,m_))
    return 100*s/o,w
for nm in('lead','counter','pluck','bass','harm'):
    if ev[nm]: bad_=[]; v,w=cons(ev[nm]); ck(nm+' 与和弦',v>(75 if nm!='bass' else 90) and not bad_,'和弦音按时值占 %.0f%%；一拍以上的和弦外音 %d 处；其中与和弦音成小九度的长音 %d 处 %s'%(v,len(w),len(bad_),bad_[:8]))
# 主奏与对位：同时发声的音程与平行五八度
gr=np.arange(0,len(ch)*4,.5); at=lambda E:[next((e[2] for e in E if e[5]<=o+.01<e[5]+e[1]/B),None) for o in gr]; l_,c_=at(L),at(ev['counter']); P=[(a_,b_) for a_,b_ in zip(l_,c_) if a_ and b_]; ic=Counter((a_-b_)%12 for a_,b_ in P); pp=sum(1 for i in range(len(gr)-1) if None not in(l_[i],c_[i],l_[i+1],c_[i+1]) and l_[i]!=l_[i+1] and c_[i]!=c_[i+1] and (l_[i]-c_[i])%12==(l_[i+1]-c_[i+1])%12 and (l_[i]-c_[i])%12 in(0,7)); print('     主奏对位同时 %d 处：协和（三六度、纯四五八度）%.0f%%，小二/大七/增四 %.0f%%，平行五八度 %d 处，声部交叉 %d 处'%(len(P),100*sum(ic[k] for k in(0,3,4,5,7,8,9))/len(P),100*sum(ic[k] for k in(1,11,6))/len(P),pp,sum(a_<b_ for a_,b_ in P)))
# 重复度：任意两小节的（和弦,主奏,低音,底鼓,琶音走向）是否完全相同
def sig(b): return (tuple(map(str,ch[b])),)+tuple(tuple((round(e[5]-b*4,2),e[2]) for e in ev[k] if b*4<=e[5]<b*4+4) for k in('lead','bass','arp','pluck','keys','counter'))
u=Counter(sig(b) for b in range(len(ch))); print('     %d 小节中互不相同的小节 %d 个'%(len(ch),len(u)))
# ---- 分轨 ----
Z=base+'_分轨.npz'
if os.path.exists(Z):
    z=np.load(Z); ks=list(z.keys()); e8={}; i0=next(b for k,b in J['sec'] if k in('Cx',))*4*B; seg=slice(i0,i0+16*B); fig,ax=plt.subplots(figsize=(13,6)); print('     高潮段各轨：响度 / 左右相关 / 主要频段')
    for k in ks: y=z[k][:,seg]; S=np.abs(np.fft.rfft(y*np.hanning(y.shape[1])))**2; fr=np.fft.rfftfreq(y.shape[1],1/FS); S=S.sum(0); e8[k]=np.array([S[(fr>=l)&(fr<h_)].sum() for l,h_ in BD]); cor=np.corrcoef(y)[0,1] if y.std()>1e-6 else 1; j=np.argsort(-e8[k])[:2]; print('       %-8s %6.1f  %5.2f  %s'%(k,M.lufs(y),cor,'、'.join('%d–%d'%BD[a_] for a_ in sorted(j)))); ax.plot(range(9),dB(e8[k]),'-o',ms=3,label=k)
    ax.set_xticks(range(9)); ax.set_xticklabels(['%d–%d'%b for b in BD]); ax.legend(ncol=3,fontsize=8); ax.set_ylim(ax.get_ylim()[1]-70); ax.set_title('高潮段各声部倍频程能量（dB）'); ax.grid(alpha=.3); fig.savefig(base+'_分轨频谱.png',dpi=90,bbox_inches='tight')
    lead=e8['lead']+e8['lead2']; rest=sum(e8[k] for k in ks if k not in('lead','lead2')); print('     主奏对其余总和（500–4000 Hz 三个倍频程）：'+' '.join('%.1f dB'%dB(lead[i]/rest[i]) for i in(4,5,6)))
# ---- 图 ----
fig,ax=plt.subplots(3,1,figsize=(17,12),sharex=True); tt=np.arange(n)/FS; h=FS//20; k=n//h; pkx=np.abs(x[:,:k*h]).max(0).reshape(k,h).max(1); ax[0].fill_between(np.arange(k)*.05,-pkx,pkx,lw=0,color='#4a78c0'); ax[0].set_title('波形（峰值包络）')
mo=dB(np.convolve(e,np.ones(4)/4,'valid'))-.691; sh=dB(np.convolve(np.r_[e[-15:],e,e[:14]],np.ones(30)/30,'valid'))-.691; ax[1].plot(np.arange(len(mo))*.1+.2,mo,lw=.6,color='#aaa',label='瞬时 400 ms'); ax[1].plot(np.arange(len(sh))*.1,sh,lw=2,color='#c04a4a',label='短期 3 s'); ax[1].axhline(-14,ls='--',lw=.8,c='k'); ax[1].set_ylim(-36,-6); ax[1].set_yticks(range(-35,-5,5)); ax[1].set_yticklabels([str(v) for v in range(-35,-5,5)]); ax[2].tick_params(axis='y'); ax[1].legend(loc='lower right'); ax[1].set_title('响度 LUFS'); 
fb=np.geomspace(30,18000,260); id_=np.searchsorted(f,fb); ax[2].pcolormesh(ix/FS,fb,dB(SP[:,id_].T),cmap='magma',vmin=dB(SP.max())-85,vmax=dB(SP.max()),shading='auto',rasterized=True); ax[2].set_yscale('log'); ax[2].set_title('频谱图 Hz'); ax[2].set_xlabel('秒')
for a_ in ax:
    for k_,b in J['sec']: a_.axvline(b*4*B/FS,color='#3a3' if a_ is not ax[2] else 'w',lw=.8)
for k_,b in J['sec']: ax[0].text(b*4*B/FS+.5,.92,k_)
fig.tight_layout(); fig.savefig(base+'_响度频谱.png',dpi=80); print('图：'+base+'_响度频谱.png'); print('结论：'+('全部合格' if not bad else '未过 '+'、'.join(bad)))
