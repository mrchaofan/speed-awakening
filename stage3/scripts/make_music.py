"""《速度觉醒》片头曲：乐谱（music_score.py）→ 合成 → 混音 → 母带，全程序生成、可重复。
用法 make_music.py [--style 标准|抒情|推进|all] [--out 目录]；同一风格两次生成逐字节相同。
无缝循环的做法：整条时间线是一个首尾相接的环。音符尾巴、混响、延迟、合唱、磁带抖晃、压缩、限幅全部在环上算，不做交叉淡化。"""
import sys,os,ctypes as C,subprocess,tempfile,wave,json,time,argparse
from concurrent.futures import ThreadPoolExecutor
import numpy as np, scipy.fft as sf
from scipy.signal import resample_poly
from scipy.ndimage import minimum_filter1d
sys.dont_write_bytecode=True; import music_score as S
FS=48000; HERE=os.path.dirname(os.path.abspath(__file__)); F32=np.float32
STY={   # 三个方向；差别全部在这里
 '标准':dict(file='片头曲',ue='M_Title',bpm=104,form='I A1 A2 B C1 C2 D Bx Cx Ce O',kick={},gate=.24,wet=1.0,bright=1.0,bass16=False,swing=.012,lead=0,drum=0,hat16=True,vib=1.0),
 '抒情':dict(file='片头曲_抒情',ue='M_TitleSlow',bpm=90,form='I A1 A2 B C1 D Cx Ce O',kick={'B':'A','C':'A'},gate=.33,wet=1.45,bright=.8,bass16=False,swing=.0,lead=.5,drum=-2.5,hat16=False,vib=1.3),
 '推进':dict(file='片头曲_推进',ue='M_TitleDrive',bpm=116,form='I A1 A2 B C1 C2 D Bx Cx Ce O',kick={'A':'B','C':'B'},gate=.19,wet=.8,bright=1.3,bass16=True,swing=.006,lead=-.5,drum=1.2,hat16=True,vib=.8)}
def lib():
    src=HERE+'/music_dsp.c'; so=os.path.join(tempfile.gettempdir(),'sa_music_%d_%d.dylib'%(os.getuid(),os.stat(src).st_mtime_ns))
    if not os.path.exists(so): subprocess.check_call(['clang','-O3','-ffast-math','-shared','-o',so,src])
    return C.CDLL(so)
D=lib(); d_=C.c_double; pd=lambda a:a.ctypes.data_as(C.POINTER(d_)); pf=lambda a:a.ctypes.data_as(C.POINTER(C.c_float)); pi=lambda a:a.ctypes.data_as(C.POINTER(C.c_int))
hz=lambda m:440*2**((np.asarray(m,float)-69)/12); db=lambda x:10**(x/20)
def arr(x,n): x=np.asarray(x,np.float64); return np.ascontiguousarray(np.broadcast_to(x,(n,)))
def voice(f,cut,amp,pw=.5,w=(1,0,0,0),uni=1,cents=8,spread=.6,res=.15,drive=.5,os_=2,seed=1):
    n=len(amp); a=[arr(x,n) for x in(f,cut,amp,pw)]; ww=np.array(w,float); L=np.zeros(n*os_,F32); R=np.zeros(n*os_,F32)
    D.voice(n,os_,d_(FS),*[pd(x) for x in a],pd(ww),uni,d_(cents),d_(spread),d_(res),d_(drive),C.c_uint32(seed),pf(L),pf(R))
    return np.stack([resample_poly(x,1,os_)[:n].astype(F32) for x in(L,R)])
def env(n,on,off,v,a,d,s,r):
    on,off=np.array(on,np.int32),np.array(off,np.int32); v=np.array(v,float); o=np.zeros(n); D.env(n,len(on),pi(on),pi(off),pd(v),d_(FS),d_(a),d_(d),d_(s),d_(r),pd(o)); return o
def adsr(n,g,a,d,s,r):
    """单音包络；g 为按住的采样数"""
    t=np.arange(n)/FS; e=(1-np.exp(-t/(a*.35)))*(s+(1-s)*np.exp(-t/d)); g=min(g,n-1); k=np.exp(-(t-g/FS)/(r*.3)); e[g:]=e[g]*k[g:]; e[-min(200,n):]*=np.linspace(1,0,min(200,n)); return e
# ---------- 环上的效果 ----------
def ringfx(x,fn):
    """对整环乘频响（圆周卷积，无边界）"""
    n=x.shape[-1]; f=np.fft.rfftfreq(n,1/FS).astype(np.float32); H=fn(f).astype(np.complex64); return np.stack([sf.irfft(sf.rfft(c)*H,n) for c in x]).astype(F32)
def bq(kind,f0,q=.707,g=0):
    w=2*np.pi*f0/FS; A=10**(g/40); c,al=np.cos(w),np.sin(w)/2/q; s=2*np.sqrt(A)*al
    b,a={'lp':(((1-c)/2,1-c,(1-c)/2),(1+al,-2*c,1-al)),'hp':(((1+c)/2,-1-c,(1+c)/2),(1+al,-2*c,1-al)),'bp':((al,0,-al),(1+al,-2*c,1-al)),'pk':((1+al*A,-2*c,1-al*A),(1+al/A,-2*c,1-al/A)),
     'ls':((A*((A+1)-(A-1)*c+s),2*A*((A-1)-(A+1)*c),A*((A+1)-(A-1)*c-s)),((A+1)+(A-1)*c+s,-2*((A-1)+(A+1)*c),(A+1)+(A-1)*c-s)),
     'hs':((A*((A+1)+(A-1)*c+s),-2*A*((A-1)+(A+1)*c),A*((A+1)+(A-1)*c-s)),((A+1)-(A-1)*c+s,2*((A-1)-(A+1)*c),(A+1)-(A-1)*c-s))}[kind]
    def H(f): z=np.exp(-2j*np.pi*f/FS); return (b[0]+z*(b[1]+z*b[2]))/(a[0]+z*(a[1]+z*a[2]))
    return H
def eq(x,*bands): return ringfx(x,lambda f:np.prod([bq(*b)(f) for b in bands],axis=0))
def vdelay(x,d):
    """环上可变延迟（采样数，三次插值）"""
    n=len(x); p=np.arange(n)-d; i=np.floor(p).astype(np.int64); u=(p-i).astype(F32); g=lambda o:x[(i+o)%n]; a,b,c,e=g(-1),g(0),g(1),g(2); return b+.5*u*(c-a+u*(2*a-5*b+4*c-e+u*(3*(b-c)+e-a)))
def lfo(n,rate,ph=0,tri=False):
    """循环内整周期的低频振荡"""
    k=max(1,round(rate*n/FS)); x=(np.arange(n)*(k/n)+ph)%1; return 4*np.abs(x-.5)-1 if tri else np.sin(2*np.pi*x)
def chorus(x,mix=.7,depth=1.0):
    """BBD 式合唱：单路三角 LFO，左右反相；湿声带宽约 9 kHz"""
    n=x.shape[1]; m=x.mean(0); wet=ringfx(m[None],bq('lp',9000,.6))[0]; t=lfo(n,.513,0,True); a,b=[vdelay(wet,FS*(.0035+.00175*depth*s*t)) for s in(1,-1)]; k=1/np.sqrt(1+mix*mix); return np.stack([(x[0]+mix*a)*k,(x[1]+mix*b)*k]).astype(F32)
def plate(x,pre=.02,dec=.6,damp=.25,bw=.8):
    x=np.ascontiguousarray(x,F32); o=np.zeros_like(x); D.plate(x.shape[1],d_(FS),pf(x[0].copy()),pf(x[1].copy()),d_(pre),d_(dec),d_(damp),d_(bw),pf(o[0]),pf(o[1])); return o
def echo(x,t,fb=.4,lp=3800,hp=350,taps=6,cross=True):
    """乒乓延迟，逐次变暗；tape 感来自每次重复多过一次低通"""
    n=x.shape[1]; y=eq(x,('hp',hp),('lp',lp)); o=np.zeros_like(x); m=y.mean(0)
    for k in range(1,taps+1):
        r=np.roll(m,int(t*k)); g=fb**(k-1); a=.88 if k&1 else .3; o+=np.stack([r*g*a,r*g*(1.18-a)]) if cross else g*np.stack([r,r]); m=ringfx(m[None],bq('lp',lp,.5))[0]
    return o
def sat(x,dr,asy=.06):
    """4 倍过采样软饱和，单位小信号增益；分段算以省内存"""
    out=np.empty_like(x); n=x.shape[1]; B=1<<20; P=256; c=np.tanh(asy)
    for q in range(len(x)):
        for s in range(0,n,B):
            i=np.arange(s-P,min(s+B,n)+P)%n; u=resample_poly(x[q][i],4,1); y=(np.tanh(u*dr+asy)-c)/(dr*(1-c*c)); out[q,s:min(s+B,n)]=resample_poly(y,1,4)[P:-P][:min(B,n-s)]
    return out
# ---------- 响度（BS.1770-4）----------
KW=[('hs',1681.97,.7072,4.0),('hp',38.135,.5003)]
def blocks(x):
    y=eq(x,*KW).astype(np.float64); h=FS//10; m=y.shape[1]//h; e=(y[:,:m*h]**2).reshape(len(y),m,h).mean(2).sum(0); return e
def lufs(x,e=None):
    e=blocks(x) if e is None else e; b=np.convolve(e,np.ones(4)/4,'valid'); l=-.691+10*np.log10(b+1e-15); g=b[l>-70]
    if not len(g): return -99.
    r=-.691+10*np.log10(g.mean())-10; return float(-.691+10*np.log10(b[(l>-70)&(l>r)].mean()))
def tpeak(x):
    n=x.shape[1]; B=1<<20; return max(float(np.abs(resample_poly(c[np.arange(s-64,min(s+B,n)+64)%n],8,1)).max()) for c in x for s in range(0,n,B))
def limiter(x,ceil):
    """前视真峰值限幅：4 倍过采样取峰 → 取窗内最小 → 平滑，全程不超顶"""
    n=x.shape[1]; pk=np.zeros(n); B=1<<20
    for c in x:
        for s in range(0,n,B):
            i=np.arange(s-64,min(s+B,n)+64)%n; u=np.abs(resample_poly(c[i],4,1))[256:-256].reshape(-1,4).max(1); pk[s:s+len(u)]=np.maximum(pk[s:s+len(u)],u)
    g=np.minimum(1,ceil/(np.maximum(pk,np.maximum(np.roll(pk,1),np.roll(pk,-1)))+1e-12)); W=481; m=minimum_filter1d(g,2*W-1,mode='wrap'); h=np.hanning(W+2)[1:-1]; h/=h.sum(); k=np.zeros(n); k[:W]=h; k=np.roll(k,-(W//2)); sm=np.minimum(sf.irfft(sf.rfft(m)*sf.rfft(k),n),1); return (x*sm).astype(F32),sm
# ---------- 编曲 ----------
SEC={ # 和声 主奏 对位 拨弦 低音型 鼓型 | pad 亮度(Hz)起→止, 主奏叠层, 琶音电平起→止, 低音, 键盘, 力度, 鼓层
 'I': dict(h=S.H_INTRO,g=S.G_INTRO,b=None,k=None,cut=(420,1500),arp=(-22,-9),dyn=.62,hat=0,sn=0,pad=(1,.95)),
 'A1':dict(h=S.H_A1,l=S.L_A1,b='A',k='A',cut=(1150,1500),arp=(-9,-7),dyn=.74,hat=1,sn=.62,lay=0,pad=(.8,.8)),
 'A2':dict(h=S.H_A2,l=S.L_A2,c=S.K_A2,b='A',k='A',cut=(1500,2100),arp=(-7,-4),dyn=.82,hat=2,sn=.74,lay=0,keys=.8,pad=(.85,.9)),
 'B': dict(h=S.H_B,l=S.L_B,c=S.K_B,b='B',k='B',cut=(900,3200),arp=(-10,-2),dyn=.84,hat=2,sn=.78,lay=0,keys=.6,pad=(.8,1)),
 'C1':dict(h=S.H_C1,l=S.L_C1,c=S.K_C1,g=S.G_C,b='C',k='C',cut=(3000,3400),arp=(-2,-1),dyn=.94,hat=3,sn=.94,lay=.75,keys=.8,pad=(1,1)),
 'C2':dict(h=S.H_C2,l=S.L_C2,c=S.K_C2,b='C',k='C',cut=(3300,3900),arp=(-1,0),dyn=.96,hat=3,sn=.96,lay=.85,keys=.9,pad=(1,1)),
 'D': dict(h=S.H_D,g=S.G_D,b='D',k='D',cut=(750,1900),arp=(-26,-8),dyn=.66,hat=0,sn=0,pad=(1.05,1)),
 'Bx':dict(h=S.H_B,l=S.L_B,c=S.K_B,b='B',k='B',cut=(700,3600),arp=(-9,-1),dyn=.86,hat=2,sn=.8,lay=.2,keys=.5,pad=(.8,1.05),build=1),
 'Cx':dict(h=S.H_C1,l=S.L_C1,c=S.K_C1,g=S.G_C,b='C',k='C',cut=(3700,4100),arp=(0,0),dyn=1,hat=4,sn=1,lay=1,harm=.7,keys=.9,pad=(1.05,1.05)),
 'Ce':dict(h=S.H_C2END,l=S.L_C2END,c=S.K_C2END,b='C',k='C',cut=(4100,3000),arp=(0,-3),dyn=1,hat=4,sn=1,lay=1,harm=.85,keys=.9,pad=(1.08,1)),
 'O': dict(h=S.H_O,l=S.L_O,g=S.G_O,b='O',k='O',cut=(1900,430),arp=(-6,-21),dyn=.66,hat=1,sn=0,lay=0,pad=(1,1))}
LV=dict(kick=-14.2,snare=-15.8,hat=-27,tom=-22,crash=-28,bass=-14.9,pad=-20.5,arp=-24.5,lead=-15.2,lead2=-20.5,counter=-24,keys=-25.5,pluck=-18.6,fx=-31)   # 各声部有声段响度（LUFS，相对）
class Song:
    def __init__(s,style):
        s.st=STY[style]; s.name=style; s.form=s.st['form'].split(); s.B=round(FS*60/s.st['bpm']); s.bars=8*len(s.form); s.N=s.B*4*s.bars; s.t=s.N/FS; s.rng=np.random.RandomState(1986); s.sec=[(k,i*8) for i,k in enumerate(s.form)]
        s.ch=[]; s.ev={k:[] for k in('lead','counter','pluck','bass','arp','keys','pad','harm')}; s.dr={k:[] for k in('kick','snare','clap','ch','oh','tam','tom','crash','rev','riser','drop')}
        for k,b0 in s.sec: h=S.prog(SEC[k]['h']); assert len(h)==8,k; s.ch+=h
        s.compose()
    def at(s,bar,beat,late=0,jit=.004):
        """拍位 → 采样：弱位十六分微摆 + 随机起伏（秒）"""
        q=round(beat*4); sw=s.st['swing'] if abs(beat*4-q)<.01 and q&1 else 0; return int((bar*4+beat)*s.B+(sw+late+np.clip(s.rng.randn(),-2,2)*jit)*FS)
    def chord(s,bar,beat): c=s.ch[bar%s.bars]; return c[min(int(beat*len(c)/4),len(c)-1)]
    def au(s,key,df=0):
        """段落自动化 → 每采样曲线。段内线性，段界 0.35 拍过渡"""
        x,y=[],[]
        for k,b0 in s.sec: v=SEC[k].get(key,df); v=v if isinstance(v,tuple) else (v,v); x+=[b0*4+.05,(b0+8)*4-.3]; y+=v
        t=np.arange(s.N)/s.B; return np.interp(t,x,y,period=s.bars*4)
    # ----- 音符 -----
    def compose(s):
        R=s.rng; prev=None
        for k,b0 in s.sec:
            c=SEC[k]; dy=c['dyn']
            for nm,key,late,j in(('lead','l',.006,.005),('counter','c',.010,.006),('pluck','g',.0,.006)):
                if c.get(key):
                    L=S.line(c[key]); assert max(x[0] for x in L)<8,(k,key); bw=1 if nm!='pluck' or k!='C1' else .8
                    for b,p,d,m,v in L: s.ev[nm].append((s.at(b0+b,p,late,j),int(d*s.B),m,min(1,v*bw*(.93+.14*R.rand())*(1 if nm=='pluck' else .72+.3*dy)),k,(b0+b)*4+p))
            for b in range(8):   # 和弦铺底：按声部移动最小选排列
                bar=b0+b; cs=s.ch[bar]
                for i,(lo,pc) in enumerate(cs):
                    prev=s.voicing(pc,prev); d=4/len(cs)
                    for q,m in enumerate(prev): s.ev['pad'].append((s.at(bar,i*d,q*.007,.005),int(d*s.B),m,.8+.12*R.rand(),k,bar*4+i*d))
                if c.get('keys'):   # 电钢琴：切分和声，每小节型不同
                    for p,d,v in([(0,.9,.8),(1.5,.45,.6),(2.75,1,.72)],[(.5,.4,.62),(1.5,1.2,.78),(3.25,.6,.6)],[(0,.7,.78),(.75,.4,.5),(2.5,1.2,.74)],[(.5,.9,.7),(2,.4,.64),(2.75,.4,.55),(3.5,.45,.7)])[(b+(b>3))%4]:
                        lo,pc=s.chord(bar,p); u=[x for x in s.near(pc,69,4)]
                        for q,m in enumerate(u): s.ev['keys'].append((s.at(bar,p,q*.004+.004,.004),int(d*s.B),m,v*c['keys']*(.9+.2*R.rand()),k,bar*4+p))
                # 低音：根音沿最近八度移动，段末走向下一和弦
                if c['b']:
                    P=S.BASS[c['b']]; pat=P[(b if k!='A1' else b//2)%len(P)]; i=0
                    while i<8:
                        n,v=pat[i]
                        if n in'._': i+=1; continue
                        L=1
                        while i+L<8 and pat[i+L][0]=='_': L+=1
                        lo,pc=s.chord(bar,i/2); r=31+(lo-31)%12; m=r+{'R':0,'O':12,'5':7}[n]
                        if n=='5' and (lo+7)%12 not in pc: m=r+12   # 转位和弦上五音不在和弦里就用八度
                        if k!='O' and i==7 and L==1 and b%2 and c['b']!='D': nx=s.chord((bar+1)%s.bars,0)[0]; t=31+(nx-31)%12; m=t+(2 if (t+2-2)%12 in(2,4,7,9,11) and R.rand()<.4 else -1 if (t-1)%12 in(1,6) else 0)
                        d=L*.5*(.94 if L>1 else (.62 if v>=8 else .74)); ds=[(0,1)] if not(s.st['bass16'] and c['b'] in'BC' and L==1 and v<9) else [(0,1),(.25,.72)]
                        for o,g in ds: s.ev['bass'].append((s.at(bar,i/2+o,.003,.0025),int((d if len(ds)==1 else .17)*s.B),m,v/9*g*(.94+.1*R.rand())*(.8+.2*dy),k,bar*4+i/2+o))
                        i+=L
                elif k=='I' and b>=4: lo,pc=s.chord(bar,0); s.ev['bass'].append((s.at(bar,0),int((3.9 if b<7 else 3.4)*s.B),31+(lo-31)%12,.5+.05*b,k,bar*4))
                s.arp(k,b0,b,c); s.drums(k,b0,b,c)
        # 高潮的和声声部：旋律下方最近的、不小于三度的和弦音
        for a in s.ev['lead']:
            if SEC[a[4]].get('harm') and a[1]>.3*s.B:
                lo,pc=s.chord(int(a[5]//4),a[5]%4); m=next(x for x in range(a[2]-3,a[2]-12,-1) if x%12 in pc); s.ev['harm'].append((a[0]+int(.004*FS),a[1],m,a[3],a[4],a[5]))
    @staticmethod
    def near(pc,c,n): return sorted(sorted([x for x in range(c-14,c+15) if x%12 in pc[1:4]],key=lambda x:abs(x-c))[:n])
    @staticmethod
    def voicing(pc,prev):
        P=list(dict.fromkeys(pc[1:]+pc[:1] if len(pc)<5 else pc[1:]))[:4]; best=None; c=prev or [57,62,66,69]
        from itertools import product
        for v in product(*[[x for x in range(53,75) if x%12==p] for p in P]):
            v=sorted(v); g=np.diff(v)
            if len(set(v))<len(v): continue
            co=sum(abs(a-b) for a,b in zip(v,c))+6*sum(x<2 for x in g)+3*(g[0]<3)+.6*abs(np.mean(v)-63)+max(0,v[-1]-v[0]-17)
            if best is None or co<best[0]: best=(co,v)
        return list(best[1])
    def arp(s,k,b0,b,c):
        """琶音：每段一种走向，每四小节换一次重音；十六分里留气口"""
        R=s.rng; bar=b0+b; P={'I':'0.2.1.3.2.4.3.1.','A1':'0.2.4.2.1.3.4.3.','A2':'0.24.2.31.34.3.2','B':'02420242','Bx':'02420242','C1':'0243524302435243','C2':'5342534253421324','Cx':'0243524365435243','Ce':'5364536453642435','D':'0...2...3...1...','O':'0.2.1.3.2.4.3.1.'}[k]
        P=(P*2)[:16]; acc=(0,3,6,10,12) if b%4<2 else (0,3,8,11,14)
        for i,x in enumerate(P):
            if x=='.' or (b==7 and i>11 and k in('A2','B','Bx','C2')): continue
            lo,pc=s.chord(bar,i/4); pool=sorted(m for m in range(69,96) if m%12 in(pc[1:] if len(pc)>4 else pc)); m=pool[int(x)%len(pool)]; s.ev['arp'].append((s.at(bar,i/4,0,.0025),int(.21*s.B),m,(.92 if i in acc else .62)*(.88+.2*R.rand()),k,bar*4+i/4))
    def drums(s,k,b0,b,c):
        R=s.rng; bar=b0+b; A=lambda n,p,v,late=0,j=.0022,**x:s.dr[n].append((s.at(bar,p,late,j),v*(.95+.1*R.rand()),x)); last=b==7; dy=c['dyn']; bld=c.get('build')
        if c['k']:
            K=S.KICK[s.st['kick'].get(c['k'],c['k'])]; pat=K[b%len(K)]
            for i,x in enumerate(pat):
                if x=='x' and not(last and i>=12 and k in('B','Bx','A2','C2')) and not(bld and b<2 and i%8): A('kick',i/4,(.96 if i%8==0 else .84)*(.85+.15*dy),0,.0012)
        if c['sn'] and not(bld and b<2):
            for p in(1,3):
                if last and p==3 and k in('A2','B','C1','C2','Bx','Cx'): continue
                A('snare',p,c['sn']*(1 if p==3 else .95),.004,.0015); (k in('C2','Cx','Ce') or k=='C1' and b>3) and A('clap',p,c['sn']*.7,.009)
            if k!='A1' and b in(1,3,5): A('snare',(1.75,2.25,3.75)[b//2],c['sn']*.17,.004,ghost=1)   # 鬼音
        if k=='D' and b in(3,7): A('snare',3,.62,.004)
        h=c['hat']
        if h or (k=='I' and b>5) or (k=='D' and b>3):
            st=1 if h>=2 and s.st['hat16'] else 2
            for i in range(0,16,st):
                if k=='O' and b>3 and i%4!=2: continue
                if i%8==6 and h>=2 and b%2: A('oh',i/4,.6); continue
                A('ch',i/4,(.78 if i%4==0 else .62 if i%4==2 else .34)*(.9+.2*R.rand())*(.55 if not h else 1))
            if h>=4 or (h==3 and k=='C2'):
                for i in range(16): A('tam',i/4,.75 if i%4==2 else .3,.006)
        if last:   # 过渡填充：每段写法不同
            F={'A1':[(3,.6,2),(3.5,.75,1)],'A2':[(2.75,.7,3),(3,.8,2),(3.25,.62,2),(3.5,.86,1),(3.75,.7,0)],'B':[(3,.7,3),(3.25,.76,2),(3.5,.88,1),(3.75,.94,0)],'C1':[(3,.9,2),(3.25,.6,2),(3.5,.9,0)],'C2':[(2.5,.8,3),(3,.9,1),(3.5,.95,0)],'Cx':[(2.5,.75,3),(2.75,.8,3),(3,.86,2),(3.25,.8,1),(3.5,.96,1),(3.75,.9,0)],'Ce':[(3,.7,2),(3.5,.75,1)],'D':[(2,.5,3),(2.75,.55,2),(3.5,.6,1)]}.get(k,[])
            for p,v,q in F: A('tom',p,v,0,.003,i=q)
            if k in('C1','C2'): A('snare',3.75,.8)
        if k=='A1' and b==3: A('tom',3.5,.55,i=2); A('tom',3.75,.5,i=1)
        if k in('C1','Cx','C2') and b==3: A('snare',3.5,.5); A('snare',3.75,.72)
        if bld and b>=6:   # 军鼓滚奏渐强：八分 → 十六分
            for i in range(0,16,2 if b==6 else 1):
                if b==7 and i>=14: break
                A('snare',i/4,.2+.045*i*(.5 if b==6 else 1)+(.1 if b==7 else 0),0,.002,roll=1)
        if b==0 and k in('A1','B','C1','C2','D','Cx','Ce','O'): A('crash',0,{'A1':.55,'B':.5,'D':.7,'O':.6}.get(k,1)); k in('C1','D','Cx') and A('drop',0,1 if k!='D' else .8)
        if b==4 and k in('Cx','C1'): A('crash',0,.6)
        if b==7 and k in('I','A2','B','D','C1','Bx','C2'): A('rev',4,.9 if k in('B','Bx') else .6)
        if k in('B','Bx') and b==4 or k=='D' and b==6: s.dr['riser'].append((s.at(bar,0,0,0),.9 if k!='D' else .55,dict(n=int((16 if k!='D' else 8)*s.B))))
    # ----- 渲染 -----
    def bus(s): return np.zeros((2,s.N),F32)
    def put(s,b,p,x,g=1.):
        i=0; n=x.shape[-1]; p%=s.N
        while i<n: e=min(n-i,s.N-p); b[:,p:p+e]+=x[...,i:i+e]*F32(g); i+=e; p=0
    def mono(s,evs,glide,a,d,su,r,mk):
        """单音线：连奏滑音 + 延迟颤音。首音前和末音后留白，尾巴折回开头"""
        T=int(2.5*FS); H=int(.05*FS); n=s.N+T+H; evs=sorted(evs); on=[max(0,e[0]+H) for e in evs]; off=[min(o+e[1],n-1) for o,e in zip(on,evs)]; mi=np.empty(n); vb=np.zeros(n); q=np.empty(n); mi[:]=evs[0][2]; q[:]=evs[0][3]
        for i,e in enumerate(evs): z=on[i+1] if i+1<len(evs) else n; mi[on[i]:z]=e[2]; q[on[i]:z]=e[3]; tt=np.arange(z-on[i])/FS; vb[on[i]:z]=np.clip((tt-.22)/.35,0,1)*np.clip((e[1]/FS-.3)*3,0,1)
        from scipy.signal import lfilter
        def sm(x,tc): k=1-np.exp(-1/(tc*FS)); return lfilter([k],[1,k-1],x-x[0])+x[0]
        gap=sm(mi,glide); am=env(n,on,off,[e[3] for e in evs],a,d,su,r); fe=env(n,on,off,[1]*len(evs),.004,.3,.3,.25); t=np.arange(n)/FS; vib=vb*np.sin(2*np.pi*5.3*t+.6*np.sin(2*np.pi*.31*t))*.13*s.st['vib']; x=mk(hz(gap+vib),am,fe,sm(q,.01),t); b=s.bus(); s.put(b,-H,x); return b
    def r_lead(s):
        br=s.st['bright']; B=s.B
        def mk(f,am,fe,v,t): return voice(f,np.clip(f*(1.6+2.2*v)*br+(900+2600*v*v)*fe*br,300,12000),am,.5+.16*np.sin(2*np.pi*.23*t),(.75,.5,.12,.004),2,7,.35,.16,.55,2,11)
        x=s.mono(s.ev['lead'],.016,.012,.35,.82,.13,mk); return x
    def r_lead2(s):
        """副歌叠层：高八度细锯齿群 + 高潮和声声部"""
        L=s.au('lay'); b=s.bus(); br=s.st['bright']; ev=[(p,d,m,v,k,q) for p,d,m,v,k,q in s.ev['lead'] if SEC[k].get('lay')]
        def mk(f,am,fe,v,t): return voice(f*2,np.clip(3800*br*(.7+.5*v)+1800*fe,300,14000),am,.5,(1,0,0,.01),6,15,1,.08,.4,2,23)
        b+=s.mono(ev,.012,.02,.4,.85,.18,mk)*.62
        def mk2(f,am,fe,v,t): return voice(f,np.clip(f*3.2*br+1800*fe*br,300,12000),am,.42,(.6,.6,0,0),3,9,.9,.12,.5,2,37)
        if s.ev['harm']: b+=s.mono(s.ev['harm'],.014,.014,.35,.82,.14,mk2)
        return b*L
    def r_counter(s):
        def mk(f,am,fe,v,t): return voice(f,np.clip(500+1500*v*s.st['bright']*(1-np.exp(-am*3))+500*fe,200,8000),am,.5+.1*np.sin(2*np.pi*.4*t),(.9,.35,0,0),4,11,.95,.1,.45,2,51)
        return chorus(s.mono(s.ev['counter'],.05,.09,.6,.85,.28,mk),.5)
    def r_bass(s):
        def mk(f,am,fe,v,t): return voice(f,np.clip(110+f*1.6+(500+1500*v*v)*fe**1.5*s.st['bright'],90,6000),am,.46,(.85,.4,.22,0),2,4,.0,.22,.7,2,71)
        return s.mono(s.ev['bass'],.007,.004,.22,.62,.045,mk)
    def poly(s,evs,fn,ch=None):
        b=s.bus(); cu={}
        for i,e in enumerate(evs): s.put(b,e[0],fn(i,e))
        return b
    def r_pad(s):
        cut=s.au('cut'); lv=s.au('pad',1)
        def fn(i,e):
            n=e[1]+int(1.5*FS); ix=(e[0]+np.arange(n))%s.N; t=ix/FS; a=adsr(n,e[1]+int(.05*FS),.55,1.6,.85,1.6)*e[3]; return voice(hz(e[2]),np.clip(cut[ix]*s.st['bright']*(1+.16*np.sin(2*np.pi*t*round(.11*s.t)/s.t+i%4)),150,9000),a,.5+.22*np.sin(2*np.pi*t*round(.37*s.t)/s.t+i),(.7,.45,.0,0),4,9,.9,.1,.4,2,1000+i)
        return chorus(s.poly(s.ev['pad'],fn),.8)*lv
    def r_arp(s):
        lv=s.au('arp'); cut=s.au('cut')
        def fn(i,e):
            n=e[1]+int(.28*FS); t=np.arange(n)/FS; a=adsr(n,e[1],.004,.16,.35,.2)*e[3]; k=(.5+.5*min(1,cut[e[0]%s.N]/3000))*s.st['bright']; return voice(hz(e[2]),np.clip(700+4600*k*e[3]*np.exp(-t/.075)+800*k,200,13000),a,.32,(.25,.8,0,0),2,6,.5,.28,.45,2,5000+i)
        return s.poly(s.ev['arp'],fn)*db(lv)
    def r_keys(s):
        def fn(i,e):   # 调频电钢：基音对 + 高倍音敲击
            n=e[1]+int(.5*FS); t=np.arange(n)/FS; f=float(hz(e[2])); v=e[3]; a=adsr(n,e[1],.003,.9,.12,.5)*v; w=2*np.pi*f*t; o=[]
            for q,dt in((-1,.9992),(1,1.0009)): x=np.sin(w*dt+(.35+1.5*v)*np.exp(-t/.35)*np.sin(w*dt*1.0004))+.4*np.sin(w*dt+.9*v*np.exp(-t/.05)*np.sin(w*(11 if f*14<15000 else 7))); o.append(x*a)
            return np.stack(o)
        return chorus(s.poly(s.ev['keys'],fn),.6)
    def r_pluck(s):
        """拨弦：长音按滑（从下方五声邻音推上来）+ 逐渐展开的吟；极短的前倚音只在强拍偶用"""
        R=np.random.RandomState(7); PEN={'I':(2,4,6,9,11),'C1':(2,4,6,9,11),'Cx':(2,4,6,9,11),'D':(0,2,5,7,9),'O':(0,2,4,7,9)}
        def fn(i,e):
            dur=max(e[1]/FS+.9,1.3); n=int(dur*FS); t=np.arange(n)/FS; m=np.full(n,float(e[2])); L=e[1]/s.B
            if L>=1 and R.rand()<.45 and e[4]!='C1':
                dn=next(x for x in range(1,5) if (e[2]-x)%12 in PEN[e[4]]); m-=dn*.5*(1-np.tanh((t-.075)/.028))*(dn<=3)
            if L>=1.4: m+=.16*np.clip((t-.35)/.4,0,1)*np.sin(2*np.pi*5.1*t)*np.exp(-t/2)
            f=arr(hz(m),n); l=np.zeros(n,F32); r=np.zeros(n,F32); D.pluck(n,d_(FS),pd(f),d_(e[3]),d_(3.2*(440/float(hz(e[2])))**.35),d_(.62),d_(.13),d_(.25),C.c_uint32(9000+i),pf(l),pf(r)); return np.stack([l,r])*F32(.35+.65*e[3])*F32((1,.92)[i&1])
        return eq(s.poly(s.ev['pluck'],fn),('hp',170),('pk',2600,1,1.5),('hs',7000,.7,-2))
    # ----- 鼓（全部合成）-----
    def kit(s,name):
        b=s.bus(); R=np.random.RandomState(sum(map(ord,name))); g=s.bus() if name in('snare','tom') else None
        nz=lambda n:R.randn(n).astype(F32)
        def flt(x,*bands): n=len(x); m=sf.next_fast_len(n+4096); f=np.fft.rfftfreq(m,1/FS); return sf.irfft(sf.rfft(x,m)*np.prod([bq(*q)(f) for q in bands],axis=0),m)[:n]
        def metal(n,base,hp):   # 六个不成比例方波的限带谐波和
            t=np.arange(n)/FS; x=np.zeros(n)
            for f0 in np.array([1,1.342,1.2312,1.6532,1.9523,2.1523])*base:
                for h in range(1,60,2):
                    if hp*.5<f0*h<19000: x+=np.sin(2*np.pi*f0*h*t+R.rand()*6.28)/h
            return x
        pool={}
        for p,v,x in s.dr[name]:
            i=x.get('i',0)
            if name=='kick':
                n=int(.42*FS); t=np.arange(n)/FS; f=52+150*np.exp(-t/.018)+40*np.exp(-t/.06); y=np.sin(2*np.pi*np.cumsum(f)/FS)*np.exp(-t/.13)*(1-np.exp(-t/.0008)); y=np.tanh(1.7*y)*.8+.10*flt(nz(n)*np.exp(-t/.004),('bp',3200,.7))*v; y*=np.clip((.42-t)/.05,0,1); s.put(b,p,np.stack([y,y])*v)
            elif name=='snare':
                n=int(.34*FS); t=np.arange(n)/FS; de=.055 if x.get('roll') or x.get('ghost') else .1; y=.75*np.sin(2*np.pi*(178*t+2.2*(1-np.exp(-t/.02))))*np.exp(-t/.07)+.4*np.sin(2*np.pi*(331*t+1.5*(1-np.exp(-t/.012))))*np.exp(-t/.045); l,r=[flt(nz(n)*np.exp(-t/de),('hp',900),('lp',9500,.6),('pk',4200,1,3)) for _ in 'lr']; m=.72*l+.72*r; y=np.stack([y+.55*(m*.8+.4*l),y+.55*(m*.8+.4*r)])*(1-np.exp(-t/.0006))*np.clip((.34-t)/.05,0,1); y=np.tanh(1.3*y)*v; s.put(b,p,y); x.get('ghost') or s.put(g,p,y,.35 if x.get('roll') else 1)
            elif name=='clap':
                n=int(.26*FS); t=np.arange(n)/FS; e=sum(np.exp(-np.clip(t-o,0,9)/(.006 if o<.03 else .075))*(t>=o) for o in(0,.011,.021,.032)); s.put(b,p,np.stack([flt(nz(n)*e,('bp',1500,.8),('hp',700)) for _ in 'lr'])*v*.8)
            elif name in('ch','oh'):
                k=(R.randint(6)); q=(name,k)
                if q not in pool: n=int((.09 if name=='ch' else .42)*FS); t=np.arange(n)/FS; pool[q]=flt((metal(n,418*(1+.01*k),5000)*.35+.5*nz(n))*np.exp(-t/(.018+.002*k if name=='ch' else .13)),('hp',6800),('hp',6000),('lp',15500,.6))*np.clip((t[-1]-t)/.01,0,1)
                s.put(b,p,np.stack([pool[q]*.62,pool[q]*.86])*v)
            elif name=='tam':
                n=int(.12*FS); t=np.arange(n)/FS; y=flt(nz(n)*(1-np.exp(-t/.006))*np.exp(-t/.03),('bp',8800,1.1)); s.put(b,p,np.stack([y*.95,y*.5])*v)
            elif name=='tom':
                n=int(.6*FS); t=np.arange(n)/FS; f=(86,112,146,190)[i]; pan=(.68,.3,-.2,-.6)[i]; y=np.sin(2*np.pi*np.cumsum(f*(1+.7*np.exp(-t/.035)))/FS)*np.exp(-t/.17)+.10*flt(nz(n)*np.exp(-t/.02),('bp',1800,.6)); y=np.tanh(1.4*y)*(1-np.exp(-t/.0008))*np.clip((.6-t)/.1,0,1)*v; a=(pan+1)*np.pi/4; y=np.stack([y*np.cos(a),y*np.sin(a)]); s.put(b,p,y); s.put(g,p,y,.7)
            elif name in('crash','rev'):
                n=int((2.8 if name=='crash' else 1.9*104/s.st['bpm'])*FS); t=np.arange(n)/FS; y=np.stack([flt((metal(n,287+9*q,2500)*.5+.8*nz(n))*np.exp(-t/(.75 if name=='crash' else .5)),('hp',2600),('lp',13000,.6)) for q in(0,1)])*np.clip((t[-1]-t)/.4,0,1)
                if name=='rev': y=y[:,::-1]*np.clip(t[::-1]/.004,0,1); p-=n
                s.put(b,p,y*v)
            elif name=='riser':
                n=x['n']; u=np.arange(n)/n; y=voice(300*2**(2*u),500*2**(4.2*u),u**2.2*np.clip((1-u)*FS*.0004*n/FS/.02,0,1),.5,(.05,0,0,.6),1,0,.0,.45,.6,2,77); s.put(b,p,y*v)
            elif name=='drop':
                n=int(1.5*FS); t=np.arange(n)/FS; y=np.sin(2*np.pi*np.cumsum(33+45*np.exp(-t/.3))/FS)*np.exp(-t/.5)*(1-np.exp(-t/.005))*np.clip((1.5-t)/.3,0,1); s.put(b,p,np.stack([y,y])*v)
        if g is not None and s.dr[name]:   # 门限混响：密集板混 → 触发后保持 → 约 35 ms 关门
            w=eq(plate(g,.004,.82,.12,.95),('hp',220),('lp',8200,.6),('pk',480,1,-2)); on=[]; off=[]
            for p,v,x in sorted(s.dr[name],key=lambda z:z[0]):
                if not x.get('ghost'): on.append(max(0,p)); off.append(max(0,p)+int(s.st['gate']*FS))
            ge=env(s.N,on,off,[1]*len(on),.004,1,1,.05); w=np.stack([.5*(w[0]+w[1])+.3*(w[0]-w[1]),.5*(w[0]+w[1])-.3*(w[0]-w[1])]); b+=(w*ge*(2.6 if name=='snare' else 2.)).astype(F32)
        return b
    def render(s,log=print):
        t0=time.time(); jobs={'lead':s.r_lead,'lead2':s.r_lead2,'counter':s.r_counter,'bass':s.r_bass,'pad':s.r_pad,'arp':s.r_arp,'keys':s.r_keys,'pluck':s.r_pluck,**{k:(lambda k=k:s.kit(k)) for k in s.dr if s.dr[k]}}
        with ThreadPoolExecutor(6) as ex: st={k:f.result() for k,f in {k:ex.submit(v) for k,v in jobs.items()}.items()}
        def mg(o,ks): st[o]=sum(st.pop(k)*db(g) for k,g in ks if k in st)
        mg('snare',(('snare',0),('clap',-3))); mg('hat',(('ch',0),('oh',-3),('tam',-5))); mg('fx',(('rev',0),('riser',1),('drop',5)))
        EQ=dict(kick=[('hp',32),('pk',260,1,-3)],snare=[('hp',120),('pk',420,1,-2)],hat=[('hp',5000)],tom=[('hp',60)],crash=[('hp',1800)],bass=[('hp',34),('pk',55,1.2,-1.5),('pk',280,.9,-1.5),('pk',900,.8,2)],pad=[('hp',190),('pk',330,.8,-2.5),('pk',2200,.6,-3),('hs',7500,.7,-2)],arp=[('hp',520),('pk',1800,.8,-2)],lead=[('hp',230),('pk',1600,.7,1.5),('hs',8000,.7,-1.5)],lead2=[('hp',420),('pk',1500,.7,-2)],counter=[('hp',240),('pk',1700,.8,-3)],keys=[('hp',330),('pk',800,.8,-2)],pluck=[],fx=[('hp',28)])
        for k in list(st):
            st[k]=eq(st[k],*EQ[k]) if EQ[k] else st[k]; g=LV[k]+(s.st['lead'] if k in('lead','pluck') else s.st['drum'] if k in('kick','snare','hat','tom') else 0)-lufs(st[k]); st[k]*=F32(db(g))
        st['bass']=sat(st['bass']*4,.9)/4; log('  合成 %.0f s'%(time.time()-t0)); return st
    def mix(s,st,log=print):
        t0=time.time(); W=s.st['wet']; B=s.B
        on=sorted(max(0,p) for p,v,x in s.dr['kick']); sc=env(s.N,on,[p+int(.055*FS) for p in on],[1]*len(on),.008,1,1,.36*1.0)   # 侧链：底鼓触发，铺底最深、低音次之
        duck=lambda x,d:x*(1-(1-db(-d))*sc).astype(F32)
        for k,d in dict(pad=5.,bass=3.4,arp=2.6,counter=2.6,keys=2.,lead2=1.6,lead=.7).items(): st[k]=duck(st[k],d)
        # 主奏进来时让出位置
        a=np.abs(st['lead']).mean(0); from_=sf.irfft(sf.rfft(a)*(1/(1+1j*np.fft.rfftfreq(s.N,1/FS)/1.2)),s.N); y=np.clip(from_/np.percentile(from_[from_>0],70),0,1); st['pad']*=(1-.16*y).astype(F32); st['arp']*=(1-.2*y).astype(F32)
        e8=B*.75; dl=echo(st['lead']+.7*st['lead2'],e8,.42,3600,380)*.24*W+echo(st['pluck'],e8,.46,3200,300)*.34*W+echo(st['arp'],B*.75,.38,4600,600,4)*.30*W
        send=st['lead']*.20+st['lead2']*.22+st['counter']*.30+st['pad']*.20+st['pluck']*.32+st['arp']*.16+st['keys']*.22+st['snare']*.05+st['crash']*.2+st['fx']*.1+dl*.25
        rv=duck(eq(plate(send,.028,.70 if W<1.3 else .78,.22,.75),('hp',260),('hs',6500,.7,-3),('pk',450,.9,-1.5)),2.5)*1.15*W; rv=np.stack([.5*(rv[0]+rv[1])+.5*(rv[0]-rv[1]),.5*(rv[0]+rv[1])-.5*(rv[0]-rv[1])])
        st['delay']=dl.astype(F32); st['plate']=rv.astype(F32); m=sum(st.values()); r=np.random.RandomState(3).randn(2,s.N); m+=eq(r.astype(F32),('hp',900),('lp',7000))*F32(db(-86+s.lead0(m)))
        # 磁带：低频微隆起、饱和、抖晃（叠加最多约 ±2.7 音分）、高频微衰
        x=m*F32(db(-17-lufs(m))); x=eq(x,('pk',78,.8,.8)); x=sat(x,1.35,.05); w=FS*.0022*(.10*lfo(s.N,.43)+.045*lfo(s.N,.97,.3)+.004*lfo(s.N,7.1,.1)); x=np.stack([vdelay(x[0],w+40),vdelay(x[1],w+40)]).astype(F32)
        x=eq(x,('hp',29,.7),('pk',310,.8,-1.0),('pk',3200,.7,.8),('hs',9500,.7,1.6)); x=s.monobass(x,115)
        x=np.ascontiguousarray(x,F32); l,r=x[0].copy(),x[1].copy(); gr=np.zeros(s.N); D.comp(s.N,d_(FS),pf(l),pf(r),d_(-16),d_(1.8),d_(.025),d_(.18),pd(gr)); x=np.stack([l,r]); g=0
        for _ in range(5): y,sm=limiter(x*F32(db(g:=g+(-14-lufs(y) if _ else -14-lufs(x)))),db(-1.35))
        s.gr=(float(gr.max()),float(-20*np.log10(sm.min())),float((sm<db(-1)).mean())); y=y*F32(min(1,db(-1.1)/tpeak(y))); log('  混音母带 %.0f s；总线压缩最多 %.1f dB，限幅最多 %.1f dB，限幅超过 1 dB 的时间占 %.1f%%'%(time.time()-t0,s.gr[0],s.gr[1],100*s.gr[2])); return y
    @staticmethod
    def lead0(m): return lufs(m)+17
    @staticmethod
    def monobass(x,f): M,Sd=(x[0]+x[1])/2,(x[0]-x[1])/2; Sd=ringfx(Sd[None],lambda q:bq('hp',f)(q)*bq('hp',f)(q))[0]; return np.stack([M+Sd,M-Sd])
def write24(p,x):
    r=np.random.RandomState(5); q=np.clip(np.round(x.T*8388607+(r.rand(x.shape[1],2)-r.rand(x.shape[1],2))*.5),-8388608,8388607).astype('<i4'); b=q.tobytes(); a=np.frombuffer(b,np.uint8).reshape(-1,4)[:,:3].tobytes()
    with wave.open(p,'wb') as w: w.setnchannels(2); w.setsampwidth(3); w.setframerate(FS); w.writeframes(a)
def write16(p,x):
    """导入引擎用：16 bit，三角抖动"""
    r=np.random.RandomState(6); q=np.clip(np.round(x.T*32767+r.rand(x.shape[1],2)-r.rand(x.shape[1],2)),-32768,32767).astype('<i2')
    with wave.open(p,'wb') as w: w.setnchannels(2); w.setsampwidth(2); w.setframerate(FS); w.writeframes(q.tobytes())
def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--style',default='标准',choices=list(STY)+['all']); ap.add_argument('--out',default=os.path.join(HERE,'../../out')); ap.add_argument('--stems',action='store_true'); A=ap.parse_args(); os.makedirs(A.out,exist_ok=True)
    for k in(STY if A.style=='all' else [A.style]):
        t=time.time(); s=Song(k); print('%s：%.2f BPM，%d 小节，%.2f s'%(k,60*FS/s.B,s.bars,s.t),flush=True); st=s.render(); x=s.mix(st); f=os.path.join(A.out,s.st['file']); write24(f+'.wav',x); os.makedirs(A.out+'/引擎',exist_ok=True); write16(A.out+'/引擎/'+s.st['ue']+'.wav',x)
        json.dump(dict(style=k,beat=s.B,N=s.N,sec=s.sec,chords=s.ch,ev={a:[(int(p),int(d),int(m),float(v),q,float(o)) for p,d,m,v,q,o in e] for a,e in s.ev.items()},kick=[int(e[0]) for e in s.dr['kick']]),open(f+'.json','w'),ensure_ascii=False)
        if A.stems: np.savez(f+'_分轨.npz',**{a:b[:,::1] for a,b in st.items()})
        subprocess.check_call(['afconvert','-f','m4af','-d','aac','-b','256000',f+'.wav',f+'.m4a']); print('  %s.wav  整曲响度 %.2f LUFS  真峰值 %.2f dBTP  用时 %.0f s'%(f,lufs(x),20*np.log10(tpeak(x)),time.time()-t),flush=True)
if __name__=='__main__': main()
