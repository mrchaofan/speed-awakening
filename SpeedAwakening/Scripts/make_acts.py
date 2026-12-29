"""街头玩法点位：测速点、漂移区、飞跃点、收集灯笼。全部从五条路线与路网取，写到 Content/Data/acts.txt。
坐标为引擎厘米。用法 .venv/bin/python Scripts/make_acts.py。可重复运行，结果固定。"""
import struct, os, numpy as np
D=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../Content/Data/'); G=9.81
NAMES={1:'李子坝',3:'滨江',7:'两江',9:'朝天门',10:'云廊'}
def route(n):
    b=open(D+f'route{n}.bin','rb').read(); k=struct.unpack('<i',b[4:8])[0]; a=np.frombuffer(b[8:],'<f4').reshape(k,5).astype(float)
    p=a[:,:3]; s=np.linalg.norm(np.roll(p,-1,0)-p,axis=1); return dict(n=n,p=p,w=a[:,3],v=a[:,4]/100,s=np.concatenate([[0],np.cumsum(s)[:-1]])/100,L=s.sum()/100,ds=s.mean()/100)
R=[route(n) for n in NAMES]
def yaw(r,i): n=len(r['p']); d=r['p'][(i+1)%n]-r['p'][i-1]; return np.degrees(np.arctan2(d[1],d[0]))
def curv(r,span=9):
    k=max(1,round(span/r['ds'])); a=r['p']-np.roll(r['p'],k,0); b=np.roll(r['p'],-k,0)-r['p']; h=np.arctan2(b[:,1],b[:,0])-np.arctan2(a[:,1],a[:,0]); return (h+np.pi)%(2*np.pi)-np.pi, (np.linalg.norm(a[:,:2],axis=1)+np.linalg.norm(b[:,:2],axis=1))/200, a, b
out=[]; far=lambda P,L,d: all(np.linalg.norm(np.asarray(P)-np.asarray(q))>d*100 for q in L)
# 测速点：每条路线里理想车速最高、彼此隔开 450 m 以上的直段，每条最多三处
T=[]
for r in R:
    h,l,_,_=curv(r,30); ok=np.abs(h/l)<.004
    got=0
    for i in np.argsort(-r['v']):
        if got>=3: break
        if ok[i] and far(r['p'][i],T,450): T.append(r['p'][i]); got+=1; out.append(('trap',f"{NAMES[r['n']]}测速{got}",r['p'][i],yaw(r,i),r['w'][i],round(r['v'][i]*3.6*.80/5)*5))
# 漂移区：连续转角大、长 130~260 m 的一段，起点到终点沿路线走；写路线号与两个下标
Z=[]
for r in R:
    n=len(r['p']); h,l,_,_=curv(r); k=np.abs(h)/np.maximum(l,1)*r['ds']; m=round(200/r['ds']); c=np.array([k[np.arange(i,i+m)%n].sum() for i in range(n)]); got=0
    for i in np.argsort(-c):
        mid=r['p'][(i+m//2)%n]
        if got>=2 or c[i]<1.2: break
        if far(mid,Z,380) and i>40 and i+m<n-40: Z.append(mid); got+=1; out.append(('drift',f"{NAMES[r['n']]}弯道{got}",r['p'][i],yaw(r,i),r['w'][i],r['n'],i,(i+m)%n,round(np.degrees(c[i]))))
# 飞跃点：路线纵断面上凸得最厉害的坡顶。离地所需车速 = sqrt(g/竖曲率)，不到 170 km/h 才收，并且该处平面上要直
J=[]
for r in R:
    n=len(r['p']); h,l,a,b=curv(r,12); la=np.linalg.norm(a[:,:2],axis=1)/100; lb=np.linalg.norm(b[:,:2],axis=1)/100; kv=(a[:,2]/100/la-b[:,2]/100/lb)/((la+lb)/2); vt=np.sqrt(G/np.maximum(kv,1e-6))*3.6
    got=0
    for i in np.argsort(vt):
        if vt[i]>170 or got>=2: break
        if np.abs(h[i])<.12 and far(r['p'][i],J,300): J.append(r['p'][i]); got+=1; out.append(('jump',f"{NAMES[r['n']]}坡顶{got}",r['p'][i],yaw(r,i),r['w'][i],round(vt[i])))
# 收集灯笼 40 个：路网全部车道点里做最远点采样，铺满全图；离路线起点太近的不要
b=open(D+'roadnet.bin','rb').read(); nr,nl,ns,nk,ng=struct.unpack('<5i',b[4:24]); o=24+nr*56; lane=np.frombuffer(b[o:o+nl*16],'<i4').reshape(nl,4); o+=nl*16; P=np.frombuffer(b[o:o+ns*16],'<f4').reshape(ns,4).astype(float)[:,:3]*100; fl=np.frombuffer(b[o+ns*16:o+ns*17],'u1')
loop=np.zeros(ns,bool); end=np.zeros(ns,bool)
for rd,f,m,lp in lane: end[f:f+4]=True; end[max(f+m-4,f):f+m]=True
ok=~end; S=np.array([r['p'][0] for r in R]); ok&=np.min(np.linalg.norm(P[:,None]-S[None],axis=2),axis=1)>8000; I=np.where(ok)[0]; C=[I[0]]; d=np.linalg.norm((P[I]-P[C[0]])*[1,1,3],axis=1)
while len(C)<40: j=I[int(np.argmax(d))]; C.append(j); d=np.minimum(d,np.linalg.norm((P[I]-P[j])*[1,1,3],axis=1))
# 引擎内按 1.1~1.7 倍车速实飞（-SAStreetTest -SAJumpScan）：这两处轮子不离地或落地翻车，去掉
out=[t for t in out if t[1] not in ('滨江坡顶1','朝天门坡顶1')]
for k,j in enumerate(C): out.append(('item',f'灯笼{k+1}',P[j],0,0))
with open(D+'acts.txt','w') as f:
    f.write('# 由 Scripts/make_acts.py 生成，不要手改\n# trap 名 x y z 朝向 路宽 限速 | drift 名 x y z 朝向 路宽 路线 起 止 转角 | jump 名 x y z 朝向 路宽 离地车速 | item 名 x y z\n')
    for t in out:
        p=t[2]; f.write(' '.join([t[0],t[1],*(f'{v:.0f}' for v in p)]+([f'{t[3]:.1f}',*(f'{v:.0f}' for v in t[4:])] if t[0]!='item' else []))+'\n')
from collections import Counter; print(Counter(t[0] for t in out)); print('\n'.join(l for l in open(D+'acts.txt').read().splitlines() if not l.startswith('item')))
print('路网标志',Counter(fl.tolist()).most_common(6))
