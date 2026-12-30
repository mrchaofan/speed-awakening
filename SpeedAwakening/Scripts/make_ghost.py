"""夜里女鬼站的固定位置。只在江边（决定 212；千厮门跨江桥沿用决定 204 的绿线 ghost_green.txt），每条路约隔 STEP 厘米一处，取附近最冷清的一点。写到 Content/Data/ghost.txt，坐标为引擎厘米。用法 .venv/bin/python Scripts/make_ghost.py。可重复运行，结果固定。
冷清：60 m 内人、店、停放车、窗越少越好；离岔口 45 m 以上。上下层分开算（高差 12 m 内才算同一处）。"""
import os,sys,struct,numpy as np
from scipy.spatial import cKDTree as KD
H=os.path.dirname(os.path.abspath(__file__)); D=H+'/../Content/Data/'; sys.path.insert(0,H+'/../../stage3/scripts'); import citybin as cb
STEP,GAP=9000,45.   # 厘米；米
I=cb.read_inst(D+'city_inst.bin'); G=lambda *k:np.vstack([v[:,:3] for n,v in I.items() if n.startswith(k)]).astype(float)
ppl=G('H_'); shop=G('B_shop','P_awning','F_goods','F_table','F_bulbs'); win=G('B_win','B_glass','B_shop'); lamp=G('F_lamp'); car=G('T_car')
b=open(D+'roadnet.bin','rb').read(); nr,nl,ns,nk,ng=struct.unpack('<5i',b[4:24]); names=[b[24+i*56:72+i*56].split(b'\0')[0].decode() for i in range(nr)]; o=24+nr*56
lane=np.frombuffer(b[o:o+nl*16],'<i4').reshape(nl,4); o+=nl*16; A=np.frombuffer(b[o:o+ns*16],'<f4').reshape(ns,4).astype(float); P=A[:,:3]*100; fl=np.frombuffer(b[o+ns*16:o+ns*17],'u1'); o+=ns*17
K=np.frombuffer(b[o:o+nk*28],'<i4').reshape(nk,7); fork=P[np.unique(K[:,:2])]
road=np.zeros(ns,int); dr=np.zeros((ns,3)); end=np.zeros(ns)
for r,f,n,lp in lane:
    q=P[f:f+n]; road[f:f+n]=r; d=np.roll(q,-1,0)-np.roll(q,1,0)
    if not lp: d[0]=q[1]-q[0]; d[-1]=q[-1]-q[-2]
    d[:,2]=0; dr[f:f+n]=d/np.maximum(np.linalg.norm(d,axis=1),1)[:,None]
def cnt(S,R,dz=1200.):
    t=KD(S[:,:2]); L=t.query_ball_point(P[:,:2],R*100); return np.array([np.sum(np.abs(S[l,2]-P[i,2])<dz) if l else 0 for i,l in enumerate(L)])
c=dict(人60=cnt(ppl,60),人120=cnt(ppl,120),店60=cnt(shop,60),窗60=cnt(win,60,2500.),灯60=cnt(lamp,60),车60=cnt(car,60),岔=cnt(fork,GAP,400.))
# 路中间：双向路取与同一条路对向车道的正中；单行路就是车道线本身
T=KD(P[:,:2]); mid=P.copy()
for i in range(ns):
    n=np.array([-dr[i,1],dr[i,0]]); J=[(abs(dr[i]@(P[j]-P[i])),n@(P[j,:2]-P[i,:2])) for j in T.query_ball_point(P[i,:2],900) if names[road[j]]==names[road[i]] and abs(P[j,2]-P[i,2])<120 and dr[i]@dr[j]<-.9 and abs(dr[i]@(P[j]-P[i]))<250]
    if J: mid[i,:2]+=n*min(J)[1]/2
# 只在江边：离水面（地形低于 0 的部分）60 m 以内、路面高出江面不到 52 m；千厮门跨江桥在江上，只取用户画过绿线的一段
T_=cb.read_mesh(D+'city_mesh.bin')['W_terrain'].tri(); RV=KD(T_[T_[:,:,2].min(1)<0].reshape(-1,3)[:,:2]).query(P[:,:2])[0]/100
GR=KD(np.loadtxt(H+'/ghost_green.txt')*100); BR='千厮门跨江桥'; ROADS=(BR,'嘉陵江滨江路','滨江路','李子坝环线','正街','江尖环路','朝天门码头','长江滨江路')
nm=np.array([names[r] for r in road]); ok=(fl&1>0)&(fl&4==0)&(c['岔']==0)&np.isin(nm,ROADS)&np.where(nm==BR,GR.query(P[:,:2])[0]<900,(RV<60)&(P[:,2]<5200))
ok&=np.linalg.norm(P[:,:2]-(48212,-79388),axis=1)>8000   # 上游接不够 280 m，游戏里轮不到（-SAGhostTest 查出）
bad=c['人60']*3+c['店60']*3+c['车60']*2+c['窗60']*.1
# 每条路按冷清程度依次取，彼此至少隔 STEP（直线距离；上下层与来回两幅都算，免得对向又放一处）
sel=[]
for n in ROADS:
    for i in sorted((i for i in np.flatnonzero(ok) if names[road[i]]==n and bad[i]<100),key=lambda i:(round(bad[i]/6),i)):
        if all(np.linalg.norm(mid[i]-mid[j])>STEP for j in sel): sel.append(i)
if __name__=='__main__':
    with open(D+'ghost.txt','w') as f:
        f.write('# 道路 x y z 朝向 路宽\n'); [f.write(f"{names[road[i]]} {mid[i,0]:.0f} {mid[i,1]:.0f} {mid[i,2]:.0f} {np.degrees(np.arctan2(dr[i,1],dr[i,0])):.1f} {A[i,3]*100:.0f}\n") for i in sel]
    [print(names[road[i]],mid[i].round()/100,'冷清分',round(bad[i],1),{k:int(v[i]) for k,v in c.items()}) for i in sel]; print('写出',len(sel),{n:sum(names[road[i]]==n for i in sel) for n in dict.fromkeys(names[road[i]] for i in sel)})
