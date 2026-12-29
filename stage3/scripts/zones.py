"""重置区数据：zones.py 数据目录 [-t 用例输出目录]。写 <数据目录>/zones.bin，在 close_city.py 之后运行。
存的是“可以待的地方”：2 m 一格，每格若干层可停留面（标高与净空）；不在任何一层里即为重置区。另存 8 m 一格的原因表。
可停留 = 全部沥青、人行道、铺装，加上护栏全断时离开硬路面 15 m 以内能开到、也能开回来的坡地；建筑、站房、路基内部、屋顶、轨道一律不算。
格式 SAZN, 版本, W, H, 原点x, 原点y（米，UE 朝向）, 地形范围 4f, 原始长度, zlib 数据：
  层数 u8[W*H]，标高 u16[]（0.05 m，基准 -50 m），净空 u8[]（0.1 m）；层数 u8[W8*H8]，标高 u16[]，原因 u8[]（1 建筑内 2 站房内 3 屋顶 4 轨道 5 路基/地下 6 坡地）"""
import sys,struct,zlib; sys.path[:0]=["stage3/scripts"]
from pathlib import Path
import numpy as np, reach_audit as ra
a=[x for x,q in zip(sys.argv[1:],sys.argv) if not x.startswith("-") and q!="-t"]; D=Path(a[0]); TST=Path(sys.argv[sys.argv.index("-t")+1]) if "-t" in sys.argv else None; VERGE=15.; K=ra.KIND
GD,cls=ra.guards(D/"guards.bin"); w=ra.World(D,G=(GD,np.zeros_like(cls))); S=ra.seeds(D); w.flood(S,VERGE)
n=len(w.c); same=np.r_[w.c[1:]==w.c[:-1],False]; ceil=np.full(n,99.,"f4"); ceil[:-1]=np.where(same[:-1],w.z[1:]-w.z[:-1],99)
top=np.r_[np.flatnonzero(~same)]; topk=np.empty(n,"u1"); topk[:]=w.k[top[np.searchsorted(top,np.arange(n))]]
hard=np.isin(w.k,(K["road"],K["side"]))&(ceil>1.2)&~w.ux; good=hard|((w.fw>0)&(w.rv>0)&np.isin(w.k,(K["terrain"],K["wall"],K["deck"],K["close"],K["prop"])))
for nm,ix in ra.findings(w): good[ix]=False
# 人行道、铺装被楼体盖住的部分也不算
q=np.flatnonzero(good&hard&(topk==K["build"])); v=w.inside(np.c_[w.xy(q),w.z[q]+.9]); bad=q[(v[:,1]>=8)&(v[:,0]>=v[:,1]*.6)]; good[bad]=False
def grid(ix,z,m,tag,gap):
    """把 0.5 m 面并到 m 倍粗格；同格高差 gap 内合成一层，取最低标高"""
    W,H=-(-w.W//m),-(-w.H//m); c=(w.c[ix]//w.W//m)*W+(w.c[ix]%w.W)//m; o=np.lexsort((z,tag,c)); c,z,t=c[o],z[o],tag[o]; st=np.r_[True,(c[1:]!=c[:-1])|(t[1:]!=t[:-1])|(z[1:]-z[:-1]>gap)]; s=np.flatnonzero(st); e=np.r_[s[1:],len(c)]-1; cc=c[s]; zz=z[s]; ze=z[e]; tt=t[s]; o2=np.lexsort((zz,cc)); return W,H,cc[o2],zz[o2],ze[o2],tt[o2],np.bincount(cc,minlength=W*H).clip(0,255).astype("u1")
g=np.flatnonzero(good); W,H,ca,za,zb,_,na=grid(g,w.z[g],4,np.zeros(len(g),int),1.2)
# 净空：到同格里最近的上层非可停留面为止，最多 10 m
cap=np.full(len(ca),10.); cf=(w.c//w.W//4)*W+(w.c%w.W)//4; fl=np.flatnonzero(~good); o=np.lexsort((w.z[fl],cf[fl])); key=cf[fl][o]*1000.+(w.z[fl][o]+60); i=np.searchsorted(key,ca*1000.+(zb+60)+1.3); ok=i<len(key); up=np.where(ok&(np.floor(key[np.minimum(i,len(key)-1)]/1000)==ca),key[np.minimum(i,len(key)-1)]-ca*1000.-60-zb,99); cap=np.minimum(np.maximum(up-.8,1.2),10)+(zb-za)
r=np.full(n,6,"u1"); under=~same.copy(); low=w.k==K["terrain"]; r[(topk==K["build"])]=1; r[(topk==K["station"])]=2; r[(w.k==K["build"])&~w.ux&(ceil>90)]=3; r[(w.k==K["station"])&~w.ux&(ceil>90)]=3; r[w.k==K["rail"]]=4; r[w.ux|(np.isin(topk,(K["side"],K["deck"],K["road"],K["wall"]))&(ceil<3))]=5; b=np.flatnonzero(~good); Wb,Hb,cb,zb2,_,tb,nb=grid(b,w.z[b],16,r[b].astype(int),3.)
u16=lambda z:np.clip((z+50)*20,0,65535).astype("<u2").tobytes(); raw=na.tobytes()+u16(za)+np.clip(cap*10,0,255).astype("u1").tobytes()+nb.tobytes()+u16(zb2)+tb.astype("u1").tobytes(); T=w.T[w.K==0].reshape(-1,3)[:,:2]; t0,t1=T.min(0),T.max(0); assert na.sum()==len(za) and nb.sum()==len(zb2)
blob=zlib.compress(raw,9); open(D/"zones.bin","wb").write(struct.pack("<4s3i2f4fi",b"SAZN",1,W,H,w.ox,w.oy,*t0,*t1,len(raw))+blob); print("可停留 %.2f km² 层 %d，原因层 %d，原始 %.2f MB 压缩 %.2f MB"%(len(g)*ra.CS**2/1e6,len(za),len(zb2),len(raw)/1e6,len(blob)/1e6))
# 自查：五条路线、车流、行人路线都必须落在可停留面里
st=np.r_[0,np.cumsum(na.astype(int))]
def ok_at(p):
    c=(np.floor((p[:,1]-w.oy)/2).astype(int))*W+np.floor((p[:,0]-w.ox)/2).astype(int); o=np.zeros(len(p),bool)
    for j in range(len(p)): s=slice(st[c[j]],st[c[j]+1]); o[j]=((p[j,2]>za[s]-1)&(p[j,2]<za[s]+cap[s])).any()
    return o
hk=hard   # 被水泥墩压住的路面不算：车到不了
def paved(p):
    """脚下 1 m 内有沥青或人行道；路线在弯角贴边，侧偏点可能已在路外空中，那些不算误判"""
    c=np.floor((p[:,1]-w.oy)/ra.CS).astype(int)*w.W+np.floor((p[:,0]-w.ox)/ra.CS).astype(int); lo,hi=np.searchsorted(w.c,c),np.searchsorted(w.c,c,"right"); return np.array([(hk[i:j]&(abs(w.z[i:j]-z)<1)).any() for i,j,z in zip(lo,hi,p[:,2])])
L,use=ra.movers(D/"city_move.bin"); bad=ped=0
for nm,P in [("路线%d"%k,ra.route(D/f"route{k}.bin")) for k in(1,3,7,9,10)]:
    p=P[:,:3]/100; t=np.roll(p,-1,0)-p; t/=np.maximum(np.linalg.norm(t[:,:2],axis=1),1e-6)[:,None]; m=np.c_[-t[:,1],t[:,0],t[:,0]*0]
    for s in(-1,0,1): o=p+m*s*(P[:,3:4]/200-1 if P[:,3].max()>50 else 2.); x=~ok_at(o)&(paved(o) if s else True); bad+=x.sum(); print(nm,"偏",s,"不在可停留面",int(x.sum()),"/",len(p),p[x][:3].round(1).tolist())
for i in use: x=~ok_at(L[i]); T_=any("T_" in q for q in use[i]); bad+=x.sum()*T_; ped+=x.sum()*(not T_); (print("移动路线",i,use[i],int(x.sum()),L[i][x][:2].round(1).tolist()) if x.any() else None)
print("误判合计",int(bad),"（路线与车流）；行人站位不在可停留面",int(ped),"，重置只管玩家车，不计")
if TST:
    def fits(p):
        """车身放得下：脚印内每格都有同高的面且头顶 1.6 m 内没有别的面。放进斜面里的初始状态玩家到不了，不作抽样"""
        for dx in np.arange(-2.4,2.5,.6):
            for dy in(-1.,-.5,0,.5,1.):
                c=int((p[1]+dy-w.oy)//ra.CS)*w.W+int((p[0]+dx-w.ox)//ra.CS); lo,hi=np.searchsorted(w.c,np.array([c,c+1],w.c.dtype)); q=w.z[lo:hi]-p[2]
                if not (abs(q)<.9).any() or ((q>.9)&(q<1.9)).any(): return False
                if dy==0 and abs(dx)<1.6 and not ((abs(q)<.9)&(w.ok[lo:hi]>0)).any(): return False   # 离墙不足半个车身：放下就与墙重叠，会被弹到墙外
        return True
    rng=np.random.default_rng(5); O=[]; deep=np.zeros(n,bool)
    for kd,nm,m in((1,"建筑内",30),(2,"站房内",12),(3,"屋顶",25),(4,"轨道",14),(5,"路基内",14),(6,"坡地",25)):
        q=np.flatnonzero((r==kd)&~good&(ceil>1.8)&~w.ux&((w.ok>0)|(kd==4))); q=q[w.z[q]>1]; P=np.c_[w.xy(q),w.z[q]]; s=rng.permutation(len(q))[:m*12]; P=P[s]; cc=[~ok_at(P+[dx,dy,.2]) for dx in(-2.2,0,2.2) for dy in(-2.2,0,2.2)]; P=P[np.all(cc,0)]; P=np.array([p for p in P if kd==4 or fits(p)][:m]).reshape(-1,3); O+=[(*p,nm) for p in P]
    for _ in range(12): s=rng.integers(4); u=rng.random(); p=t0+(t1-t0)*u; p=[(t0[0]-12,p[1]),(t1[0]+12,p[1]),(p[0],t0[1]-12),(p[0],t1[1]+12)][s]; O.append((*p,60.,"地图外"))
    g2=rng.permutation(len(S))[:14]; O+=[(*(S[i][:2]),S[i][2]-9.,"路面下") for i in g2 if not ok_at(S[i:i+1]-[0,0,9.])[0]]
    (TST/"zone_tests.txt").write_text("\n".join("%.2f %.2f %.2f %s"%o for o in O)); import collections; print("重置抽样",len(O),dict(collections.Counter(o[3] for o in O)))
