"""碰撞与画面对照：col_audit.py 数据目录 [-n 视点数]。从车能到的地方、离地 0.35 与 0.8 m（护栏底座与下层钢管的高度） 向四周平射，分别打画面和碰撞，找两种毛病：
  空气墙：8 m 内先撞到碰撞面，而画面在它后面 25 cm 以上（或什么都没有）
  穿模：  画面里先看到实物，而碰撞面在它后面 25 cm 以上（或没有）
行人、车辆、树（树干另有碰撞）、藤蔓、灯串不参与。按物体归类输出；返回码 = 空气墙处数是否为 0。"""
import sys,json,collections; from pathlib import Path; H=Path(__file__).resolve().parent; sys.path.insert(0,str(H))
import numpy as np, citybin as cb, seal_audit as sa, reach_audit as ra
SK=("H_","T_","V_","Z_","C_","F_bulbs","F_drain","F_manhole","F_note","W_water")
def main():
    D=Path(sys.argv[1]); n=int(sys.argv[sys.argv.index("-n")+1]) if "-n" in sys.argv else 9000; I=cb.read_inst(str(D/"city_inst.bin")); M=cb.read_mesh(str(D/"city_mesh.bin"))
    Pr={k:(2,E,Q) for k,(kd,E,Q) in ra.props(D/"props.bin").items() if not k.startswith(SK)}; w0=ra.World(D,I=I); w0.flood(ra.seeds(D)); w=ra.World(D,I=I,Pr=Pr,broken=False); w1,w=w,w0; f=np.flatnonzero((w.fw>0)&np.isin(w.k,(ra.KIND["road"],ra.KIND["side"]))); g=np.random.default_rng(4); j=g.choice(f,min(n,len(f)),replace=False); P=np.c_[w.xy(j),w.z[j]]
    w=w1; V=sa.Scene(str(D)+"/",M,I,skip=SK); T=w.T.reshape(-1,3,3); C=sa.Scene.__new__(sa.Scene); C.M,C.I=M,I; C.tag=[]; C.ms=[(T.astype("<f4"),np.zeros(len(T),"u1"))]; C.inst=[]; C.iname=np.zeros(0,int); C.ipos=np.zeros((0,3))
    k=24; a=np.arange(k)*2*np.pi/k+.03; d=np.c_[np.cos(a),np.sin(a),np.zeros(k)]; O=np.vstack([np.repeat(P+[0,0,h],k,0) for h in(.35,.8)]); R=np.c_[O,np.tile(d,(len(P)*2,1))]; v,c=V.cast(2,R),C.cast(2,R); dv,dc=np.minimum(v["tb"],v["tf"]),np.minimum(c["tb"],c["tf"]); nm,mt=V.who(v)
    # 起点就在物体里的不算
    ok=(np.minimum(dv,dc)>.15); air=ok&(dc<8)&(dv>dc+.25); thr=ok&(dv<8)&(dc>dv+.25); K=ra.KIND; inv={x:y for y,x in K.items()}; ck=np.array([inv[w.K[t]] if t>=0 else "" for t in c["tri"]],object); print("视点",len(P),"射线",len(R),"8 m 内有实物",int((dv<8).sum()),"空气墙",int(air.sum()),"穿模",int(thr.sum())); J={}
    for t,m,key,q in(("空气墙",air,ck,dc),("穿模",thr,np.array([sa.fam(x)+"/"+y for x,y in zip(nm,mt)],object),dv)):
        by=collections.defaultdict(list); [by[key[i]].append(i) for i in np.flatnonzero(m)]; J[t]={}
        for x,L in sorted(by.items(),key=lambda z:-len(z[1])): X=R[L][:,:3]+R[L][:,3:]*q[L][:,None]; u=np.unique(np.round(X/1.5).astype(int),axis=0); J[t][x]=[len(L),len(u),X[:4].round(1).tolist()]; e=np.minimum(np.abs(dv-dc)[L],9); lo=np.array(L)<len(R)//2; print(" ",t,x,"射线",len(L),"低射线",int(lo.sum()),"处",len(u),"差 中位 %.2f 九成 %.2f"%tuple(np.percentile(e,[50,90])),"超0.5m",int((e>.5).sum()),"对面",collections.Counter((nm if t=="空气墙" else ck)[i] for i in L if abs(dv-dc)[i]<2).most_common(2),"例",X[:2].round(1).tolist())
    json.dump(J,open(D.parent/"col_audit.json","w"),ensure_ascii=False,indent=0)
main()
